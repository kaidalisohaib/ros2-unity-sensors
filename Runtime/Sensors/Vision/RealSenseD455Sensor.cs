using UnityEngine;
using UnityEngine.Rendering;
using Unity.Collections;
using Unity.Jobs;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Numerics;
using Ros2UnitySensors.Utils;
using Ros2UnitySensors.Sensors.Vision.Jobs;
#if USING_URP
using UnityEngine.Rendering.Universal;
#endif

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Intel RealSense D455 with the realsense2_camera topic layout (namespace = TopicName,
    /// default "/camera/camera"):
    ///   {ns}/color/image_raw (rgb8), {ns}/color/image_raw/compressed (jpeg), {ns}/color/camera_info,
    ///   {ns}/depth/image_rect_raw (16UC1 mm), {ns}/depth/camera_info,
    ///   {ns}/aligned_depth_to_color/image_raw (16UC1 mm, colour intrinsics), {ns}/aligned_depth_to_color/camera_info,
    ///   {ns}/depth/color/points (XYZRGB PointCloud2, off by default).
    /// Two cameras: colour (HFOV 90 deg) and depth (HFOV 87 deg, ~58 deg vertical at 16:9).
    /// The colour render also yields the aligned depth (same pose and intrinsics as colour).
    /// Depth noise follows Intel's stereo model: disparity d = f B / z gets N(0, subpixel) noise,
    /// so the RMS error grows with z^2 (about 30 mm at 4 m for 848x480, subpixel 0.08, B = 95 mm),
    /// plus 0 (invalid) below min Z / beyond max range, random holes and edge dropout.
    /// Rendering is scheduled by <see cref="CameraRenderManager"/>; depth uses the URP RenderGraph
    /// pass (see <see cref="UrpLinearDepth"/>).
    /// </summary>
    public class RealSenseD455Sensor : Ros2SensorBase<ImageMsg>, ICameraCaptureClient
    {
        [Header("Cameras (created as children if empty)")]
        [SerializeField, Tooltip("Camera at the colour optical centre (Unity +Z forward).")] private Camera _colorCamera;
        [SerializeField, Tooltip("Camera at the depth (left imager) optical centre.")] private Camera _depthCamera;
        [SerializeField, Tooltip("Depth camera offset from the colour camera when it is created automatically (colour camera's local axes, m).")]
        private Vector3 _autoDepthOffset = Vector3.zero;
        [SerializeField] private string _depthFrameId = "camera_depth_optical_frame";

        [Header("Colour")]
        [SerializeField] private Vector2Int _colorResolution = new Vector2Int(1280, 720);
        [SerializeField] private float _colorHfovDeg = 90f;
        [SerializeField] private bool _publishColorRaw = true;
        [SerializeField] private bool _publishColorCompressed = true;
        [SerializeField, Range(1, 100)] private int _jpegQuality = 80;
        [SerializeField] private bool _enableExposureNoise = false;
        [SerializeField] private float _exposureGainSigma = 0.03f;
        [SerializeField] private float _exposureGainTau = 2f;
        [SerializeField] private float _readNoiseSigma = 1.5f;

        [Header("Depth")]
        [SerializeField] private Vector2Int _depthResolution = new Vector2Int(848, 480);
        [SerializeField] private float _depthHfovDeg = 87f;
        [SerializeField] private bool _publishDepth = true;
        [SerializeField] private bool _publishAlignedDepth = true;
        [SerializeField, Tooltip("PointCloud2 on {ns}/depth/color/points (bandwidth heavy).")] private bool _publishPointCloud = false;
        [SerializeField] private float _pointCloudRate = 5f;

        [Header("Depth noise (Intel stereo model)")]
        [SerializeField] private bool _enableDepthNoise = true;
        [SerializeField] private float _baselineM = 0.095f;
        [SerializeField, Tooltip("Disparity noise sigma (px). ~0.05 textured, 0.08 typical, &lt;0.1 calibrated.")] private float _subpixel = 0.08f;
        [SerializeField] private float _minZ = 0.4f;
        [SerializeField] private float _maxRange = 6f;
        [SerializeField, Range(0f, 0.2f)] private float _holeFraction = 0.005f;
        [SerializeField, Range(0f, 1f)] private float _edgeDropoutProbability = 0.3f;
        [SerializeField, Tooltip("Relative depth jump to a neighbour that counts as an edge.")] private float _edgeRelativeJump = 0.05f;
        [SerializeField, Tooltip("Invalid columns on the left of the depth image (left-imager origin), px.")] private int _leftInvalidBandPx = 0;

        // Publishers
        private RosTopicState _colorRawTopic, _colorJpegTopic, _depthTopic, _alignedTopic, _pointsTopic;
        private MessagePool<ImageMsg> _depthPool, _alignedPool;
        private MessagePool<CompressedImageMsg> _jpegPool;
        private MessagePool<PointCloud2Msg> _pointsPool;
        private readonly CameraInfoPublisher _colorInfo = new CameraInfoPublisher();
        private readonly CameraInfoPublisher _depthInfo = new CameraInfoPublisher();
        private readonly CameraInfoPublisher _alignedInfo = new CameraInfoPublisher();

        // GPU targets and CPU buffers
        private RenderTexture _colorRt, _depthColorRt;
        private LinearDepthCapture _alignedCapture, _depthCapture;
        private NativeArray<byte> _rgb;
        private NativeArray<float> _alignedRaw, _depthRaw, _alignedNoisy, _depthNoisy;
        private NativeArray<PointXYZRGB_Raw> _points;
        private PointFieldMsg[] _pointFields;

        // Capture bookkeeping
        private readonly TimeMsg _stamp = new TimeMsg();
        private bool _busy, _destroying;
        private int _serial;
        private bool _wantColor, _wantAligned, _wantDepth, _wantPoints;
        private int _gotColor, _gotAligned, _gotDepth;
        private long _nextPointsNanos;
        private System.Action<AsyncGPUReadbackRequest> _onColor, _onAligned, _onDepth;
        private GaussMarkov _gain;

        // ---- Runtime API --------------------------------------------------------------
        public Camera ColorCamera => _colorCamera;
        public Camera DepthCamera => _depthCamera;
        public string ColorFrameId { get => _frameId; set => _frameId = value; }
        public string DepthFrameId { get => _depthFrameId; set => _depthFrameId = value; }
        public Vector2Int ColorResolution { get => _colorResolution; set { if (value.x > 0 && value.y > 0 && value != _colorResolution) { _colorResolution = value; if (_isInitialized) Rebuild(); } } }
        public Vector2Int DepthResolution { get => _depthResolution; set { if (value.x > 0 && value.y > 0 && value != _depthResolution) { _depthResolution = value; if (_isInitialized) Rebuild(); } } }
        public float ColorHfovDeg { get => _colorHfovDeg; set { _colorHfovDeg = Mathf.Clamp(value, 1, 179); if (_isInitialized) ApplyIntrinsics(); } }
        public float DepthHfovDeg { get => _depthHfovDeg; set { _depthHfovDeg = Mathf.Clamp(value, 1, 179); if (_isInitialized) ApplyIntrinsics(); } }
        public bool PublishColorRaw { get => _publishColorRaw; set { _publishColorRaw = value; Reregister(); } }
        public bool PublishColorCompressed { get => _publishColorCompressed; set { _publishColorCompressed = value; Reregister(); } }
        public int JpegQuality { get => _jpegQuality; set => _jpegQuality = Mathf.Clamp(value, 1, 100); }
        public bool EnableExposureNoise { get => _enableExposureNoise; set => _enableExposureNoise = value; }
        public bool PublishDepth { get => _publishDepth; set { _publishDepth = value; Reregister(); } }
        public bool PublishAlignedDepth { get => _publishAlignedDepth; set { _publishAlignedDepth = value; Reregister(); } }
        public bool PublishPointCloud { get => _publishPointCloud; set { _publishPointCloud = value; Reregister(); } }
        public float PointCloudRate { get => _pointCloudRate; set => _pointCloudRate = Mathf.Clamp(value, 0.1f, 60f); }
        public bool EnableDepthNoise { get => _enableDepthNoise; set => _enableDepthNoise = value; }
        public float BaselineM { get => _baselineM; set => _baselineM = Mathf.Max(0.001f, value); }
        public float Subpixel { get => _subpixel; set => _subpixel = Mathf.Max(0, value); }
        public float MinZ { get => _minZ; set => _minZ = Mathf.Max(0, value); }
        public float MaxRange { get => _maxRange; set => _maxRange = Mathf.Max(_minZ, value); }
        public float HoleFraction { get => _holeFraction; set => _holeFraction = Mathf.Clamp01(value); }
        public float EdgeDropoutProbability { get => _edgeDropoutProbability; set => _edgeDropoutProbability = Mathf.Clamp01(value); }
        public float EdgeRelativeJump { get => _edgeRelativeJump; set => _edgeRelativeJump = Mathf.Max(0, value); }
        public int LeftInvalidBandPx { get => _leftInvalidBandPx; set => _leftInvalidBandPx = Mathf.Max(0, value); }
        public bool PreviewRequested { get; set; }
        public RenderTexture ColorTexture => _colorRt;

        public CameraIntrinsics ColorIntrinsics => CameraIntrinsics.FromHorizontalFov(_colorResolution.x, _colorResolution.y, _colorHfovDeg);
        public CameraIntrinsics DepthIntrinsics => CameraIntrinsics.FromHorizontalFov(_depthResolution.x, _depthResolution.y, _depthHfovDeg);

        /// <summary>Expected depth RMS error (m) at range z with the current settings.</summary>
        public double ExpectedDepthRms(double z) => StereoDepthMath.DepthRms(z, DepthIntrinsics.fx, _baselineM, _subpixel);

        public RealSenseD455Sensor()
        {
            _topicName = "/camera/camera";
            _frameId = "camera_color_optical_frame";
            _publishRate = 15f;
        }

        // ---- Topics -------------------------------------------------------------------
        public string ColorTopic => _topicName + "/color/image_raw";
        public string DepthTopic => _topicName + "/depth/image_rect_raw";
        public string AlignedDepthTopic => _topicName + "/aligned_depth_to_color/image_raw";
        public string PointCloudTopic => _topicName + "/depth/color/points";

        private void Reregister()
        {
            if (_isInitialized) RegisterPublishers();
        }

        protected override void RegisterPublishers()
        {
            _colorRawTopic = _publishColorRaw ? Advertise(ColorTopic, _messagePool) : null;
            _rosTopic = _colorRawTopic;
            _colorJpegTopic = _publishColorCompressed ? Advertise(ColorTopic + "/compressed", _jpegPool) : null;
            _colorInfo.SetTopic(Advertise(_topicName + "/color/camera_info", _colorInfo.Pool));
            _depthTopic = _publishDepth ? Advertise(DepthTopic, _depthPool) : null;
            _depthInfo.SetTopic(_publishDepth ? Advertise(_topicName + "/depth/camera_info", _depthInfo.Pool) : null);
            _alignedTopic = _publishAlignedDepth ? Advertise(AlignedDepthTopic, _alignedPool) : null;
            _alignedInfo.SetTopic(_publishAlignedDepth ? Advertise(_topicName + "/aligned_depth_to_color/camera_info", _alignedInfo.Pool) : null);
            _pointsTopic = _publishPointCloud ? Advertise(PointCloudTopic, _pointsPool) : null;
        }

        // ---- Lifecycle ----------------------------------------------------------------
        protected override void PreInitialize()
        {
            _depthPool = new MessagePool<ImageMsg>(6);
            _alignedPool = new MessagePool<ImageMsg>(6);
            _jpegPool = new MessagePool<CompressedImageMsg>(6);
            _pointsPool = new MessagePool<PointCloud2Msg>(3);
            _pointFields = PointCloud2Builder.CreateXYZRGBFields();
            _onColor = OnColor;
            _onAligned = OnAligned;
            _onDepth = OnDepth;

            if (_colorCamera == null) _colorCamera = CreateChildCamera("D455_Color", transform, Vector3.zero);
            if (_depthCamera == null) _depthCamera = CreateChildCamera("D455_Depth", _colorCamera.transform, _autoDepthOffset);
            ConfigureCamera(_colorCamera, false);
            ConfigureCamera(_depthCamera, true);
            CreateTargets();
            ApplyIntrinsics();
        }

        protected override void InitSensor()
        {
            CameraRenderManager.Register(this, ((uint)StableSensorId * 0.618033988749895) % 1.0);
        }

        protected override void FixedUpdate() { }

        private static Camera CreateChildCamera(string name, Transform parent, Vector3 localPos)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPos;
            go.transform.localRotation = Quaternion.identity;
            return go.AddComponent<Camera>();
        }

        private static void ConfigureCamera(Camera cam, bool depthOnly)
        {
            cam.enabled = false;
            cam.allowMSAA = false;
            if (depthOnly) cam.allowHDR = false;
#if USING_URP
            var data = cam.GetUniversalAdditionalCameraData();
            if (data != null && depthOnly)
            {
                data.renderShadows = false;
                data.renderPostProcessing = false;
                data.antialiasing = AntialiasingMode.None;
            }
#endif
        }

        private void CreateTargets()
        {
            _colorRt = new RenderTexture(_colorResolution.x, _colorResolution.y, 24, RenderTextureFormat.ARGB32) { name = "D455_Color", antiAliasing = 1 };
            _colorRt.Create();
            _depthColorRt = new RenderTexture(_depthResolution.x, _depthResolution.y, 24, RenderTextureFormat.ARGB32) { name = "D455_DepthColor", antiAliasing = 1 };
            _depthColorRt.Create();
            _colorCamera.targetTexture = _colorRt;
            _depthCamera.targetTexture = _depthColorRt;
            _alignedCapture = new LinearDepthCapture(_colorCamera, _colorResolution.x, _colorResolution.y, "D455_AlignedDepth");
            _depthCapture = new LinearDepthCapture(_depthCamera, _depthResolution.x, _depthResolution.y, "D455_Depth");
        }

        private void ReleaseTargets()
        {
            _alignedCapture?.Dispose(); _alignedCapture = null;
            _depthCapture?.Dispose(); _depthCapture = null;
            if (_colorCamera != null) _colorCamera.targetTexture = null;
            if (_depthCamera != null) _depthCamera.targetTexture = null;
            if (_colorRt != null) { _colorRt.Release(); Destroy(_colorRt); _colorRt = null; }
            if (_depthColorRt != null) { _depthColorRt.Release(); Destroy(_depthColorRt); _depthColorRt = null; }
            if (_rgb.IsCreated) _rgb.Dispose();
            if (_alignedRaw.IsCreated) _alignedRaw.Dispose();
            if (_depthRaw.IsCreated) _depthRaw.Dispose();
            if (_alignedNoisy.IsCreated) _alignedNoisy.Dispose();
            if (_depthNoisy.IsCreated) _depthNoisy.Dispose();
            if (_points.IsCreated) _points.Dispose();
        }

        private void Rebuild()
        {
            _serial++;
            AsyncGPUReadback.WaitAllRequests();
            _busy = false;
            ReleaseTargets();
            CreateTargets();
            ApplyIntrinsics();
        }

        private void ApplyIntrinsics()
        {
            // Far clip of the depth camera only a little beyond max range keeps depth precision high.
            ColorIntrinsics.ApplyTo(_colorCamera, 0.05f, 1000f);
            DepthIntrinsics.ApplyTo(_depthCamera, 0.05f, Mathf.Max(20f, _maxRange * 2f));
        }

        protected override void OnSensorDestroy()
        {
            _destroying = true;
            CameraRenderManager.Unregister(this);
            if (_busy) AsyncGPUReadback.WaitAllRequests();
            ReleaseTargets();
            base.OnSensorDestroy();
        }

        protected override void OnReseeded() => _gain = default;

        // ---- Capture ------------------------------------------------------------------
        public float CaptureRateHz => _publishRate;

        public bool WantsCapture =>
            _enabled && _isInitialized && isActiveAndEnabled && SensorRuntime.CamerasEnabled &&
            (SensorRuntime.CanPublish || PreviewRequested);

        protected override void SampleAndPublish() { }

        public bool Capture()
        {
            if (_busy || _colorRt == null) return false;
            long now = SimClock.Nanoseconds;
            _wantPoints = _publishPointCloud && _pointsTopic != null && now >= _nextPointsNanos;
            if (_wantPoints) _nextPointsNanos = now + (long)(1e9 / Mathf.Max(0.1f, _pointCloudRate));
            _wantColor = true; // colour is needed for every output that uses the colour camera
            _wantAligned = (_publishAlignedDepth || _wantPoints) && _alignedCapture != null && _alignedCapture.IsSupported;
            _wantDepth = _publishDepth && _depthCapture != null && _depthCapture.IsSupported;

            SimClock.Stamp(_stamp);
            _serial++;
            _gotColor = _gotAligned = _gotDepth = -1;

            _colorCamera.targetTexture = _colorRt;
            _colorCamera.Render();
            if (_wantDepth)
            {
                _depthCamera.targetTexture = _depthColorRt;
                _depthCamera.Render();
            }

            _busy = true;
            AsyncGPUReadback.Request(_colorRt, 0, TextureFormat.RGB24, _onColor);
            if (_wantAligned) AsyncGPUReadback.Request(_alignedCapture.Target, 0, TextureFormat.RFloat, _onAligned);
            if (_wantDepth) AsyncGPUReadback.Request(_depthCapture.Target, 0, TextureFormat.RFloat, _onDepth);
            return true;
        }

        private void OnColor(AsyncGPUReadbackRequest r)
        {
            if (_destroying || this == null) return;
            if (r.hasError) { _busy = false; return; }
            var d = r.GetData<byte>();
            DepthImageUtil.EnsureBuffer(ref _rgb, d.Length);
            _rgb.CopyFrom(d);
            _gotColor = _serial;
            TryProcess();
        }

        private void OnAligned(AsyncGPUReadbackRequest r)
        {
            if (_destroying || this == null) return;
            if (r.hasError) { _busy = false; return; }
            var d = r.GetData<float>();
            DepthImageUtil.EnsureBuffer(ref _alignedRaw, d.Length);
            _alignedRaw.CopyFrom(d);
            _gotAligned = _serial;
            TryProcess();
        }

        private void OnDepth(AsyncGPUReadbackRequest r)
        {
            if (_destroying || this == null) return;
            if (r.hasError) { _busy = false; return; }
            var d = r.GetData<float>();
            DepthImageUtil.EnsureBuffer(ref _depthRaw, d.Length);
            _depthRaw.CopyFrom(d);
            _gotDepth = _serial;
            TryProcess();
        }

        private void TryProcess()
        {
            if (_wantColor && _gotColor != _serial) return;
            if (_wantAligned && _gotAligned != _serial) return;
            if (_wantDepth && _gotDepth != _serial) return;
            _busy = false;
            if (!SensorRuntime.CanPublish) return;

            var rng = Rng;
            var colorIntr = ColorIntrinsics;
            var depthIntr = DepthIntrinsics;
            int cw = _colorResolution.x, ch = _colorResolution.y, dw = _depthResolution.x, dh = _depthResolution.y;

            // Colour
            if (_rgb.Length >= cw * ch * 3)
            {
                if (_enableExposureNoise)
                {
                    double g = 1.0 + _gain.Step(rng, _exposureGainSigma, _exposureGainTau, 1.0 / Mathf.Max(0.1f, _publishRate));
                    new ImageNoiseJob { rgb = _rgb, gain = (float)System.Math.Max(0.0, g), readNoiseSigma = _readNoiseSigma, frameSeed = rng.NextUInt() }
                        .Schedule(cw * ch, 256).Complete();
                }
                if (_colorRawTopic != null)
                {
                    var m = _messagePool.GetOrCreateMessage();
                    SetHeader(ref m.header, _frameId, _stamp);
                    RgbCameraSensor.FillRgb8(m, _rgb, cw, ch);
                    TryPublish(_colorRawTopic, _messagePool, m);
                }
                if (_colorJpegTopic != null)
                    RgbCameraSensor.PublishJpeg(_colorJpegTopic, _jpegPool, _rgb, cw, ch, _jpegQuality, _frameId, _stamp);
                _colorInfo.Publish(colorIntr, _frameId, _stamp);
            }

            // Depth (depth imager intrinsics and pose)
            if (_wantDepth && _depthRaw.Length >= dw * dh)
            {
                DepthImageUtil.EnsureBuffer(ref _depthNoisy, dw * dh);
                if (_depthTopic != null)
                {
                    var m = _depthPool.GetOrCreateMessage();
                    SetHeader(ref m.header, _depthFrameId, _stamp);
                    DepthImageUtil.FillDepth16(m, _depthRaw, _depthNoisy, dw, dh, NoiseSettings(depthIntr.fx, rng.NextUInt(), _leftInvalidBandPx));
                    TryPublish(_depthTopic, _depthPool, m);
                }
                _depthInfo.Publish(depthIntr, _depthFrameId, _stamp);
            }

            // Aligned depth (colour pose and intrinsics; noise from the depth imager's focal length)
            if (_wantAligned && _alignedRaw.Length >= cw * ch)
            {
                DepthImageUtil.EnsureBuffer(ref _alignedNoisy, cw * ch);
                var m = _alignedPool.GetOrCreateMessage();
                SetHeader(ref m.header, _frameId, _stamp);
                DepthImageUtil.FillDepth16(m, _alignedRaw, _alignedNoisy, cw, ch, NoiseSettings(depthIntr.fx, rng.NextUInt(), 0));
                if (_alignedTopic != null)
                {
                    TryPublish(_alignedTopic, _alignedPool, m);
                    _alignedInfo.Publish(colorIntr, _frameId, _stamp);
                }
                else
                {
                    _alignedPool.AddMessage(m);
                }

                if (_wantPoints && _rgb.Length >= cw * ch * 3) PublishPoints(colorIntr, cw, ch);
            }
        }

        private void PublishPoints(in CameraIntrinsics intr, int w, int h)
        {
            int n = w * h;
            DepthImageUtil.EnsureBuffer(ref _points, n);
            new RgbdToPointCloud2Job
            {
                srcRgb = _rgb, srcDepth = _alignedNoisy,
                fx = (float)intr.fx, fy = (float)intr.fy, cx = (float)intr.cx, cy = (float)intr.cy,
                width = w, height = h, outputPoints = _points
            }.Schedule(n, 256).Complete();

            var msg = _pointsPool.GetOrCreateMessage();
            SetHeader(ref msg.header, _frameId, _stamp);
            msg.height = (uint)h; msg.width = (uint)w; msg.fields = _pointFields;
            msg.is_bigendian = false; msg.point_step = 16; msg.row_step = (uint)(w * 16); msg.is_dense = false;
            if (msg.data == null || msg.data.Length != n * 16) msg.data = new byte[n * 16];
            _points.Reinterpret<byte>(16).CopyTo(msg.data);
            TryPublish(_pointsTopic, _pointsPool, msg);
        }

        private StereoDepthNoiseJob NoiseSettings(double focalPx, uint seed, int leftBand) => new StereoDepthNoiseJob
        {
            enableNoise = _enableDepthNoise,
            focalPx = (float)focalPx,
            baselineM = _baselineM,
            subpixel = _subpixel,
            minZ = _minZ,
            maxZ = _maxRange,
            holeFraction = _holeFraction,
            edgeRelativeJump = _edgeRelativeJump,
            edgeDropoutProbability = _edgeDropoutProbability,
            leftInvalidBandPx = leftBand,
            frameSeed = seed
        };

        private static void SetHeader(ref RosMessageTypes.Std.HeaderMsg header, string frameId, TimeMsg stamp)
        {
            if (header == null) header = new RosMessageTypes.Std.HeaderMsg();
            if (header.stamp == null) header.stamp = new TimeMsg();
            SimClock.CopyTime(stamp, header.stamp);
            header.frame_id = frameId;
        }
    }
}
