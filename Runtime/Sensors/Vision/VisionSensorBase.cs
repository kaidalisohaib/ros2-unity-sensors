using UnityEngine;
using UnityEngine.Rendering;
using Unity.Collections;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Base for single-camera sensors. The camera stays disabled; <see cref="CameraRenderManager"/>
    /// renders it on the sensor's schedule (sim time) and only when the image is needed.
    /// Each capture is stamped with the sim time at capture (<see cref="SimClock"/>), never ahead
    /// of /clock. Readback data is copied into a persistent buffer inside the callback, so it is
    /// never used after AsyncGPUReadback releases it.
    /// </summary>
    [RequireComponent(typeof(Camera))]
    public abstract class VisionSensorBase<T> : Ros2SensorBase<T>, ICameraCaptureClient where T : Message, new()
    {
        [Header("Camera")]
        [SerializeField] protected Vector2Int _resolution = new Vector2Int(640, 480);
        [SerializeField, Tooltip("Horizontal field of view (deg) with square pixels and a centred principal point.")]
        protected float _horizontalFovDeg = 70f;
        [SerializeField, Tooltip("Use fx, fy, cx, cy below instead of the horizontal FOV.")]
        protected bool _useExplicitIntrinsics = false;
        [SerializeField] protected double _fx = 0, _fy = 0, _cx = -1, _cy = -1;
        [SerializeField] protected float _nearClip = 0.05f;
        [SerializeField] protected float _farClip = 1000f;
        [SerializeField, Tooltip("Render even while not publishing (ROS disconnected), e.g. for an in-sim preview.")]
        protected bool _renderWhenNotPublishing = false;

        protected Camera _camera;
        protected RenderTexture _rt;
        protected bool _isReading;
        protected readonly TimeMsg _captureStamp = new TimeMsg();
        protected NativeArray<byte> _frame;      // persistent copy of the last readback
        protected System.Action<AsyncGPUReadbackRequest> _readbackDelegate;
        private int _captureSerial;
        private int _pendingSerial;
        protected bool _destroying;

        /// <summary>The colour target (for UI previews).</summary>
        public RenderTexture PreviewTexture => _rt;
        /// <summary>Set by a UI to keep the camera rendering while not publishing.</summary>
        public bool PreviewRequested { get; set; }
        public Camera SensorCamera => _camera;

        public Vector2Int Resolution
        {
            get => _resolution;
            set
            {
                if (value.x < 1 || value.y < 1 || value == _resolution) return;
                _resolution = value;
                if (_isInitialized) RebuildTargets();
            }
        }

        public float HorizontalFovDeg
        {
            get => _horizontalFovDeg;
            set { _horizontalFovDeg = Mathf.Clamp(value, 1f, 179f); _useExplicitIntrinsics = false; if (_isInitialized) ApplyIntrinsics(); }
        }

        /// <summary>Set explicit pinhole intrinsics (ROS pixel convention). cx/cy &lt; 0 = centred.</summary>
        public void SetIntrinsics(double fx, double fy, double cx = -1, double cy = -1)
        {
            _fx = fx; _fy = fy; _cx = cx; _cy = cy;
            _useExplicitIntrinsics = true;
            if (_isInitialized) ApplyIntrinsics();
        }

        public float NearClip { get => _nearClip; set { _nearClip = Mathf.Max(0.001f, value); if (_isInitialized) ApplyIntrinsics(); } }
        public float FarClip { get => _farClip; set { _farClip = Mathf.Max(_nearClip + 0.01f, value); if (_isInitialized) ApplyIntrinsics(); } }
        public bool RenderWhenNotPublishing { get => _renderWhenNotPublishing; set => _renderWhenNotPublishing = value; }

        /// <summary>Current intrinsics (ROS convention).</summary>
        public CameraIntrinsics Intrinsics
        {
            get
            {
                if (!_useExplicitIntrinsics || _fx <= 0 || _fy <= 0)
                    return CameraIntrinsics.FromHorizontalFov(_resolution.x, _resolution.y, _horizontalFovDeg);
                return new CameraIntrinsics
                {
                    width = _resolution.x, height = _resolution.y, fx = _fx, fy = _fy,
                    cx = _cx >= 0 ? _cx : (_resolution.x - 1) * 0.5,
                    cy = _cy >= 0 ? _cy : (_resolution.y - 1) * 0.5
                };
            }
        }

        // ---- ICameraCaptureClient -----------------------------------------------------
        public virtual float CaptureRateHz => _publishRate;

        public virtual bool WantsCapture =>
            _enabled && _isInitialized && isActiveAndEnabled && SensorRuntime.CamerasEnabled &&
            (SensorRuntime.CanPublish || PreviewRequested || _renderWhenNotPublishing);

        public virtual bool Capture()
        {
            if (_isReading || _rt == null || _camera == null) return false;
            SimClock.Stamp(_captureStamp);
            RenderCamera();
            _isReading = true;
            _pendingSerial = ++_captureSerial;
            AsyncGPUReadback.Request(_rt, 0, GetReadbackFormat(), _readbackDelegate);
            return true;
        }

        // ---- Lifecycle ----------------------------------------------------------------
        protected override void PreInitialize()
        {
            _camera = GetComponent<Camera>();
            _camera.enabled = false;
            _readbackDelegate = OnReadbackComplete;
            CreateTargets();
            ApplyIntrinsics();
        }

        protected override void InitSensor()
        {
            CameraRenderManager.Register(this, ((uint)StableSensorId * 0.618033988749895) % 1.0);
        }

        /// <summary>Rendering is driven by CameraRenderManager, not FixedUpdate.</summary>
        protected override void FixedUpdate() { }

        /// <summary>Unused: captures are issued by CameraRenderManager through <see cref="Capture"/>.</summary>
        protected override void SampleAndPublish() { }

        protected virtual void ApplyIntrinsics()
        {
            if (_camera == null) return;
            _camera.targetTexture = _rt;
            Intrinsics.ApplyTo(_camera, _nearClip, _farClip);
        }

        protected virtual void CreateTargets()
        {
            _rt = new RenderTexture(_resolution.x, _resolution.y, 24, RenderTextureFormat.ARGB32)
            {
                name = GetType().Name + "_RT",
                antiAliasing = 1,
                filterMode = FilterMode.Bilinear
            };
            _rt.Create();
            _camera.targetTexture = _rt;
        }

        protected virtual void ReleaseTargets()
        {
            if (_camera != null) _camera.targetTexture = null;
            if (_rt != null)
            {
                _rt.Release();
                Destroy(_rt);
                _rt = null;
            }
            if (_frame.IsCreated) _frame.Dispose();
        }

        protected void RebuildTargets()
        {
            _captureSerial++; // invalidate any readback in flight
            AsyncGPUReadback.WaitAllRequests();
            _isReading = false;
            ReleaseTargets();
            CreateTargets();
            ApplyIntrinsics();
            OnTargetsRebuilt();
        }

        protected virtual void OnTargetsRebuilt() { }

        protected virtual void RenderCamera()
        {
            _camera.targetTexture = _rt;
            _camera.Render();
        }

        protected abstract TextureFormat GetReadbackFormat();

        protected virtual void OnReadbackComplete(AsyncGPUReadbackRequest request)
        {
            _isReading = false;
            if (_destroying || this == null || !_isInitialized || request.hasError || _pendingSerial != _captureSerial) return;

            var data = request.GetData<byte>();
            if (data.Length == 0) return;
            if (!_frame.IsCreated || _frame.Length != data.Length)
            {
                if (_frame.IsCreated) _frame.Dispose();
                _frame = new NativeArray<byte>(data.Length, Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
            }
            _frame.CopyFrom(data);
            ProcessAndPublishData(_frame, _captureStamp);
        }

        /// <summary>Build and publish messages from the persistent frame copy (bottom-up rows, Unity texture order).</summary>
        protected abstract void ProcessAndPublishData(NativeArray<byte> frame, TimeMsg stamp);

        protected static void SetHeader(ref HeaderMsg header, string frameId, TimeMsg stamp)
        {
            if (header == null) header = new HeaderMsg();
            if (header.stamp == null) header.stamp = new TimeMsg();
            SimClock.CopyTime(stamp, header.stamp);
            header.frame_id = frameId;
        }

        protected override void OnSensorDestroy()
        {
            _destroying = true;
            CameraRenderManager.Unregister(this);
            if (_isReading) AsyncGPUReadback.WaitAllRequests();
            _isReading = false;
            ReleaseTargets();
            base.OnSensorDestroy();
        }
    }
}
