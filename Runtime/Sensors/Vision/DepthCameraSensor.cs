using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Experimental.Rendering;
using Unity.Collections;
using Unity.Jobs;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Vision.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    public enum DepthEncoding { Float32Metres, UInt16Millimetres }

    /// <summary>
    /// Generic depth camera: sensor_msgs/Image 32FC1 (metres, NaN = no return) or 16UC1
    /// (millimetres, 0 = no return) plus camera_info. Depth comes from <see cref="LinearDepthCapture"/>
    /// (URP RenderGraph pass or HDRP custom pass). For a RealSense D455 use <see cref="RealSenseD455Sensor"/>.
    /// </summary>
    public class DepthCameraSensor : VisionSensorBase<ImageMsg>
    {
        [Header("Depth")]
        [SerializeField] private DepthEncoding _encoding = DepthEncoding.Float32Metres;
        [SerializeField] private float _minRange = 0.1f;
        [SerializeField] private float _maxRange = 50f;
        [SerializeField, Tooltip("Also publish 16UC1 PNG on <topic>/compressedDepth-style <topic>/compressed (allocates per frame).")]
        private bool _publishCompressed = false;

        private LinearDepthCapture _depth;
        private RosTopicState _compressedTopic;
        private MessagePool<CompressedImageMsg> _compressedPool;
        private readonly CameraInfoPublisher _info = new CameraInfoPublisher();
        private NativeArray<ushort> _mm;
        private NativeArray<float> _scratch;

        public DepthEncoding Encoding { get => _encoding; set => _encoding = value; }
        public float MinRange { get => _minRange; set => _minRange = Mathf.Max(0, value); }
        public float MaxRange { get => _maxRange; set => _maxRange = Mathf.Max(_minRange, value); }

        protected override TextureFormat GetReadbackFormat() => TextureFormat.RFloat;

        protected override void PreInitialize()
        {
            _compressedPool = new MessagePool<CompressedImageMsg>(4);
            base.PreInitialize();
            _camera.allowHDR = false;
            _camera.allowMSAA = false;
        }

        protected override void RegisterPublishers()
        {
            base.RegisterPublishers();
            _compressedTopic = _publishCompressed ? Advertise(_topicName + "/compressed", _compressedPool) : null;
            _info.SetTopic(Advertise(CameraTopics.BaseOf(_topicName) + "/camera_info", _info.Pool));
        }

        protected override void CreateTargets()
        {
            base.CreateTargets();
            _depth = new LinearDepthCapture(_camera, _resolution.x, _resolution.y, "DepthCamera_Linear");
        }

        protected override void ReleaseTargets()
        {
            _depth?.Dispose();
            _depth = null;
            if (_mm.IsCreated) _mm.Dispose();
            if (_scratch.IsCreated) _scratch.Dispose();
            base.ReleaseTargets();
        }

        public override bool Capture()
        {
            if (_isReading || _depth == null || !_depth.IsSupported) return false;
            SimClock.Stamp(_captureStamp);
            RenderCamera();
            _isReading = true;
            AsyncGPUReadback.Request(_depth.Target, 0, TextureFormat.RFloat, _readbackDelegate);
            return true;
        }

        protected override unsafe void ProcessAndPublishData(NativeArray<byte> frame, TimeMsg stamp)
        {
            int w = _resolution.x, h = _resolution.y, n = w * h;
            if (frame.Length < n * 4) return;
            var metres = frame.Reinterpret<float>(1);

            if (_encoding == DepthEncoding.Float32Metres)
            {
                if (_rosTopic != null && SensorRuntime.CanPublish)
                {
                    var msg = _messagePool.GetOrCreateMessage();
                    SetHeader(ref msg.header, _frameId, stamp);
                    msg.height = (uint)h; msg.width = (uint)w; msg.encoding = "32FC1"; msg.is_bigendian = 0; msg.step = (uint)(w * 4);
                    if (msg.data == null || msg.data.Length != n * 4) msg.data = new byte[n * 4];
                    fixed (byte* dst = msg.data)
                    {
                        new DepthToFloatImageJob { srcMetres = metres, dst = (float*)dst, width = w, height = h, minZ = _minRange, maxZ = _maxRange }
                            .Schedule(n, 256).Complete();
                    }
                    Publish(msg);
                }
            }
            else
            {
                if (_rosTopic != null && SensorRuntime.CanPublish)
                {
                    var msg = _messagePool.GetOrCreateMessage();
                    SetHeader(ref msg.header, _frameId, stamp);
                    DepthImageUtil.EnsureBuffer(ref _scratch, n);
                    DepthImageUtil.FillDepth16(msg, metres, _scratch, w, h, NoNoise(w, h));
                    Publish(msg);
                }
            }

            if (_compressedTopic != null && SensorRuntime.CanPublish)
            {
                if (!_mm.IsCreated || _mm.Length != n) { if (_mm.IsCreated) _mm.Dispose(); _mm = new NativeArray<ushort>(n, Allocator.Persistent); }
                DepthImageUtil.EnsureBuffer(ref _scratch, n);
                var job = NoNoise(w, h);
                job.srcMetres = metres; job.outMetres = _scratch; job.millimetresBottomUp = true;
                job.outMillimetres = (ushort*)Unity.Collections.LowLevel.Unsafe.NativeArrayUnsafeUtility.GetUnsafePtr(_mm);
                job.Schedule(n, 256).Complete();
                var png = ImageConversion.EncodeNativeArrayToPNG(_mm, GraphicsFormat.R16_UNorm, (uint)w, (uint)h);
                try
                {
                    var c = _compressedPool.GetOrCreateMessage();
                    SetHeader(ref c.header, _frameId, stamp);
                    c.format = "16UC1; png";
                    if (c.data == null || c.data.Length < png.Length) c.data = new byte[png.Length + png.Length / 2];
                    NativeArray<byte>.Copy(png, 0, c.data, 0, png.Length);
                    c.dataLength = png.Length;
                    TryPublish(_compressedTopic, _compressedPool, c);
                }
                finally { png.Dispose(); }
            }

            _info.Publish(Intrinsics, _frameId, stamp);
        }

        private StereoDepthNoiseJob NoNoise(int w, int h) => new StereoDepthNoiseJob
        {
            width = w, height = h, enableNoise = false, minZ = _minRange, maxZ = _maxRange
        };
    }
}
