using UnityEngine;
using UnityEngine.Experimental.Rendering;
using Unity.Collections;
using Unity.Jobs;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Numerics;
using Ros2UnitySensors.Sensors.Vision.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// RGB camera: sensor_msgs/Image (rgb8) on TopicName, sensor_msgs/CompressedImage (jpeg)
    /// on TopicName + "/compressed" and sensor_msgs/CameraInfo on base + "/camera_info"
    /// (base = TopicName without "/image_raw"). JPEG is encoded from the AsyncGPUReadback data
    /// with ImageConversion.EncodeNativeArrayToJPG and copied into a reused, pooled buffer
    /// (CompressedImageMsg.dataLength), so no managed garbage per frame.
    /// Optional exposure noise: a slowly varying gain (Gauss-Markov) and per-pixel read noise.
    /// </summary>
    public class RgbCameraSensor : VisionSensorBase<ImageMsg>
    {
        [Header("Outputs")]
        [SerializeField, Tooltip("Publish sensor_msgs/Image rgb8 (high bandwidth).")]
        protected bool _publishRawImage = false;
        [SerializeField, Tooltip("Publish sensor_msgs/CompressedImage jpeg on <topic>/compressed.")]
        protected bool _publishCompressed = true;
        [SerializeField, Range(1, 100)] protected int _jpegQuality = 75;
        [SerializeField] protected bool _publishCameraInfo = true;

        [Header("Exposure noise")]
        [SerializeField] protected bool _enableExposureNoise = false;
        [SerializeField, Tooltip("Exposure gain variation (1 sigma, fraction).")] protected float _exposureGainSigma = 0.05f;
        [SerializeField, Tooltip("Correlation time of the gain variation (s).")] protected float _exposureGainTau = 2f;
        [SerializeField, Tooltip("Per-pixel read noise (1 sigma, 8-bit counts).")] protected float _readNoiseSigma = 2f;

        private RosTopicState _compressedTopic;
        private MessagePool<CompressedImageMsg> _compressedPool;
        private readonly CameraInfoPublisher _info = new CameraInfoPublisher();
        private GaussMarkov _gain;

        public bool PublishRawImage { get => _publishRawImage; set { _publishRawImage = value; if (_isInitialized) RegisterPublishers(); } }
        public bool PublishCompressed { get => _publishCompressed; set { _publishCompressed = value; if (_isInitialized) RegisterPublishers(); } }
        public int JpegQuality { get => _jpegQuality; set => _jpegQuality = Mathf.Clamp(value, 1, 100); }
        public bool PublishCameraInfo { get => _publishCameraInfo; set => _publishCameraInfo = value; }
        public bool EnableExposureNoise { get => _enableExposureNoise; set => _enableExposureNoise = value; }
        public float ExposureGainSigma { get => _exposureGainSigma; set => _exposureGainSigma = Mathf.Max(0, value); }
        public float ExposureGainTau { get => _exposureGainTau; set => _exposureGainTau = Mathf.Max(0, value); }
        public float ReadNoiseSigma { get => _readNoiseSigma; set => _readNoiseSigma = Mathf.Max(0, value); }

        public string CompressedTopic => _topicName + "/compressed";
        public string CameraInfoTopic => CameraTopics.BaseOf(_topicName) + "/camera_info";

        protected override TextureFormat GetReadbackFormat() => TextureFormat.RGB24;

        protected override void PreInitialize()
        {
            _compressedPool = new MessagePool<CompressedImageMsg>(6);
            base.PreInitialize();
        }

        protected override void RegisterPublishers()
        {
            // The raw topic is only advertised when raw images are published.
            _rosTopic = _publishRawImage ? Advertise(_topicName, _messagePool) : null;
            _compressedTopic = _publishCompressed ? Advertise(CompressedTopic, _compressedPool) : null;
            _info.SetTopic(Advertise(CameraInfoTopic, _info.Pool));
        }

        protected override void OnReseeded() => _gain = default;

        protected override void ProcessAndPublishData(NativeArray<byte> frame, TimeMsg stamp)
        {
            int w = _resolution.x, h = _resolution.y;
            if (frame.Length < w * h * 3) return;

            if (_enableExposureNoise)
            {
                var rng = Rng;
                double g = 1.0 + _gain.Step(rng, _exposureGainSigma, _exposureGainTau, 1.0 / Mathf.Max(0.1f, _publishRate));
                new ImageNoiseJob
                {
                    rgb = frame,
                    gain = (float)System.Math.Max(0.0, g),
                    readNoiseSigma = _readNoiseSigma,
                    frameSeed = rng.NextUInt()
                }.Schedule(w * h, 256).Complete();
            }

            if (_publishRawImage) PublishRgb8(frame, stamp);
            if (_publishCompressed && _compressedTopic != null) PublishJpeg(_compressedTopic, _compressedPool, frame, w, h, _jpegQuality, _frameId, stamp);
            if (_publishCameraInfo) _info.Publish(Intrinsics, _frameId, stamp);
        }

        private void PublishRgb8(NativeArray<byte> frame, TimeMsg stamp)
        {
            if (_rosTopic == null || !SensorRuntime.CanPublish) return;
            var msg = _messagePool.GetOrCreateMessage();
            SetHeader(ref msg.header, _frameId, stamp);
            FillRgb8(msg, frame, _resolution.x, _resolution.y);
            Publish(msg);
        }

        /// <summary>Fill an rgb8 ImageMsg from a bottom-up RGB24 buffer (rows flipped to top-down).</summary>
        public static unsafe void FillRgb8(ImageMsg msg, NativeArray<byte> frame, int w, int h)
        {
            msg.height = (uint)h;
            msg.width = (uint)w;
            msg.encoding = "rgb8";
            msg.is_bigendian = 0;
            msg.step = (uint)(w * 3);
            int len = w * h * 3;
            if (msg.data == null || msg.data.Length != len) msg.data = new byte[len];
            fixed (byte* dst = msg.data)
            {
                new FlipRowsJob { src = frame, dstPtr = dst, rowStride = w * 3, height = h }.Schedule(h, 16).Complete();
            }
        }

        /// <summary>
        /// Encode a bottom-up RGB24 buffer to JPEG (upright) into a pooled CompressedImageMsg and publish.
        /// The encode runs on a worker thread (<see cref="JpegEncodeQueue"/>) and the message goes out on the next frame.
        /// The message's byte[] is reused and grown with headroom; dataLength carries the real size.
        /// </summary>
        public static void PublishJpeg(RosTopicState topic, MessagePool<CompressedImageMsg> pool, NativeArray<byte> frame,
                                       int w, int h, int quality, string frameId, TimeMsg stamp)
        {
            if (!SensorRuntime.CanPublish) return;
            if (topic != null)
            {
                var qm = pool.GetOrCreateMessage();
                SetHeader(ref qm.header, frameId, stamp);
                qm.format = "jpeg";
                if (JpegEncodeQueue.TryQueue(frame, w, h, quality, qm, topic, pool)) return;
                pool.AddMessage(qm);
            }
            NativeArray<byte> jpg = ImageConversion.EncodeNativeArrayToJPG(frame, GraphicsFormat.R8G8B8_SRGB, (uint)w, (uint)h, (uint)(w * 3), quality);
            try
            {
                var m = pool.GetOrCreateMessage();
                SetHeader(ref m.header, frameId, stamp);
                m.format = "jpeg";
                int n = jpg.Length;
                if (m.data == null || m.data.Length < n) m.data = new byte[Mathf.Max(n + n / 2, 64 * 1024)];
                NativeArray<byte>.Copy(jpg, 0, m.data, 0, n);
                m.dataLength = n;
                TryPublish(topic, pool, m);
            }
            finally
            {
                jpg.Dispose();
            }
        }
    }
}
