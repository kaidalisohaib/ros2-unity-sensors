using UnityEngine;
using sensor_msgs.msg;
using ROS2;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// RGB Camera Sensor.
    /// Publishes sensor_msgs/Image (rgb8) and sensor_msgs/CameraInfo.
    /// Can optionally publish sensor_msgs/CompressedImage (JPEG).
    /// </summary>
    public class RgbCameraSensor : VisionSensorBase<Image>
    {
        [Header("RGB Configuration")]
        [SerializeField, Tooltip("Enable sensor_msgs/CompressedImage publishing (JPEG)")]
        private bool _publishCompressed = true;
        [SerializeField, Range(1, 100)]
        private int _jpegQuality = 75;

        private IPublisher<CameraInfo> _cameraInfoPublisher;
        private CameraInfo _cameraInfoMsg;

        private IPublisher<CompressedImage> _compressedPublisher;
        private CompressedImage _compressedMsg;

        protected override void CreateRenderTexture()
        {
            // Use ARGB32 (or RGB24) for standard color
            _rt = new RenderTexture(_resolution.x, _resolution.y, 24, RenderTextureFormat.ARGB32)
            {
                name = "RgbCamera_RT",
                antiAliasing = 1,
                filterMode = FilterMode.Bilinear
            };
            _rt.Create();

            OutputTexture = new Texture2D(_resolution.x, _resolution.y, TextureFormat.RGB24, false);
        }

        protected override TextureFormat GetReadbackFormat()
        {
            // Read back as RGB24 to match ROS 'rgb8' encoding directly (no swizzling needed)
            return TextureFormat.RGB24;
        }

        protected override void InitSensor()
        {
            // Initialize main Image message
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _msg.Height = (uint)_resolution.y;
            _msg.Width = (uint)_resolution.x;
            _msg.Encoding = "rgb8";
            _msg.Is_bigendian = 0;
            _msg.Step = (uint)(_resolution.x * 3);

            // Initialize CameraInfo
            _cameraInfoMsg = new CameraInfo();
            _cameraInfoMsg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _cameraInfoMsg.Height = (uint)_resolution.y;
            _cameraInfoMsg.Width = (uint)_resolution.x;
            _cameraInfoMsg.Distortion_model = "plumb_bob";

            _cameraInfoMsg.D = new double[5];
            double[] dArr = new double[] { 0, 0, 0, 0, 0 };
            for (int i=0; i<5; i++) _cameraInfoMsg.D[i] = dArr[i];

            double f = (_resolution.y / 2.0) / Mathf.Tan(_fov * 0.5f * Mathf.Deg2Rad);
            double cx = _resolution.x / 2.0;
            double cy = _resolution.y / 2.0;

            double[] kArr = new double[] { f, 0, cx, 0, f, cy, 0, 0, 1 };
            for (int i=0; i<9; i++) _cameraInfoMsg.K[i] = kArr[i];
            
            double[] pArr = new double[] { f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0 };
            for (int i=0; i<12; i++) _cameraInfoMsg.P[i] = pArr[i];
            
            double[] rArr = new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
            for (int i=0; i<9; i++) _cameraInfoMsg.R[i] = rArr[i];

            // Create auxiliary publishers
            var qos = _useSensorQos ? Core.QosPresets.GetSensorDataQos() : Core.QosPresets.GetReliableQos();
            
            // camera_info is usually published on a topic in the same namespace
            string baseTopic = _topicName;
            if (baseTopic.EndsWith("/image_raw")) baseTopic = baseTopic.Replace("/image_raw", "");
            
            _cameraInfoPublisher = _ros2Node.CreatePublisher<CameraInfo>($"{baseTopic}/camera_info", qos);

            if (_publishCompressed)
            {
                _compressedMsg = new CompressedImage
                {
                    Header = new std_msgs.msg.Header { Frame_id = _frameId },
                    Format = "jpeg"
                };
                _compressedPublisher = _ros2Node.CreatePublisher<CompressedImage>($"{baseTopic}/image_raw/compressed", qos);
            }
        }

        protected override void ProcessAndPublishData(byte[] rawData, std_msgs.msg.Header header)
        {
            // 1. Publish raw image (zero-allocation copy via cachedData)
            _msg.Data = rawData;
            _msg.Header.Stamp = header.Stamp;
            _publisher.Publish(_msg);

            // 2. Publish CameraInfo
            _cameraInfoMsg.Header.Stamp = header.Stamp;
            _cameraInfoPublisher.Publish(_cameraInfoMsg);

            // 3. Publish Compressed Image
            if (_publishCompressed && OutputTexture != null)
            {
                // Note: ImageConversion.EncodeToJPG allocates a new byte[] every time.
                // In Unity 2022/6, it runs on the main thread.
                byte[] jpegData = ImageConversion.EncodeToJPG(OutputTexture, _jpegQuality);
                _compressedMsg.Data = jpegData;
                _compressedMsg.Header.Stamp = header.Stamp;
                _compressedPublisher.Publish(_compressedMsg);
            }
        }

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            if (_ros2Node != null)
            {
                if (_cameraInfoPublisher != null) _ros2Node.RemovePublisher((IPublisherBase)_cameraInfoPublisher);
                if (_compressedPublisher != null) _ros2Node.RemovePublisher((IPublisherBase)_compressedPublisher);
            }
        }
    }
}
