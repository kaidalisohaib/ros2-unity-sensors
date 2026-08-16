using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using Ros2UnitySensors.Sensors.Vision.Jobs;
using Unity.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Simulate an RGB camera sensor.
    /// Publish sensor_msgs/Image and sensor_msgs/CameraInfo.
    /// Optionally publish sensor_msgs/CompressedImage.
    /// </summary>
    public class RgbCameraSensor : VisionSensorBase<ImageMsg>
    {
        [Header("RGB Configuration")]
        [SerializeField, Tooltip("Enable sensor_msgs/Image publishing. This uses high bandwidth.")]
        private bool _publishRawImage = false;
        [SerializeField, Tooltip("Enable sensor_msgs/CompressedImage publishing.")]
        private bool _publishCompressed = true;
        [SerializeField, Range(1, 100)]
        private int _jpegQuality = 75;

        private RosTopicState _cameraInfoTopic;
        private MessagePool<CameraInfoMsg> _cameraInfoPool;

        private RosTopicState _compressedTopic;
        private MessagePool<CompressedImageMsg> _compressedPool;

        protected override void CreateRenderTexture()
        {
            // Use ARGB32 for the color target.
            _rt = new RenderTexture(_resolution.x, _resolution.y, 24, RenderTextureFormat.ARGB32)
            {
                name = "RgbCamera_RT",
                antiAliasing = 1,
                filterMode = FilterMode.Bilinear
            };
            _rt.Create();
        }

        protected override TextureFormat GetReadbackFormat()
        {
            // Read back as RGB24. This matches the ROS encoding.
            return TextureFormat.RGB24;
        }

        private double[] _cachedD;
        private double[] _cachedK;
        private double[] _cachedP;
        private double[] _cachedR;

        protected override void InitSensor()
        {
            string baseTopic = _topicName;
            if (baseTopic.EndsWith("/image_raw")) baseTopic = baseTopic.Replace("/image_raw", "");
            
            _cameraInfoTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<CameraInfoMsg>($"{baseTopic}/camera_info");
            _cameraInfoPool = new MessagePool<CameraInfoMsg>(3);
            _cameraInfoTopic.SetMessagePool(_cameraInfoPool);

            if (_publishCompressed)
            {
                // Append the compressed topic to the camera topic.
                _compressedTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<CompressedImageMsg>($"{_topicName}/compressed");
                _compressedPool = new MessagePool<CompressedImageMsg>(3);
                _compressedTopic.SetMessagePool(_compressedPool);
            }

            // Cache the intrinsic matrices.
            _cachedD = new double[5];
            _cachedK = new double[9];
            _cachedP = new double[12];
            _cachedR = new double[9];

            double f = (_resolution.y / 2.0) / Mathf.Tan(_fov * 0.5f * Mathf.Deg2Rad);
            double cx = _resolution.x / 2.0;
            double cy = _resolution.y / 2.0;

            _cachedK[0] = f; _cachedK[1] = 0; _cachedK[2] = cx;
            _cachedK[3] = 0; _cachedK[4] = f; _cachedK[5] = cy;
            _cachedK[6] = 0; _cachedK[7] = 0; _cachedK[8] = 1;

            _cachedP[0] = f; _cachedP[1] = 0; _cachedP[2] = cx; _cachedP[3] = 0;
            _cachedP[4] = 0; _cachedP[5] = f; _cachedP[6] = cy; _cachedP[7] = 0;
            _cachedP[8] = 0; _cachedP[9] = 0; _cachedP[10] = 1; _cachedP[11] = 0;

            _cachedR[0] = 1; _cachedR[1] = 0; _cachedR[2] = 0;
            _cachedR[3] = 0; _cachedR[4] = 1; _cachedR[5] = 0;
            _cachedR[6] = 0; _cachedR[7] = 0; _cachedR[8] = 1;
        }

        protected override void ProcessAndPublishData(Unity.Collections.NativeArray<byte> rawData, HeaderMsg header)
        {
            // Publish the raw image.
            if (_publishRawImage)
            {
                var msg = _messagePool.GetOrCreateMessage();
                if (msg.header == null) msg.header = new HeaderMsg();
                
                msg.header.stamp = header.stamp;
                msg.header.frame_id = header.frame_id;
                
                msg.height = (uint)_resolution.y;
                msg.width = (uint)_resolution.x;
                msg.encoding = "rgb8";
                msg.is_bigendian = 0;
                msg.step = (uint)(_resolution.x * 3);

                if (msg.data == null || msg.data.Length != rawData.Length)
                {
                    msg.data = new byte[rawData.Length];
                }

                unsafe
                {
                    fixed (byte* dstPtr = msg.data)
                    {
                        var job = new FlipRowsJob
                        {
                            src = rawData,
                            dstPtr = dstPtr,
                            rowStride = _resolution.x * 3,
                            height = _resolution.y
                        };
                        
                        // Run across all CPU cores.
                        job.Schedule(_resolution.y, 16).Complete();
                    }
                }
                
                _rosTopic.Publish(msg);
            }

            // Publish CameraInfo.
            var infoMsg = _cameraInfoPool.GetOrCreateMessage();
            if (infoMsg.header == null) infoMsg.header = new HeaderMsg();
            infoMsg.header.stamp = header.stamp;
            infoMsg.header.frame_id = header.frame_id;
            infoMsg.height = (uint)_resolution.y;
            infoMsg.width = (uint)_resolution.x;
            infoMsg.distortion_model = "plumb_bob";

            // Use the cached array references. This prevents garbage collection.
            infoMsg.d = _cachedD;
            infoMsg.k = _cachedK;
            infoMsg.p = _cachedP;
            infoMsg.r = _cachedR;

            _cameraInfoTopic.Publish(infoMsg);

            // Publish the compressed image.
            if (_publishCompressed)
            {
                var compMsg = _compressedPool.GetOrCreateMessage();
                if (compMsg.header == null) compMsg.header = new HeaderMsg();
                compMsg.header.stamp = header.stamp;
                compMsg.header.frame_id = header.frame_id;
                compMsg.format = "jpeg";

                // Compress the NativeArray directly. This skips the managed heap.
                Unity.Collections.NativeArray<byte> jpgBytes = ImageConversion.EncodeNativeArrayToJPG(
                    rawData, 
                    UnityEngine.Experimental.Rendering.GraphicsFormat.R8G8B8_SRGB, 
                    (uint)_resolution.x, 
                    (uint)_resolution.y, 
                    quality: _jpegQuality
                );

                if (compMsg.data == null || compMsg.data.Length != jpgBytes.Length)
                {
                    compMsg.data = new byte[jpgBytes.Length];
                }
                
                // Copy the data to the ROS message buffer.
                jpgBytes.CopyTo(compMsg.data);
                
                // Dispose the unmanaged NativeArray manually. This prevents memory leaks.
                jpgBytes.Dispose();
                
                _compressedTopic.Publish(compMsg);
            }
        }
    }
}
