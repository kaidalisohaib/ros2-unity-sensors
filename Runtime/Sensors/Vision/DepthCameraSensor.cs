using UnityEngine;
using UnityEngine.Rendering;
using sensor_msgs.msg;
using ROS2;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Depth Camera Sensor.
    /// Publishes sensor_msgs/Image with encoding 32FC1 (meters).
    /// Uses a custom replacement shader or standard depth buffer to extract linear depth.
    /// </summary>
    public class DepthCameraSensor : VisionSensorBase<Image>
    {
        [Header("Depth Configuration")]
        [SerializeField, Tooltip("Material with a shader that outputs linear depth in RFloat")]
        private Material _linearDepthMaterial;

        private IPublisher<CameraInfo> _cameraInfoPublisher;
        private CameraInfo _cameraInfoMsg;

        protected override void CreateRenderTexture()
        {
            // RFloat represents 32-bit floating point depth in meters
            _rt = new RenderTexture(_resolution.x, _resolution.y, 32, RenderTextureFormat.RFloat)
            {
                name = "DepthCamera_RT",
                filterMode = FilterMode.Point // Point filtering to avoid interpolating depth edges
            };
            _rt.Create();

            OutputTexture = new Texture2D(_resolution.x, _resolution.y, TextureFormat.RFloat, false);
            
            if (_linearDepthMaterial != null)
            {
                _camera.SetReplacementShader(_linearDepthMaterial.shader, "");
            }
            else
            {
                Debug.LogWarning("[DepthCameraSensor] No linear depth material provided! Depth output may be incorrect.");
            }
        }

        protected override TextureFormat GetReadbackFormat()
        {
            return TextureFormat.RFloat;
        }

        protected override void InitSensor()
        {
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _msg.Height = (uint)_resolution.y;
            _msg.Width = (uint)_resolution.x;
            _msg.Encoding = "32FC1";
            _msg.Is_bigendian = 0;
            _msg.Step = (uint)(_resolution.x * 4); // 4 bytes per float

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

            var qos = _useSensorQos ? Core.QosPresets.GetSensorDataQos() : Core.QosPresets.GetReliableQos();
            string baseTopic = _topicName.Replace("/image_rect_raw", "");
            
            _cameraInfoPublisher = _ros2Node.CreatePublisher<CameraInfo>($"{baseTopic}/camera_info", qos);
        }

        protected override void ProcessAndPublishData(byte[] rawData, std_msgs.msg.Header header)
        {
            // Zero-allocation copy via cachedData
            _msg.Data = rawData;
            _msg.Header.Stamp = header.Stamp;
            _publisher.Publish(_msg);

            _cameraInfoMsg.Header.Stamp = header.Stamp;
            _cameraInfoPublisher.Publish(_cameraInfoMsg);
        }

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            if (_ros2Node != null && _cameraInfoPublisher != null)
            {
                _ros2Node.RemovePublisher((IPublisherBase)_cameraInfoPublisher);
            }
        }
    }
}
