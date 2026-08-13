using UnityEngine;
using UnityEngine.Rendering;
using ROS2;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Base class for all camera-based vision sensors.
    /// Manages RenderTexture creation, manual camera rendering to sync with physics/sensor loops,
    /// and AsyncGPUReadback to avoid main-thread stalls.
    /// </summary>
    [RequireComponent(typeof(Camera))]
    public abstract class VisionSensorBase<T> : Ros2SensorBase<T> where T : Message, new()
    {
        [Header("Vision Configuration")]
        [SerializeField] protected Vector2Int _resolution = new Vector2Int(640, 480);
        [SerializeField] protected float _fov = 60f;
        [SerializeField] protected float _nearClip = 0.1f;
        [SerializeField] protected float _farClip = 100f;

        protected Camera _camera;
        protected RenderTexture _rt;
        
        // Expose the Texture2D so external UI scripts can visualize it
        public Texture2D OutputTexture { get; protected set; }

        protected bool _isReading = false;
        protected byte[] _cachedData;
        protected std_msgs.msg.Header _latestHeader;

        protected override void PreInitialize()
        {
            _camera = GetComponent<Camera>();
            _camera.enabled = false; // Disable automatic rendering to sync with our sensor loop
            _camera.fieldOfView = _fov;
            _camera.nearClipPlane = _nearClip;
            _camera.farClipPlane = _farClip;
            
            _latestHeader = new std_msgs.msg.Header { Frame_id = _frameId };
            
            CreateRenderTexture();
        }

        protected abstract void CreateRenderTexture();

        protected override void SampleAndPublish()
        {
            if (_rt == null || _camera == null || _isReading) return;

            // Render manually at exactly the sensor publish interval
            _camera.targetTexture = _rt;
            _camera.Render();

            // Record the timestamp when the frame was actually rendered
            Utils.RosTimeHelper.UpdateStamp(_latestHeader.Stamp);

            _isReading = true;
            
            // Depends on the texture format used by the subclass
            TextureFormat format = GetReadbackFormat();
            
            AsyncGPUReadback.Request(_rt, 0, format, OnReadbackComplete);
        }

        protected abstract TextureFormat GetReadbackFormat();

        private void OnReadbackComplete(AsyncGPUReadbackRequest request)
        {
            _isReading = false;

            if (request.hasError || _ros2Node == null)
            {
                return;
            }

            var data = request.GetData<byte>();
            if (data.Length == 0) return;

            if (_cachedData == null || _cachedData.Length != data.Length)
            {
                _cachedData = new byte[data.Length];
            }

            // Copy from native to managed array
            data.CopyTo(_cachedData);

            // Update the public Texture2D for UI visualization
            if (OutputTexture != null)
            {
                OutputTexture.LoadRawTextureData(_cachedData);
                OutputTexture.Apply();
            }

            // Let subclass construct and publish the message
            ProcessAndPublishData(_cachedData, _latestHeader);
        }

        protected abstract void ProcessAndPublishData(byte[] rawData, std_msgs.msg.Header header);

        protected override void OnSensorDestroy()
        {
            if (_rt != null)
            {
                _rt.Release();
                Destroy(_rt);
            }
            if (OutputTexture != null)
            {
                Destroy(OutputTexture);
            }
        }
    }
}
