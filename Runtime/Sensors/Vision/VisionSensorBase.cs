using UnityEngine;
using UnityEngine.Rendering;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Provide a base class for the camera sensors.
    /// Create the RenderTexture and manage the manual camera rendering.
    /// Download images from the GPU to the CPU.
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
        
        // Expose the RenderTexture for the UI previews.
        public RenderTexture PreviewTexture => _rt;

        protected bool _isReading = false;
        protected HeaderMsg _latestHeader;

        protected System.Action<UnityEngine.Rendering.AsyncGPUReadbackRequest> _readbackDelegate;

        protected override void PreInitialize()
        {
            _camera = GetComponent<Camera>();
            _camera.enabled = false; // Disable the automatic rendering.
            _camera.fieldOfView = _fov;
            _camera.nearClipPlane = _nearClip;
            _camera.farClipPlane = _farClip;
            
            _latestHeader = new HeaderMsg { frame_id = _frameId };
            _readbackDelegate = new System.Action<UnityEngine.Rendering.AsyncGPUReadbackRequest>(OnReadbackComplete);
            
            CreateRenderTexture();
        }

        protected abstract void CreateRenderTexture();

        // Disable the FixedUpdate method. This prevents massive CPU spikes from simultaneous rendering.
        protected override void FixedUpdate() { }

        protected virtual void LateUpdate()
        {
            if (!_enabled || !_isInitialized || _rosTopic == null) return;

            // Track the accumulator with visual frame time.
            // The small visual frames stagger the renders.
            _timeAccumulator += UnityEngine.Time.deltaTime;
            while (_timeAccumulator >= _publishInterval)
            {
                SampleAndPublish();
                _timeAccumulator -= _publishInterval;
            }
        }

        protected override void SampleAndPublish()
        {
            if (_rt == null || _camera == null || _isReading) return;

            // Render the camera manually at the publish interval.
            _camera.targetTexture = _rt;
            _camera.Render();

            // Record the render timestamp.
            RosTimeHelper.UpdateStamp(_latestHeader);

            _isReading = true;
            
            // Get the texture format from the subclass.
            TextureFormat format = GetReadbackFormat();
            
            UnityEngine.Rendering.AsyncGPUReadback.Request(_rt, 0, format, _readbackDelegate);
        }

        protected abstract TextureFormat GetReadbackFormat();

        protected virtual void OnReadbackComplete(AsyncGPUReadbackRequest request)
        {
            _isReading = false;

            if (request.hasError || _rosTopic == null)
            {
                return;
            }

            var nativeData = request.GetData<byte>();
            if (nativeData.Length == 0) return;

            // The subclass constructs the message from the NativeArray.
            // This prevents memory allocations.
            ProcessAndPublishData(nativeData, _latestHeader);
        }

        protected abstract void ProcessAndPublishData(Unity.Collections.NativeArray<byte> rawData, HeaderMsg header);

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            if (_rt != null)
            {
                _rt.Release();
                Destroy(_rt);
            }
        }
    }
}
