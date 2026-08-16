using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Utils;
using Unity.Collections;
using Unity.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Simulate an RGB-D camera sensor.
    /// Combine the depth and RGB textures. Publish sensor_msgs/PointCloud2.
    /// Use a Burst job to unproject pixels into 3D space.
    /// </summary>
    public class RgbdCameraSensor : VisionSensorBase<PointCloud2Msg>
    {
        [Header("RGB-D Configuration")]
        [SerializeField, Tooltip("Material using Sensor/URPLinearDepthBlit or HDRPLinearDepthBlit")]
        private Material _linearDepthMaterial;

        private RenderTexture _dummyDepthRt;
        private RenderTexture _depthRt;

#if USING_HDRP
        private UnityEngine.Rendering.HighDefinition.CustomPassVolume _hdrpPassVolume;
        private HDRPDepthCapturePass _hdrpDepthPass;
#endif

        private bool _rgbReady = false;
        private bool _depthReady = false;
        
        private NativeArray<byte> _rgbData;
        private NativeArray<float> _depthData;

        private float _fx;
        private float _fy;
        private float _cx;
        private float _cy;
        private bool _isReversedZ;

        protected override void CreateRenderTexture()
        {
            _rt = new RenderTexture(_resolution.x, _resolution.y, 24, RenderTextureFormat.ARGB32)
            {
                name = "RgbdCamera_RgbRT",
                antiAliasing = 1,
                filterMode = FilterMode.Bilinear
            };
            _rt.Create();

            _depthRt = new RenderTexture(_resolution.x, _resolution.y, 0, RenderTextureFormat.RFloat)
            {
                name = "RgbdCamera_LinearDepthRT",
                filterMode = FilterMode.Point
            };
            _depthRt.Create();

            if (_linearDepthMaterial == null)
            {
#if USING_HDRP
                Shader shader = Shader.Find("Sensor/HDRPLinearDepthBlit");
#else
                Shader shader = Shader.Find("Sensor/URPLinearDepthBlit");
#endif
                if (shader != null) _linearDepthMaterial = new Material(shader);
            }
        }

        protected override TextureFormat GetReadbackFormat()
        {
            return TextureFormat.RGB24;
        }

        protected override void InitSensor()
        {
            _isReversedZ = SystemInfo.usesReversedZBuffer;

            // Cache intrinsic matrices.
            _fx = (float)((_resolution.y / 2.0) / Mathf.Tan(_fov * 0.5f * Mathf.Deg2Rad));
            _fy = _fx;
            _cx = _resolution.x / 2.0f;
            _cy = _resolution.y / 2.0f;

#if USING_HDRP
            _hdrpPassVolume = _camera.gameObject.GetComponent<UnityEngine.Rendering.HighDefinition.CustomPassVolume>();
            if (_hdrpPassVolume == null)
                _hdrpPassVolume = _camera.gameObject.AddComponent<UnityEngine.Rendering.HighDefinition.CustomPassVolume>();

            _hdrpPassVolume.isGlobal = false;
            _hdrpPassVolume.targetCamera = _camera;
            _hdrpPassVolume.injectionPoint = UnityEngine.Rendering.HighDefinition.CustomPassInjectionPoint.AfterPostProcess;

            _hdrpDepthPass = _hdrpPassVolume.AddPassOfType<HDRPDepthCapturePass>() as HDRPDepthCapturePass;
            if (_hdrpDepthPass != null)
            {
                _hdrpDepthPass.name = "DepthCapture_Linear";
                _hdrpDepthPass.linearDepthMaterial = _linearDepthMaterial;
                _hdrpDepthPass.outputRenderTexture = _depthRt;
            }
#endif
        }

        protected override void SampleAndPublish()
        {
            if (_rt == null || _camera == null || _isReading) return;

#if USING_HDRP
            // Render Color and Depth.
            var oldTarget = _camera.targetTexture;
            _camera.targetTexture = _rt;
            _camera.Render();
            _camera.targetTexture = oldTarget;
            // The HDRPDepthCapturePass writes the depth buffer.
#else
            if (_dummyDepthRt == null || _dummyDepthRt.width != _resolution.x || _dummyDepthRt.height != _resolution.y)
            {
                if (_dummyDepthRt != null) RenderTexture.ReleaseTemporary(_dummyDepthRt);
                _dummyDepthRt = RenderTexture.GetTemporary(_resolution.x, _resolution.y, 32, RenderTextureFormat.Depth);
            }

            var oldTarget = _camera.targetTexture;

            // Render Color.
            _camera.targetTexture = _rt;
            _camera.Render();

            // Render Depth.
            bool oldAllowHDR = _camera.allowHDR;
            bool oldAllowMSAA = _camera.allowMSAA;
            _camera.allowHDR = false;
            _camera.allowMSAA = false;
            
            _camera.targetTexture = _dummyDepthRt;
            _camera.Render();

            // Restore settings.
            _camera.allowHDR = oldAllowHDR;
            _camera.allowMSAA = oldAllowMSAA;
            _camera.targetTexture = oldTarget;

            // Linearize Depth.
            if (_linearDepthMaterial != null)
            {
                float near = _camera.nearClipPlane;
                float far = _camera.farClipPlane;
                
                Vector4 zParams = new Vector4();
                if (_isReversedZ)
                {
                    zParams.x = -1.0f + (far / near);
                    zParams.y = 1.0f;
                    zParams.z = zParams.x / far;
                    zParams.w = 1.0f / far;
                }
                else
                {
                    zParams.x = 1.0f - (far / near);
                    zParams.y = far / near;
                    zParams.z = zParams.x / far;
                    zParams.w = zParams.y / far;
                }
                _linearDepthMaterial.SetVector("_CustomZBufferParams", zParams);
                Graphics.Blit(_dummyDepthRt, _depthRt, _linearDepthMaterial);
            }
#endif

            RosTimeHelper.UpdateStamp(_latestHeader);

            // Start the AsyncGPUReadback requests.
            _isReading = true;
            _rgbReady = false;
            _depthReady = false;

            UnityEngine.Rendering.AsyncGPUReadback.Request(_rt, 0, TextureFormat.RGB24, OnRgbReadbackComplete);
            UnityEngine.Rendering.AsyncGPUReadback.Request(_depthRt, 0, TextureFormat.RFloat, OnDepthReadbackComplete);
        }

        private void OnRgbReadbackComplete(UnityEngine.Rendering.AsyncGPUReadbackRequest request)
        {
            if (request.hasError || _rosTopic == null)
            {
                _isReading = false;
                return;
            }

            _rgbData = request.GetData<byte>();
            _rgbReady = true;
            TryProcessCombined();
        }

        private void OnDepthReadbackComplete(UnityEngine.Rendering.AsyncGPUReadbackRequest request)
        {
            if (request.hasError || _rosTopic == null)
            {
                _isReading = false;
                return;
            }

            _depthData = request.GetData<float>();
            _depthReady = true;
            TryProcessCombined();
        }

        private void TryProcessCombined()
        {
            if (!_rgbReady || !_depthReady) return;

            ProcessAndPublishData(_rgbData, _latestHeader);
            
            _isReading = false;
            _rgbReady = false;
            _depthReady = false;
        }

        protected override void ProcessAndPublishData(NativeArray<byte> dummyData, HeaderMsg header)
        {
            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.stamp = header.stamp;
            msg.header.frame_id = header.frame_id;
            
            msg.height = (uint)_resolution.y;
            msg.width = (uint)_resolution.x;
            msg.fields = PointCloud2Builder.CreateXYZRGBFields();
            msg.is_bigendian = false;
            msg.point_step = 16;
            msg.row_step = (uint)(_resolution.x * 16);
            msg.is_dense = false;

            int totalBytes = _resolution.x * _resolution.y * 16;
            if (msg.data == null || msg.data.Length != totalBytes)
            {
                msg.data = new byte[totalBytes];
            }

            NativeArray<Ros2UnitySensors.Sensors.Vision.Jobs.PointXYZRGB_Raw> outputPoints = 
                new NativeArray<Ros2UnitySensors.Sensors.Vision.Jobs.PointXYZRGB_Raw>(_resolution.x * _resolution.y, Allocator.TempJob);

            var job = new Ros2UnitySensors.Sensors.Vision.Jobs.RgbdToPointCloud2Job
            {
                srcRgb = _rgbData,
                srcDepth = _depthData,
                fx = _fx,
                fy = _fy,
                cx = _cx,
                cy = _cy,
                width = _resolution.x,
                height = _resolution.y,
                outputPoints = outputPoints
            };
            
            job.Schedule(_resolution.x * _resolution.y, 64).Complete();

            // Reinterpret the struct array as bytes. Copy the bytes to the managed ROS array.
            var byteView = outputPoints.Reinterpret<byte>(16);
            byteView.CopyTo(msg.data);
            
            outputPoints.Dispose();

            _rosTopic.Publish(msg);
        }

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            if (_dummyDepthRt != null)
            {
                RenderTexture.ReleaseTemporary(_dummyDepthRt);
                _dummyDepthRt = null;
            }
            if (_depthRt != null)
            {
                _depthRt.Release();
                Destroy(_depthRt);
                _depthRt = null;
            }

#if USING_HDRP
            if (_hdrpPassVolume != null && _hdrpDepthPass != null)
            {
                _hdrpPassVolume.customPasses.Remove(_hdrpDepthPass);
            }
#endif
        }
    }
}
