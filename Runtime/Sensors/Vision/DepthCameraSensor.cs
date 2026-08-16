using UnityEngine;
using UnityEngine.Rendering;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Burst;
using Unity.Jobs;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using Ros2UnitySensors.Sensors.Vision.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Simulate a depth camera sensor.
    /// Publishes sensor_msgs/Image with 32FC1 encoding (meters).
    /// </summary>
    public class DepthCameraSensor : VisionSensorBase<ImageMsg>
    {
        [Header("Depth Configuration")]
        [SerializeField, Tooltip("Material using Sensor/URPLinearDepthBlit or HDRPLinearDepthBlit")]
        private Material _linearDepthMaterial;

        [SerializeField, Tooltip("Enable sensor_msgs/Image (32FC1) publishing.")]
        private bool _publishRawImage = true;
        
        [SerializeField, Tooltip("Enable sensor_msgs/CompressedImage (16UC1 PNG) publishing.")]
        private bool _publishCompressed = false;

        private RosTopicState _cameraInfoTopic;
        private MessagePool<CameraInfoMsg> _cameraInfoPool;

        private RosTopicState _compressedTopic;
        private MessagePool<CompressedImageMsg> _compressedPool;

        private RenderTexture _dummyDepthRt;

#if USING_HDRP
        private UnityEngine.Rendering.HighDefinition.CustomPassVolume _hdrpPassVolume;
        private HDRPDepthCapturePass _hdrpDepthPass;
#endif

        private double[] _cachedD;
        private double[] _cachedK;
        private double[] _cachedP;
        private double[] _cachedR;

        protected override void CreateRenderTexture()
        {
            // Set depth bits to 0. The target only stores the 32-bit float.
            _rt = new RenderTexture(_resolution.x, _resolution.y, 0, RenderTextureFormat.RFloat)
            {
                name = "DepthCamera_LinearRT",
                filterMode = FilterMode.Point
            };
            _rt.Create();
            
            if (_linearDepthMaterial == null)
            {
#if USING_HDRP
                Shader shader = Shader.Find("Sensor/HDRPLinearDepthBlit");
#else
                Shader shader = Shader.Find("Sensor/URPLinearDepthBlit");
#endif
                if (shader != null)
                {
                    _linearDepthMaterial = new Material(shader);
                }
                else
                {
                    Debug.LogError("[DepthCameraSensor] Depth blit shader not found!");
                }
            }
        }

        protected override TextureFormat GetReadbackFormat()
        {
            return TextureFormat.RFloat;
        }

        private bool _isReversedZ;

        protected override void InitSensor()
        {
            _isReversedZ = SystemInfo.usesReversedZBuffer;
            
            // Disable expensive rendering features.
            if (_camera != null)
            {
                _camera.allowHDR = false;
                _camera.allowMSAA = false;
            }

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
                _hdrpDepthPass.outputRenderTexture = _rt;
            }
#endif

            string baseTopic = _topicName;
            if (baseTopic.EndsWith("/image_rect_raw")) baseTopic = baseTopic.Substring(0, baseTopic.Length - "/image_rect_raw".Length);
            if (baseTopic.EndsWith("/image_raw")) baseTopic = baseTopic.Substring(0, baseTopic.Length - "/image_raw".Length);
            
            _cameraInfoTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<CameraInfoMsg>($"{baseTopic}/camera_info");
            _cameraInfoPool = new MessagePool<CameraInfoMsg>(3);
            _cameraInfoTopic.SetMessagePool(_cameraInfoPool);

            if (_publishCompressed)
            {
                _compressedTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<CompressedImageMsg>($"{_topicName}/compressed");
                _compressedPool = new MessagePool<CompressedImageMsg>(3);
                _compressedTopic.SetMessagePool(_compressedPool);
            }

            // Cache intrinsic matrices.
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

        protected override void SampleAndPublish()
        {
            if (_rt == null || _camera == null || _isReading) return;

#if USING_HDRP
            // The CustomPass handles the depth blit.
            // Use a dummy target to sink the output.
            if (_dummyDepthRt == null || _dummyDepthRt.width != 1 || _dummyDepthRt.height != 1)
            {
                if (_dummyDepthRt != null) RenderTexture.ReleaseTemporary(_dummyDepthRt);
                _dummyDepthRt = RenderTexture.GetTemporary(1, 1, 0, RenderTextureFormat.ARGB32);
            }

            var oldTarget = _camera.targetTexture;
            _camera.targetTexture = _dummyDepthRt;
            _camera.Render();
            _camera.targetTexture = oldTarget;
#else
            // Blit the depth target manually.
            if (_dummyDepthRt == null || _dummyDepthRt.width != _resolution.x || _dummyDepthRt.height != _resolution.y)
            {
                if (_dummyDepthRt != null) RenderTexture.ReleaseTemporary(_dummyDepthRt);
                _dummyDepthRt = RenderTexture.GetTemporary(_resolution.x, _resolution.y, 32, RenderTextureFormat.Depth);
            }

            var oldTarget = _camera.targetTexture;
            _camera.targetTexture = _dummyDepthRt;
            _camera.Render();
            _camera.targetTexture = oldTarget;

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
                Graphics.Blit(_dummyDepthRt, _rt, _linearDepthMaterial);
            }
#endif

            Ros2UnitySensors.Utils.RosTimeHelper.UpdateStamp(_latestHeader);
            _isReading = true;

            UnityEngine.Rendering.AsyncGPUReadback.Request(_rt, 0, GetReadbackFormat(), _readbackDelegate);
        }

        protected override void ProcessAndPublishData(NativeArray<byte> rawData, HeaderMsg header)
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
                msg.encoding = "32FC1";
                msg.is_bigendian = 0;
                msg.step = (uint)(_resolution.x * 4); // 4 bytes per float

                if (msg.data == null || msg.data.Length != rawData.Length)
                {
                    msg.data = new byte[rawData.Length];
                }

                // Flip the rows using Burst.
                unsafe
                {
                    fixed (byte* dstPtr = msg.data)
                    {
                        var job = new FlipRowsJob
                        {
                            src = rawData,
                            dstPtr = dstPtr,
                            rowStride = _resolution.x * 4,
                            height = _resolution.y
                        };
                        job.Schedule(_resolution.y, 16).Complete();
                    }
                }
                
                _rosTopic.Publish(msg);
            }

            // Publish the compressed image.
            if (_publishCompressed)
            {
                var compMsg = _compressedPool.GetOrCreateMessage();
                if (compMsg.header == null) compMsg.header = new HeaderMsg();
                compMsg.header.stamp = header.stamp;
                compMsg.header.frame_id = header.frame_id;
                compMsg.format = "16UC1; png";

                NativeArray<ushort> depth16 = new NativeArray<ushort>(_resolution.x * _resolution.y, Allocator.TempJob);

                var convertJob = new FloatToUShortJob
                {
                    srcDepthMeters = rawData.Reinterpret<float>(1),
                    dstDepthMillimeters = depth16
                };
                convertJob.Schedule(depth16.Length, 64).Complete();

                NativeArray<byte> pngBytes = ImageConversion.EncodeNativeArrayToPNG(
                    depth16.Reinterpret<byte>(2), 
                    UnityEngine.Experimental.Rendering.GraphicsFormat.R16_UNorm, 
                    (uint)_resolution.x, 
                    (uint)_resolution.y
                );

                depth16.Dispose();

                if (compMsg.data == null || compMsg.data.Length != pngBytes.Length)
                {
                    compMsg.data = new byte[pngBytes.Length];
                }
                pngBytes.CopyTo(compMsg.data);
                pngBytes.Dispose();

                _compressedTopic.Publish(compMsg);
            }

            // Publish CameraInfo.
            var infoMsg = _cameraInfoPool.GetOrCreateMessage();
            if (infoMsg.header == null) infoMsg.header = new HeaderMsg();
            infoMsg.header.stamp = header.stamp;
            infoMsg.header.frame_id = header.frame_id;
            infoMsg.height = (uint)_resolution.y;
            infoMsg.width = (uint)_resolution.x;
            infoMsg.distortion_model = "plumb_bob";

            infoMsg.d = _cachedD;
            infoMsg.k = _cachedK;
            infoMsg.p = _cachedP;
            infoMsg.r = _cachedR;

            _cameraInfoTopic.Publish(infoMsg);
        }

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            if (_dummyDepthRt != null)
            {
                RenderTexture.ReleaseTemporary(_dummyDepthRt);
                _dummyDepthRt = null;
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
