using UnityEngine;
using UnityEngine.Rendering;
using Unity.Collections;
using Unity.Jobs;
using RosMessageTypes.Sensor;
using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;
using Ros2UnitySensors.Sensors.Vision.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// RGB-D camera publishing an organised XYZRGB sensor_msgs/PointCloud2 in the optical frame
    /// (NaN for no return). One render gives colour and linear depth; both readbacks are copied
    /// into persistent buffers inside their callbacks (the readback arrays are only valid there),
    /// and the cloud is built once both arrived for the same capture.
    /// </summary>
    public class RgbdCameraSensor : VisionSensorBase<PointCloud2Msg>
    {
        [Header("RGB-D")]
        [SerializeField] private float _minRange = 0.1f;
        [SerializeField] private float _maxRange = 20f;

        private LinearDepthCapture _depth;
        private NativeArray<byte> _rgb;
        private NativeArray<float> _depthM;
        private NativeArray<PointXYZRGB_Raw> _points;
        private PointFieldMsg[] _fields;
        private int _serial, _rgbSerial = -1, _depthSerial = -1;
        private System.Action<AsyncGPUReadbackRequest> _rgbCb, _depthCb;

        public float MinRange { get => _minRange; set => _minRange = Mathf.Max(0, value); }
        public float MaxRange { get => _maxRange; set => _maxRange = Mathf.Max(_minRange, value); }

        protected override TextureFormat GetReadbackFormat() => TextureFormat.RGB24;

        protected override void PreInitialize()
        {
            _rgbCb = OnRgb;
            _depthCb = OnDepth;
            _fields = PointCloud2Builder.CreateXYZRGBFields();
            base.PreInitialize();
        }

        protected override void CreateTargets()
        {
            base.CreateTargets();
            _depth = new LinearDepthCapture(_camera, _resolution.x, _resolution.y, "Rgbd_Linear");
        }

        protected override void ReleaseTargets()
        {
            _depth?.Dispose();
            _depth = null;
            if (_rgb.IsCreated) _rgb.Dispose();
            if (_depthM.IsCreated) _depthM.Dispose();
            if (_points.IsCreated) _points.Dispose();
            base.ReleaseTargets();
        }

        public override bool Capture()
        {
            if (_isReading || _depth == null || !_depth.IsSupported) return false;
            SimClock.Stamp(_captureStamp);
            RenderCamera();
            _isReading = true;
            _serial++;
            AsyncGPUReadback.Request(_rt, 0, TextureFormat.RGB24, _rgbCb);
            AsyncGPUReadback.Request(_depth.Target, 0, TextureFormat.RFloat, _depthCb);
            return true;
        }

        private void OnRgb(AsyncGPUReadbackRequest r)
        {
            if (_destroying || this == null) return;
            if (r.hasError) { _isReading = false; return; }
            var d = r.GetData<byte>();
            DepthImageUtil.EnsureBuffer(ref _rgb, d.Length);
            _rgb.CopyFrom(d);
            _rgbSerial = _serial;
            TryProcess();
        }

        private void OnDepth(AsyncGPUReadbackRequest r)
        {
            if (_destroying || this == null) return;
            if (r.hasError) { _isReading = false; return; }
            var d = r.GetData<float>();
            DepthImageUtil.EnsureBuffer(ref _depthM, d.Length);
            _depthM.CopyFrom(d);
            _depthSerial = _serial;
            TryProcess();
        }

        private void TryProcess()
        {
            if (_rgbSerial != _serial || _depthSerial != _serial) return;
            _isReading = false;
            if (!SensorRuntime.CanPublish) return;

            int w = _resolution.x, h = _resolution.y, n = w * h;
            if (_rgb.Length < n * 3 || _depthM.Length < n) return;
            DepthImageUtil.EnsureBuffer(ref _points, n);
            var intr = Intrinsics;

            // Range gate: anything outside [min, max] becomes no-return.
            for (int i = 0; i < n; i++)
            {
                float z = _depthM[i];
                if (z < _minRange || z > _maxRange) _depthM[i] = 0f;
            }

            new RgbdToPointCloud2Job
            {
                srcRgb = _rgb, srcDepth = _depthM,
                fx = (float)intr.fx, fy = (float)intr.fy, cx = (float)intr.cx, cy = (float)intr.cy,
                width = w, height = h, outputPoints = _points
            }.Schedule(n, 256).Complete();

            var msg = _messagePool.GetOrCreateMessage();
            SetHeader(ref msg.header, _frameId, _captureStamp);
            msg.height = (uint)h;
            msg.width = (uint)w;
            msg.fields = _fields;
            msg.is_bigendian = false;
            msg.point_step = 16;
            msg.row_step = (uint)(w * 16);
            msg.is_dense = false;
            if (msg.data == null || msg.data.Length != n * 16) msg.data = new byte[n * 16];
            _points.Reinterpret<byte>(16).CopyTo(msg.data);
            Publish(msg);
        }

        protected override void ProcessAndPublishData(NativeArray<byte> frame, TimeMsg stamp) { }
    }
}
