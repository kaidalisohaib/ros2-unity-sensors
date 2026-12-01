using UnityEngine;
using Unity.Collections;
using Unity.Jobs;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Lidar.Jobs;
using Ros2UnitySensors.Utils;
using Random = Unity.Mathematics.Random;

namespace Ros2UnitySensors.Sensors.Lidar
{
    /// <summary>
    /// Simulate a raycast-based LiDAR sensor.
    /// Use Burst and the Unity Job System for batched physics raycasts.
    /// Construct a sensor_msgs/PointCloud2 in native memory.
    /// </summary>
    /// <summary>What to do with beams that have no valid return.</summary>
    public enum LidarInvalidPointMode { Drop, NaN }

    public class RaycastLidarSensor : Ros2SensorBase<PointCloud2Msg>
    {
        public event System.Action<NativeArray<PointXYZI_Raw>> OnDataReady;

        [Header("LiDAR Configuration")]
        [SerializeField] private ScanPattern _scanPattern;
        
        [SerializeField, Tooltip("Set the number of points to publish per frame.")]
        private int _pointsPerFrame = 18000;

        [Header("Physical Settings")]
        [SerializeField] private float _minRange = 0.5f;
        [SerializeField] private float _maxRange = 100f;
        [SerializeField] private LayerMask _layerMask = UnityEngine.Physics.DefaultRaycastLayers;
        
        [Header("Noise & Intensity")]
        [SerializeField] private float _noiseStdDev = 0.01f;
        [SerializeField] private float _maxIntensity = 255f;
        [SerializeField, Tooltip("Drop: unorganised cloud of valid points only (width varies). NaN: fixed-size cloud with NaN for no return.")]
        private LidarInvalidPointMode _invalidPointMode = LidarInvalidPointMode.Drop;

        public LidarInvalidPointMode InvalidPointMode { get => _invalidPointMode; set => _invalidPointMode = value; }
        public float MinRange { get => _minRange; set => _minRange = Mathf.Max(0, value); }
        public float MaxRange { get => _maxRange; set => _maxRange = Mathf.Max(_minRange, value); }
        public LayerMask LayerMask { get => _layerMask; set => _layerMask = value; }
        public float NoiseStdDev { get => _noiseStdDev; set => _noiseStdDev = Mathf.Max(0, value); }

        private NativeArray<PointXYZI_Raw> _compacted;
        private NativeArray<int> _compactCount;

        // Define double buffering state variables.
        private JobHandle _pendingJobHandle;
        private bool _hasPendingData = false;
        private RosMessageTypes.BuiltinInterfaces.TimeMsg _pendingTime;

        // Define the native data arrays.
        private NativeArray<float> _noises;
        private NativeArray<RaycastCommand> _raycastCommands;
        private NativeArray<RaycastHit> _raycastHits;
        private NativeArray<PointXYZI_Raw> _outputPoints;
        private NativeArray<Unity.Mathematics.float3> _localDirections;
        
        private int _indexOffset = 0;
        private Random _random;
        private PointFieldMsg[] _cachedFields;

        protected override void PreInitialize()
        {
            if (_scanPattern == null)
            {
                Debug.LogError("[RaycastLidarSensor] ScanPattern is null! Disabling sensor.");
                _enabled = false;
                return;
            }

            _scanPattern.GeneratePattern();
            
            // Allocate the native arrays.
            _noises = new NativeArray<float>(_pointsPerFrame, Allocator.Persistent);
            _raycastCommands = new NativeArray<RaycastCommand>(_pointsPerFrame, Allocator.Persistent);
            _raycastHits = new NativeArray<RaycastHit>(_pointsPerFrame, Allocator.Persistent);
            _outputPoints = new NativeArray<PointXYZI_Raw>(_pointsPerFrame, Allocator.Persistent);
            
            // Copy the scan pattern to the native array.
            _localDirections = new NativeArray<Unity.Mathematics.float3>(_scanPattern.TotalPoints, Allocator.Persistent);
            for (int i = 0; i < _scanPattern.TotalPoints; i++)
            {
                _localDirections[i] = _scanPattern.localDirections[i];
            }

            _random = new Random(Rng.NextUInt() | 1u);
            _compacted = new NativeArray<PointXYZI_Raw>(_pointsPerFrame, Allocator.Persistent);
            _compactCount = new NativeArray<int>(1, Allocator.Persistent);
            _pendingTime = new RosMessageTypes.BuiltinInterfaces.TimeMsg();
        }

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void SampleAndPublish()
        {
            if (_scanPattern == null) return;

            if (_hasPendingData)
            {
                // Wait for the job to complete. This blocks the main thread.
                _pendingJobHandle.Complete();

                // Drop invalid returns, or keep them as NaN (organised by beam index).
                NativeArray<PointXYZI_Raw> points = _outputPoints;
                int count = _pointsPerFrame;
                if (_invalidPointMode == LidarInvalidPointMode.Drop)
                {
                    new CompactPointsJob { input = _outputPoints, output = _compacted, count = _compactCount }.Run();
                    count = _compactCount[0];
                    points = _compacted;
                }

                if (SensorRuntime.CanPublish)
                {
                    var msg = _messagePool.GetOrCreateMessage();
                    if (msg.header == null) msg.header = new HeaderMsg();
                    if (msg.header.stamp == null) msg.header.stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg();
                    msg.header.frame_id = _frameId;
                    msg.header.stamp.sec = _pendingTime.sec;
                    msg.header.stamp.nanosec = _pendingTime.nanosec;
                    msg.height = 1;
                    msg.width = (uint)count;
                    if (_cachedFields == null) _cachedFields = PointCloud2Builder.CreateXYZIFields();
                    msg.fields = _cachedFields;
                    msg.is_bigendian = false;
                    msg.point_step = 16;
                    msg.row_step = (uint)(count * 16);
                    msg.is_dense = _invalidPointMode == LidarInvalidPointMode.Drop;
                    // PointCloud2 has no length field, so the array must match exactly (reallocated when the count changes).
                    if (msg.data == null || msg.data.Length != count * 16) msg.data = new byte[count * 16];
                    if (count > 0) points.GetSubArray(0, count).Reinterpret<byte>(16).CopyTo(msg.data);
                    Publish(msg);
                }
                
                // Notify visualizers
                OnDataReady?.Invoke(_outputPoints);
                _hasPendingData = false;
            }

            // Nothing needs the next scan: skip the raycasts.
            if (!SensorRuntime.CanPublish && OnDataReady == null) return;

            // Update the pending time.
            RosTimeHelper.UpdateStamp(_pendingTime);

            // Set up the Burst jobs.
            var updateCmdJob = new UpdateRaycastCommandsJob
            {
                origin = transform.position,
                rotation = transform.rotation,
                maxRange = _maxRange,
                queryParameters = new QueryParameters { layerMask = _layerMask },
                localDirections = _localDirections,
                indexOffset = _indexOffset,
                commands = _raycastCommands
            };

            var noiseJob = new GaussianNoiseJob
            {
                sigma = _noiseStdDev,
                random = _random,
                noises = _noises
            };

            // Generate the next random state.
            _random.NextUInt();

            // Schedule the parallel jobs.
            JobHandle cmdHandle = updateCmdJob.Schedule(_pointsPerFrame, 64);
            JobHandle noiseHandle = noiseJob.Schedule(_pointsPerFrame, 64);
            
            JobHandle setupDependencies = JobHandle.CombineDependencies(cmdHandle, noiseHandle);

            // Schedule the physics RaycastBatch.
            JobHandle raycastHandle = RaycastCommand.ScheduleBatch(_raycastCommands, _raycastHits, 64, setupDependencies);

            // Schedule the output conversion job.
            var hitsToBytesJob = new RaycastHitsToPointCloud2Job
            {
                minRange = _minRange,
                sqrMinRange = _minRange * _minRange,
                maxRange = _maxRange,
                maxIntensity = _maxIntensity,
                localDirections = _localDirections,
                indexOffset = _indexOffset,
                raycastHits = _raycastHits,
                noises = _noises,
                outputPoints = _outputPoints
            };

            _pendingJobHandle = hitsToBytesJob.Schedule(_pointsPerFrame, 64, raycastHandle);
            _hasPendingData = true;

            // Increment the rotation offset.
            _indexOffset = (_indexOffset + _pointsPerFrame) % _scanPattern.TotalPoints;
        }

        protected override void OnSensorDestroy()
        {
            _pendingJobHandle.Complete();
            base.OnSensorDestroy();
            
            if (_noises.IsCreated) _noises.Dispose();
            if (_raycastCommands.IsCreated) _raycastCommands.Dispose();
            if (_raycastHits.IsCreated) _raycastHits.Dispose();
            if (_outputPoints.IsCreated) _outputPoints.Dispose();
            if (_localDirections.IsCreated) _localDirections.Dispose();
            if (_compacted.IsCreated) _compacted.Dispose();
            if (_compactCount.IsCreated) _compactCount.Dispose();
        }
    }
}
