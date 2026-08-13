using UnityEngine;
using Unity.Collections;
using Unity.Jobs;
using sensor_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Lidar.Jobs;
using Ros2UnitySensors.Utils;
using Random = Unity.Mathematics.Random;

namespace Ros2UnitySensors.Sensors.Lidar
{
    /// <summary>
    /// Raycast-based LiDAR sensor.
    /// Uses Burst and Unity Job System to perform batched physics raycasts and construct
    /// a sensor_msgs/PointCloud2 directly in native memory, achieving near-zero GC allocations.
    /// </summary>
    public class RaycastLidarSensor : Ros2SensorBase<PointCloud2>
    {
        [Header("LiDAR Configuration")]
        [SerializeField] private ScanPattern _scanPattern;
        
        [SerializeField, Tooltip("Points published per frame (e.g. 18000 for 10Hz VLP-16)")]
        private int _pointsPerFrame = 18000;

        [Header("Physical Settings")]
        [SerializeField] private float _minRange = 0.5f;
        [SerializeField] private float _maxRange = 100f;
        [SerializeField] private LayerMask _layerMask = UnityEngine.Physics.DefaultRaycastLayers;
        
        [Header("Noise & Intensity")]
        [SerializeField] private float _noiseStdDev = 0.01f;
        [SerializeField] private float _maxIntensity = 255f;

        // Native Data
        private NativeArray<float> _noises;
        private NativeArray<RaycastCommand> _raycastCommands;
        private NativeArray<RaycastHit> _raycastHits;
        private NativeArray<byte> _outputBytes;
        private NativeArray<Unity.Mathematics.float3> _localDirections;
        
        private byte[] _managedBytesBuffer;

        private int _indexOffset = 0;
        private Random _random;

        protected override void PreInitialize()
        {
            if (_scanPattern == null)
            {
                Debug.LogError("[RaycastLidarSensor] ScanPattern is null! Disabling sensor.");
                _enabled = false;
                return;
            }

            _scanPattern.GeneratePattern();
            
            // Allocate native arrays
            _noises = new NativeArray<float>(_pointsPerFrame, Allocator.Persistent);
            _raycastCommands = new NativeArray<RaycastCommand>(_pointsPerFrame, Allocator.Persistent);
            _raycastHits = new NativeArray<RaycastHit>(_pointsPerFrame, Allocator.Persistent);
            _outputBytes = new NativeArray<byte>(_pointsPerFrame * 16, Allocator.Persistent);
            
            // Copy scan pattern to native array for Burst jobs
            _localDirections = new NativeArray<Unity.Mathematics.float3>(_scanPattern.TotalPoints, Allocator.Persistent);
            for (int i = 0; i < _scanPattern.TotalPoints; i++)
            {
                _localDirections[i] = _scanPattern.localDirections[i];
            }

            _managedBytesBuffer = new byte[_pointsPerFrame * 16];
            _random = new Random((uint)System.DateTime.Now.Ticks);
        }

        protected override void InitSensor()
        {
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _msg.Height = 1;
            _msg.Width = (uint)_pointsPerFrame;
            _msg.Fields = PointCloud2Builder.CreateXYZIFields();
            _msg.Is_bigendian = false;
            _msg.Point_step = 16;
            _msg.Row_step = (uint)(_pointsPerFrame * 16);
            _msg.Is_dense = false;
        }

        protected override void SampleAndPublish()
        {
            if (_scanPattern == null) return;

            // 1. Setup Jobs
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

            // Evolve random state
            _random.NextUInt();

            // 2. Schedule Jobs (Parallel)
            JobHandle cmdHandle = updateCmdJob.Schedule(_pointsPerFrame, 64);
            JobHandle noiseHandle = noiseJob.Schedule(_pointsPerFrame, 64);
            
            JobHandle setupDependencies = JobHandle.CombineDependencies(cmdHandle, noiseHandle);

            // 3. Schedule Unity Physics RaycastBatch
            JobHandle raycastHandle = RaycastCommand.ScheduleBatch(_raycastCommands, _raycastHits, 64, setupDependencies);

            // 4. Schedule Output Conversion Job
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
                outputBytes = _outputBytes
            };

            JobHandle conversionHandle = hitsToBytesJob.Schedule(_pointsPerFrame, 64, raycastHandle);

            // Wait for completion (must block to publish this frame)
            conversionHandle.Complete();

            // Increment rotation offset for next frame (spinning effect)
            _indexOffset = (_indexOffset + _pointsPerFrame) % _scanPattern.TotalPoints;

            // 5. Copy to managed byte array and publish
            _outputBytes.CopyTo(_managedBytesBuffer);
            _msg.Data = _managedBytesBuffer;

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp);
            _publisher.Publish(_msg);
        }

        protected override void OnSensorDestroy()
        {
            base.OnSensorDestroy();
            
            if (_noises.IsCreated) _noises.Dispose();
            if (_raycastCommands.IsCreated) _raycastCommands.Dispose();
            if (_raycastHits.IsCreated) _raycastHits.Dispose();
            if (_outputBytes.IsCreated) _outputBytes.Dispose();
            if (_localDirections.IsCreated) _localDirections.Dispose();
        }
    }
}
