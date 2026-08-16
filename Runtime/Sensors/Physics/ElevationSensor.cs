using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    public enum ElevationDirection
    {
        Downward, // Measure altitude.
        Upward    // Measure depth.
    }

    public enum ElevationMeasurementType
    {
        AbsolutePlane, // Measure the Y position difference from a reference plane.
        Raycast        // Cast a ray against the colliders.
    }

    /// <summary>
    /// Simulate an elevation sensor.
    /// This sensor acts as an altimeter or a depth sensor.
    /// Publish the sensor_msgs/Range message.
    /// </summary>
    public class ElevationSensor : Ros2SensorBase<RangeMsg>
    {
        [Header("Elevation Settings")]
        [SerializeField] private ElevationDirection _direction = ElevationDirection.Downward;
        [SerializeField] private ElevationMeasurementType _measurementType = ElevationMeasurementType.AbsolutePlane;
        
        [Header("Absolute Plane Settings")]
        [SerializeField, Tooltip("Set the Y position of the reference plane.")]
        private float _referenceY = 0f;

        [Header("Raycast Settings")]
        [SerializeField] private float _minRange = 0.1f;
        [SerializeField] private float _maxRange = 100f;
        [SerializeField] private float _fieldOfView = 10f; // degrees
        [SerializeField] private LayerMask _layerMask = UnityEngine.Physics.DefaultRaycastLayers;

        [Header("Noise")]
        [SerializeField, Range(0f, 1f)] private float _noiseStdDev = 0.05f;

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void SampleAndPublish()
        {
            float measuredDistance = 0f;

            if (_measurementType == ElevationMeasurementType.AbsolutePlane)
            {
                if (_direction == ElevationDirection.Downward)
                {
                    // Calculate the altitude. Subtract the reference Y from the sensor Y.
                    measuredDistance = transform.position.y - _referenceY;
                }
                else
                {
                    // Calculate the depth. Subtract the sensor Y from the reference Y.
                    measuredDistance = _referenceY - transform.position.y;
                }
                
                // Clamp the negative distances.
                if (measuredDistance < 0) measuredDistance = 0;
            }
            else // Raycast.
            {
                Vector3 castDirection = _direction == ElevationDirection.Downward ? Vector3.down : Vector3.up;
                castDirection = transform.rotation * castDirection; // Apply the sensor rotation.

                if (UnityEngine.Physics.Raycast(transform.position, castDirection, out RaycastHit hit, _maxRange, _layerMask))
                {
                    measuredDistance = hit.distance;
                }
                else
                {
                    measuredDistance = _maxRange; // Set to the maximum range.
                }
            }

            // Add the Gaussian noise.
            if (measuredDistance > 0 && measuredDistance < _maxRange)
            {
                measuredDistance += Stochastic.GenerateGaussian() * _noiseStdDev;
            }

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            msg.radiation_type = RangeMsg.ULTRASOUND;
            msg.field_of_view = _fieldOfView * Mathf.Deg2Rad;
            msg.min_range = _minRange;
            msg.max_range = _maxRange;
            msg.range = Mathf.Clamp(measuredDistance, _minRange, _maxRange);

            _rosTopic.Publish(msg);
        }
    }
}
