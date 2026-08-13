using UnityEngine;
using sensor_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    public enum ElevationDirection
    {
        Downward, // Altitude (e.g. Altimeter)
        Upward    // Depth (e.g. Underwater pressure sensor)
    }

    public enum ElevationMeasurementType
    {
        AbsolutePlane, // Uses Y position difference from a reference plane (e.g. sea level)
        Raycast        // Physically raycasts against colliders (e.g. acoustic altimeter)
    }

    /// <summary>
    /// Elevation Sensor.
    /// Can act as an Altimeter (downward raycast/plane diff) or a Depth Sensor (upward plane diff).
    /// Publishes sensor_msgs/Range.
    /// </summary>
    public class ElevationSensor : Ros2SensorBase<Range>
    {
        [Header("Elevation Settings")]
        [SerializeField] private ElevationDirection _direction = ElevationDirection.Downward;
        [SerializeField] private ElevationMeasurementType _measurementType = ElevationMeasurementType.AbsolutePlane;
        
        [Header("Absolute Plane Settings")]
        [SerializeField, Tooltip("Y-level of the reference plane (e.g. 0 for sea level)")]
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
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            
            _msg.Radiation_type = Range.ULTRASOUND; // Common for DVL altimeters or depth sensors
            _msg.Field_of_view = _fieldOfView * Mathf.Deg2Rad;
            _msg.Min_range = _minRange;
            _msg.Max_range = _maxRange;
        }

        protected override void SampleAndPublish()
        {
            float measuredDistance = 0f;

            if (_measurementType == ElevationMeasurementType.AbsolutePlane)
            {
                if (_direction == ElevationDirection.Downward)
                {
                    // Altitude = sensor Y - reference Y
                    measuredDistance = transform.position.y - _referenceY;
                }
                else
                {
                    // Depth = reference Y - sensor Y
                    measuredDistance = _referenceY - transform.position.y;
                }
                
                // Clamp based on physical impossibility
                if (measuredDistance < 0) measuredDistance = 0;
            }
            else // Raycast
            {
                Vector3 castDirection = _direction == ElevationDirection.Downward ? Vector3.down : Vector3.up;
                castDirection = transform.rotation * castDirection; // apply sensor rotation

                if (UnityEngine.Physics.Raycast(transform.position, castDirection, out RaycastHit hit, _maxRange, _layerMask))
                {
                    measuredDistance = hit.distance;
                }
                else
                {
                    measuredDistance = _maxRange; // Out of range
                }
            }

            // Apply noise
            if (measuredDistance > 0 && measuredDistance < _maxRange)
            {
                measuredDistance += Stochastic.GenerateGaussian() * _noiseStdDev;
            }

            // Apply min/max limits
            _msg.Range_ = Mathf.Clamp(measuredDistance, _minRange, _maxRange);

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp);
            _publisher.Publish(_msg);
        }
    }
}
