using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    public enum RangeDirection
    {
        Downward,
        Forward,
        Upward
    }

    public enum RadiationType
    {
        Ultrasound = 0,
        Infrared = 1
    }

    /// <summary>
    /// Simulate a physical rangefinder sensor.
    /// Emits a raycast to measure distance to obstacles or terrain.
    /// Publish the sensor_msgs/Range message.
    /// </summary>
    public class RangefinderSensor : Ros2SensorBase<RangeMsg>
    {
        [Header("Rangefinder Settings")]
        [SerializeField, Tooltip("Set the direction of the acoustic or optical beam.")]
        private RangeDirection _direction = RangeDirection.Downward;
        
        [SerializeField, Tooltip("Set the radiation type. Use Ultrasound for Sonar, Infrared for ToF/LiDAR.")]
        private RadiationType _radiationType = RadiationType.Ultrasound;
        
        [SerializeField, Tooltip("Set the minimum detectable range in meters.")]
        private float _minRange = 0.1f;
        
        [SerializeField, Tooltip("Set the maximum detectable range in meters.")]
        private float _maxRange = 100f;

        public float LastMeasuredRange { get; private set; }
        
        [SerializeField, Tooltip("Set the angular beam width in degrees.")]
        private float _fieldOfView = 10f;

        [SerializeField, Tooltip("Set the layers that the beam can hit.")]
        private LayerMask _layerMask = UnityEngine.Physics.DefaultRaycastLayers;

        public RangeDirection Direction => _direction;
        public float FieldOfView => _fieldOfView;
        public float MinRange => _minRange;
        public float MaxRange => _maxRange;

        [Header("Noise")]
        [SerializeField, Range(0f, 1f), Tooltip("Set the measurement noise standard deviation in meters.")]
        private float _noiseStdDev = 0.05f;

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void SampleAndPublish()
        {
            float measuredDistance;

            Vector3 castDirection;
            switch (_direction)
            {
                case RangeDirection.Forward: castDirection = Vector3.forward; break;
                case RangeDirection.Upward: castDirection = Vector3.up; break;
                case RangeDirection.Downward: default: castDirection = Vector3.down; break;
            }
            
            // Apply the sensor rotation.
            castDirection = transform.rotation * castDirection;

            // Emits the raycast to measure distance to obstacles.
            if (UnityEngine.Physics.Raycast(transform.position, castDirection, out RaycastHit hit, _maxRange, _layerMask))
            {
                measuredDistance = hit.distance;
            }
            else
            {
                // Set to the maximum range.
                measuredDistance = _maxRange;
            }

            // Add the Gaussian noise.
            if (measuredDistance > 0 && measuredDistance < _maxRange)
            {
                measuredDistance += Stochastic.GenerateGaussian() * _noiseStdDev;
            }

            // Clamp the measurement.
            LastMeasuredRange = Mathf.Clamp(measuredDistance, _minRange, _maxRange);

            // Create the message.
            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            msg.radiation_type = (byte)_radiationType;
            msg.field_of_view = _fieldOfView * Mathf.Deg2Rad;
            msg.min_range = _minRange;
            msg.max_range = _maxRange;
            
            // Clamp the measurement.
            msg.range = Mathf.Clamp(measuredDistance, _minRange, _maxRange);

            _rosTopic.Publish(msg);
        }
    }
}
