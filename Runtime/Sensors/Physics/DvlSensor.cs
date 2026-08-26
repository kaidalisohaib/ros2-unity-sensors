using UnityEngine;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Simulate a Doppler Velocity Log (DVL) sensor.
    /// Read acoustic bottom track velocity measurements.
    /// Use Zero-Order Hold (ZOH) throttling for acoustic ping rates.
    /// Publish the geometry_msgs/TwistWithCovarianceStamped message.
    /// </summary>
    public class DvlSensor : Ros2SensorBase<TwistWithCovarianceStampedMsg>
    {
        [Header("DVL Configuration")]
        [SerializeField, Tooltip("Set the Rigidbody.")]
        private Rigidbody _targetRigidbody;

        [Header("Noise Settings")]
        [SerializeField] private bool _enableNoise = true;
        [SerializeField, Tooltip("Set the velocity noise standard deviation in meters per second.")]
        [Range(0f, 0.2f)] private float _velocityNoise = 0.02f;

        [Header("Delay Settings")]
        [SerializeField, Tooltip("Set the simulated delay in seconds. Use -1 to inherit from the SensorDelayBuffer.")]
        private float _simulatedDelay = -1f;

        private SensorDelayBuffer _delayBuffer;
        private UnityEngine.Vector3 _localSensorOffset;

        public UnityEngine.Vector3 LastMeasuredVelocity { get; private set; }

        protected override void PreInitialize()
        {
            if (_targetRigidbody == null)
            {
                _targetRigidbody = GetComponentInParent<Rigidbody>();
            }

            if (_targetRigidbody != null)
            {
                _delayBuffer = SensorDelayBuffer.GetOrCreate(_targetRigidbody);
                UnityEngine.Vector3 worldOffset = transform.position - _targetRigidbody.worldCenterOfMass;
                _localSensorOffset = UnityEngine.Quaternion.Inverse(_targetRigidbody.rotation) * worldOffset;
            }
        }

        protected override void InitSensor()
        {
            // Do not initialize array lengths here. 
            // The message pool initializes them based on the ROS message definition.
        }

        protected override void FixedUpdate()
        {
            if (_targetRigidbody != null && _targetRigidbody.IsSleeping())
            {
                _targetRigidbody.WakeUp();
            }
            base.FixedUpdate();
        }

        protected override void SampleAndPublish()
        {
            if (_targetRigidbody == null || _delayBuffer == null) return;

            // Read the throttled velocity from the delay buffer.
            UnityEngine.Vector3 worldVelocity = _delayBuffer.GetDelayedVelocityAtLocalOffset(_localSensorOffset, _simulatedDelay);
            
            // Convert the velocity to the sensor local frame.
            UnityEngine.Vector3 localVelocity = transform.InverseTransformDirection(worldVelocity);

            if (_enableNoise)
            {
                localVelocity += Stochastic.GenerateWhiteNoiseVector(_velocityNoise);
            }

            LastMeasuredVelocity = localVelocity;

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            if (msg.twist == null) msg.twist = new TwistWithCovarianceMsg();
            if (msg.twist.twist == null) msg.twist.twist = new TwistMsg();
            
            if (msg.twist.covariance == null || msg.twist.covariance.Length != 36) 
            {
                msg.twist.covariance = new double[36];
            }

            // Set the covariance matrix.
            double var = Mathf.Pow(_velocityNoise, 2);
            msg.twist.covariance[0] = var;  // xx
            msg.twist.covariance[7] = var;  // yy
            msg.twist.covariance[14] = var; // zz

            if (msg.twist.twist.linear == null) msg.twist.twist.linear = new Vector3Msg();
            localVelocity.ToFluPosition(msg.twist.twist.linear); // Convert to the ROS frame.
            
            if (msg.twist.twist.angular == null) msg.twist.twist.angular = new Vector3Msg();
            msg.twist.twist.angular.x = 0;
            msg.twist.twist.angular.y = 0;
            msg.twist.twist.angular.z = 0; // Set angular velocity to zero. The DVL only measures linear translation.

            _rosTopic.Publish(msg);
        }
    }
}
