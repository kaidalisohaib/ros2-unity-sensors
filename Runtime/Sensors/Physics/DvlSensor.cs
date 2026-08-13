using UnityEngine;
using geometry_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Doppler Velocity Log (DVL) Sensor.
    /// Simulates acoustic bottom/water track velocity measurements.
    /// Features Zero-Order Hold (ZOH) throttling to simulate acoustic ping rates,
    /// publishing geometry_msgs/TwistWithCovarianceStamped.
    /// </summary>
    public class DvlSensor : Ros2SensorBase<TwistWithCovarianceStamped>
    {
        [Header("DVL Configuration")]
        [SerializeField, Tooltip("The Rigidbody to measure.")]
        private Rigidbody _targetRigidbody;

        [Header("Noise Settings")]
        [SerializeField] private bool _enableNoise = true;
        [SerializeField, Tooltip("Velocity noise std dev (m/s)")]
        [Range(0f, 0.2f)] private float _velocityNoise = 0.02f;

        private SensorDelayBuffer _delayBuffer;
        private UnityEngine.Vector3 _localSensorOffset;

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
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _msg.Twist = new TwistWithCovariance();
            
            // Set covariance matrix (36 elements)
            double var = Mathf.Pow(_velocityNoise, 2);
            _msg.Twist.Covariance[0] = var;  // xx
            _msg.Twist.Covariance[7] = var;  // yy
            _msg.Twist.Covariance[14] = var; // zz
        }

        protected override void SampleAndPublish()
        {
            if (_targetRigidbody == null || _delayBuffer == null) return;

            // Get velocity with natural throttling handled by the sensor publish rate
            UnityEngine.Vector3 worldVelocity = _delayBuffer.GetDelayedVelocityAtLocalOffset(_localSensorOffset, -1f);
            
            // Convert to sensor local frame
            UnityEngine.Vector3 localVelocity = transform.InverseTransformDirection(worldVelocity);

            if (_enableNoise)
            {
                localVelocity += Stochastic.GenerateWhiteNoiseVector(_velocityNoise);
            }

            _msg.Twist.Twist = new Twist
            {
                Linear = localVelocity.ToFluPosition(), // (X=Fwd, Y=Left, Z=Up)
                Angular = new geometry_msgs.msg.Vector3() // DVL only measures linear translation
            };

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp);
            _publisher.Publish(_msg);
        }
    }
}
