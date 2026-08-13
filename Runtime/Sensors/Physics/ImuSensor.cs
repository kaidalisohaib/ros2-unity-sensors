using UnityEngine;
using sensor_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Inertial Measurement Unit (IMU) publisher.
    /// Publishes sensor_msgs/Imu containing acceleration, angular velocity, and orientation.
    /// Incorporates Gauss-Markov bias models for realistic drift.
    /// </summary>
    public class ImuSensor : Ros2SensorBase<Imu>
    {
        [Header("Physical Setup")]
        [SerializeField, Tooltip("The Rigidbody to measure. If null, looks for Rigidbody on this object or parents.")]
        private Rigidbody _targetRigidbody;

        [Header("Noise Settings")]
        [SerializeField] private bool _enableNoise = true;

        [Header("Accelerometer Noise")]
        [SerializeField, Range(0.0f, 1.0f)] private float _accelNoise = 0.05f;
        [SerializeField, Range(10f, 1000f)] private float _accelBiasCorrelationTime = 300f;
        [SerializeField, Range(0.0f, 0.1f)] private float _accelBiasSigma = 0.02f;

        [Header("Gyroscope Noise")]
        [SerializeField, Range(0.0f, 1.0f)] private float _gyroNoise = 0.01f;
        [SerializeField, Range(10f, 500f)] private float _gyroBiasCorrelationTime = 100f;
        [SerializeField, Range(0.0f, 0.05f)] private float _gyroBiasSigma = 0.005f;

        [Header("Orientation Settings")]
        [SerializeField] private bool _publishOrientation = true;
        [SerializeField] private bool _simulateAhrsNoise = true;
        [SerializeField, Range(0.0f, 2f)] private float _orientNoiseRoll = 0.1f;
        [SerializeField, Range(0.0f, 2f)] private float _orientNoisePitch = 0.1f;
        [SerializeField, Range(0.0f, 10f)] private float _orientNoiseYaw = 1.0f;

        // Internal State
        private GaussMarkovVector _gyroBias;
        private GaussMarkovVector _accelBias;
        private Vector3 _lastPointVelocity;
        private Quaternion _initialRotationInverse;
        
        // Sensor delay support
        private SensorDelayBuffer _delayBuffer;
        private Vector3 _localSensorOffset;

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
                _lastPointVelocity = _targetRigidbody.GetPointVelocity(transform.position);
            }
            
            _initialRotationInverse = UnityEngine.Quaternion.Inverse(transform.rotation);
            
            float dt = Time.fixedDeltaTime;
            _gyroBias = new GaussMarkovVector(_gyroBiasCorrelationTime, _gyroBiasSigma, dt);
            _accelBias = new GaussMarkovVector(_accelBiasCorrelationTime, _accelBiasSigma, dt);
        }

        protected override void InitSensor()
        {
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            // Covariance matrices are pre-allocated by ros2cs constructor

            SetCovarianceMatrices();
        }

        private UnityEngine.Vector3 _currentWorldAccel;

        protected override void FixedUpdate()
        {
            if (_targetRigidbody != null)
            {
                float dt = UnityEngine.Time.fixedDeltaTime;
                UnityEngine.Vector3 currentPointVelocity = _delayBuffer != null 
                    ? _delayBuffer.GetDelayedVelocityAtLocalOffset(_localSensorOffset, -1f) 
                    : _targetRigidbody.GetPointVelocity(transform.position);

                _currentWorldAccel = (currentPointVelocity - _lastPointVelocity) / dt;
                _lastPointVelocity = currentPointVelocity;
            }

            // Bias models must evolve every physics tick, even if not publishing this frame
            if (_enableNoise)
            {
                _gyroBias.Step();
                _accelBias.Step();
            }

            base.FixedUpdate();
        }

        protected override void SampleAndPublish()
        {
            if (_targetRigidbody == null) return;
            
            float dt = Time.fixedDeltaTime;

            // 1. Get state
            RigidbodyStateSample state = _delayBuffer != null 
                ? _delayBuffer.GetDelayedState(-1f) 
                : new RigidbodyStateSample 
                {
                    position = _targetRigidbody.position,
                    rotation = _targetRigidbody.rotation,
                    linearVelocity = _targetRigidbody.linearVelocity,
                    angularVelocity = _targetRigidbody.angularVelocity,
                    linearAcceleration = _currentWorldAccel
                };

            // 2. Angular Velocity
            Vector3 sensorAngularVel = transform.InverseTransformDirection(state.angularVelocity);
            if (_enableNoise)
            {
                sensorAngularVel += Stochastic.GenerateWhiteNoiseVector(_gyroNoise);
                sensorAngularVel += _gyroBias.CurrentBias;
            }

            // 3. Linear Acceleration
            // Note: RigidbodyStateSample.linearAcceleration already correctly computes the derivative 
            // of the unthrottled velocity against Time.fixedDeltaTime internally.
            
            // Proper acceleration includes subtracting gravity
            Vector3 properAccelWorld = state.linearAcceleration - UnityEngine.Physics.gravity;
            
            // Add centrifugal acceleration due to sensor offset from CoM
            if (_localSensorOffset.sqrMagnitude > 0.0001f)
            {
                Vector3 angularVel = state.angularVelocity;
                Vector3 angularAccel = Vector3.zero; // Assuming rigid body rotation is mostly constant per frame for simplicity
                
                // a_tangential = angularAccel x r
                // a_centripetal = angularVel x (angularVel x r)
                Vector3 r = state.rotation * _localSensorOffset;
                Vector3 centripetal = Vector3.Cross(angularVel, Vector3.Cross(angularVel, r));
                properAccelWorld += centripetal;
            }

            Vector3 sensorAccel = transform.InverseTransformDirection(properAccelWorld);

            if (_enableNoise)
            {
                sensorAccel += Stochastic.GenerateWhiteNoiseVector(_accelNoise);
                sensorAccel += _accelBias.CurrentBias;
            }

            // 4. Orientation
            if (_publishOrientation)
            {
                Quaternion trueOrientation = state.rotation;
                
                if (_simulateAhrsNoise && _enableNoise)
                {
                    float noiseRoll = Stochastic.GenerateGaussian() * _orientNoiseRoll;
                    float noisePitch = Stochastic.GenerateGaussian() * _orientNoisePitch;
                    float noiseYaw = Stochastic.GenerateGaussian() * _orientNoiseYaw;
                    
                    Quaternion noiseRotation = Quaternion.Euler(noisePitch, noiseYaw, noiseRoll);
                    trueOrientation *= noiseRotation;
                }
                
                // Convert to relative rotation based on start orientation (odom frame)
                Quaternion relativeOrientation = _initialRotationInverse * trueOrientation;
                _msg.Orientation = relativeOrientation.ToFluRotation();
            }
            else
            {
                _msg.Orientation = new geometry_msgs.msg.Quaternion { X = 0, Y = 0, Z = 0, W = 1 };
            }

            // 5. Populate and Publish
            _msg.Angular_velocity = sensorAngularVel.ToFluAngularVelocity();
            _msg.Linear_acceleration = sensorAccel.ToFluPosition(); // Linear is the same transform as position

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp, state.timestamp);
            _publisher.Publish(_msg);
        }

        private void SetCovarianceMatrices()
        {
            if (_publishOrientation)
            {
                double rVar = Mathf.Pow(_orientNoiseRoll * Mathf.Deg2Rad, 2);
                double pVar = Mathf.Pow(_orientNoisePitch * Mathf.Deg2Rad, 2);
                double yVar = Mathf.Pow(_orientNoiseYaw * Mathf.Deg2Rad, 2);
                
                _msg.Orientation_covariance[0] = rVar;
                _msg.Orientation_covariance[4] = pVar;
                _msg.Orientation_covariance[8] = yVar;
            }
            else
            {
                _msg.Orientation_covariance[0] = -1.0;
            }

            double gyroVar = _gyroNoise * _gyroNoise;
            double accelVar = _accelNoise * _accelNoise;
            
            for (int i = 0; i < 9; i++)
            {
                if (i % 4 == 0)
                {
                    _msg.Angular_velocity_covariance[i] = gyroVar;
                    _msg.Linear_acceleration_covariance[i] = accelVar;
                }
            }
        }
    }
}
