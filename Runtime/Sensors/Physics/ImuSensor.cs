using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Simulate a 6-DOF Inertial Measurement Unit (IMU).
    /// Read angular velocity and linear acceleration from the Rigidbody.
    /// Publish the sensor_msgs/Imu message.
    /// Apply Gauss-Markov bias models.
    /// </summary>
    public class ImuSensor : Ros2SensorBase<ImuMsg>
    {
        [Header("Physical Setup")]
        [SerializeField, Tooltip("Set the Rigidbody. The script looks on this object or parents if null.")]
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

        [Header("Delay Settings")]
        [SerializeField, Tooltip("Set the simulated delay in seconds. Use -1 to inherit from the SensorDelayBuffer.")]
        private float _simulatedDelay = -1f;

        // Define internal state variables.
        private GaussMarkovVector _gyroBias;
        private GaussMarkovVector _accelBias;
        private Vector3 _lastPointVelocity;
        private Vector3 _lastAngularVelocity;
        private Quaternion _initialRotationInverse;

        public Vector3 LastLinearAcceleration { get; private set; }
        public Vector3 LastAngularVelocity { get; private set; }
        
        // Define sensor delay variables.
        private SensorDelayBuffer _delayBuffer;
        private Vector3 _localSensorOffset;
        private UnityEngine.Vector3 _currentWorldAccel;
        private UnityEngine.Vector3 _currentAngularAccel;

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
                _lastAngularVelocity = _targetRigidbody.angularVelocity;
            }
            
            _initialRotationInverse = UnityEngine.Quaternion.Inverse(transform.rotation);
            
            float dt = Time.fixedDeltaTime;
            _gyroBias = new GaussMarkovVector(_gyroBiasCorrelationTime, _gyroBiasSigma, dt);
            _accelBias = new GaussMarkovVector(_accelBiasCorrelationTime, _accelBiasSigma, dt);
        }

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void FixedUpdate()
        {
            if (_targetRigidbody != null)
            {
                if (_targetRigidbody.IsSleeping())
                {
                    _targetRigidbody.WakeUp();
                }

                float dt = UnityEngine.Time.fixedDeltaTime;
                UnityEngine.Vector3 currentPointVelocity = _delayBuffer != null 
                    ? _delayBuffer.GetDelayedVelocityAtLocalOffset(_localSensorOffset, _simulatedDelay) 
                    : _targetRigidbody.GetPointVelocity(transform.position);

                _currentWorldAccel = (currentPointVelocity - _lastPointVelocity) / dt;
                _lastPointVelocity = currentPointVelocity;

                UnityEngine.Vector3 currentAngularVel = _delayBuffer != null
                    ? _delayBuffer.GetDelayedState(_simulatedDelay).angularVelocity
                    : _targetRigidbody.angularVelocity;
                
                _currentAngularAccel = (currentAngularVel - _lastAngularVelocity) / dt;
                _lastAngularVelocity = currentAngularVel;
            }

            // Update the bias models.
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

            // Read the state.
            RigidbodyStateSample state = _delayBuffer != null 
                ? _delayBuffer.GetDelayedState(_simulatedDelay) 
                : new RigidbodyStateSample 
                {
                    position = _targetRigidbody.position,
                    rotation = _targetRigidbody.rotation,
                    linearVelocity = _targetRigidbody.linearVelocity,
                    angularVelocity = _targetRigidbody.angularVelocity,
                    linearAcceleration = _currentWorldAccel
                };

            // Read the angular velocity.
            Vector3 sensorAngularVel = transform.InverseTransformDirection(state.angularVelocity);
            if (_enableNoise)
            {
                sensorAngularVel += Stochastic.GenerateWhiteNoiseVector(_gyroNoise);
                sensorAngularVel += _gyroBias.CurrentBias;
            }

            // Read the linear acceleration.
            Vector3 properAccelWorld = state.linearAcceleration - UnityEngine.Physics.gravity;
            
            if (_localSensorOffset.sqrMagnitude > 0.0001f)
            {
                Vector3 angularVel = state.angularVelocity;
                Vector3 angularAccel = _currentAngularAccel;
                Vector3 centripetal = Vector3.Cross(angularVel, Vector3.Cross(angularVel, _targetRigidbody.rotation * _localSensorOffset));
                Vector3 tangential = Vector3.Cross(angularAccel, _targetRigidbody.rotation * _localSensorOffset);
                properAccelWorld += centripetal + tangential;
            }
            
            Vector3 sensorLinearAccel = transform.InverseTransformDirection(properAccelWorld);
            
            if (_enableNoise)
            {
                sensorLinearAccel += Stochastic.GenerateWhiteNoiseVector(_accelNoise);
                sensorLinearAccel += _accelBias.CurrentBias;
            }

            LastLinearAcceleration = sensorLinearAccel;
            LastAngularVelocity = sensorAngularVel;

            // Create the message.
            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            if (msg.orientation_covariance == null || msg.orientation_covariance.Length != 9) msg.orientation_covariance = new double[9];
            if (msg.angular_velocity_covariance == null || msg.angular_velocity_covariance.Length != 9) msg.angular_velocity_covariance = new double[9];
            if (msg.linear_acceleration_covariance == null || msg.linear_acceleration_covariance.Length != 9) msg.linear_acceleration_covariance = new double[9];

            if (msg.angular_velocity == null) msg.angular_velocity = new RosMessageTypes.Geometry.Vector3Msg();
            sensorAngularVel.ToFluAngularVelocity(msg.angular_velocity);
            
            if (msg.linear_acceleration == null) msg.linear_acceleration = new RosMessageTypes.Geometry.Vector3Msg();
            sensorLinearAccel.ToFluPosition(msg.linear_acceleration);

            if (msg.orientation == null) msg.orientation = new RosMessageTypes.Geometry.QuaternionMsg();

            if (_publishOrientation)
            {
                Quaternion q = _initialRotationInverse * state.rotation;
                
                if (_simulateAhrsNoise && _enableNoise)
                {
                    Quaternion noiseDelta = Quaternion.Euler(
                        Stochastic.GenerateGaussian() * _orientNoisePitch,
                        Stochastic.GenerateGaussian() * _orientNoiseYaw,
                        Stochastic.GenerateGaussian() * _orientNoiseRoll
                    );
                    q = q * noiseDelta;
                }
                
                q.ToFluRotation(msg.orientation);

                double orientVar = _simulateAhrsNoise ? (_orientNoisePitch * _orientNoisePitch) * Mathf.Deg2Rad * Mathf.Deg2Rad : 0.001;
                for(int i=0; i<9; i++) msg.orientation_covariance[i] = (i%4==0)?orientVar:0;
            }
            else
            {
                msg.orientation.x = 0;
                msg.orientation.y = 0;
                msg.orientation.z = 0;
                msg.orientation.w = 0;
                msg.orientation_covariance[0] = -1.0;
            }

            double gyroVar = _enableNoise ? _gyroNoise * _gyroNoise : 0.001;
            double accelVar = _enableNoise ? _accelNoise * _accelNoise : 0.001;
            
            for(int i=0; i<9; i++)
            {
                if(i%4==0)
                {
                    msg.angular_velocity_covariance[i] = gyroVar;
                    msg.linear_acceleration_covariance[i] = accelVar;
                }
                else
                {
                    msg.angular_velocity_covariance[i] = 0;
                    msg.linear_acceleration_covariance[i] = 0;
                }
            }

            _rosTopic.Publish(msg);
        }
    }
}
