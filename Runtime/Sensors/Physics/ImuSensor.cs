using System;
using UnityEngine;
using RosMessageTypes.Sensor;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>How the IMU orientation is referenced.</summary>
    public enum ImuOrientationMode
    {
        /// <summary>Roll and pitch are gravity-referenced; yaw is 0 at start (gyro-integrating AHRS without a magnetometer).</summary>
        Relative,
        /// <summary>Orientation of imu_link in ENU with true-north heading (AHRS with magnetometer / declination applied).</summary>
        Enu
    }

    /// <summary>
    /// Allan-variance parameters of one IMU triad (datasheet / Kalibr units).
    /// </summary>
    [Serializable]
    public struct ImuNoiseParams
    {
        [Tooltip("White-noise density (gyro: rad/s/sqrt(Hz), accel: m/s^2/sqrt(Hz)). Per-sample sigma = density / sqrt(dt).")]
        public float noiseDensity;
        [Tooltip("Bias random walk (gyro: rad/s^2/sqrt(Hz), accel: m/s^3/sqrt(Hz)).")]
        public float biasRandomWalk;
        [Tooltip("Bias instability, modelled as a Gauss-Markov process with this stationary sigma (gyro: rad/s, accel: m/s^2).")]
        public float biasInstability;
        [Tooltip("Correlation time of the bias-instability Gauss-Markov process (s).")]
        public float biasCorrelationTime;
        [Tooltip("Constant turn-on bias drawn once per run/reseed (sigma, same unit as the measurement).")]
        public float turnOnBiasSigma;

        public ImuNoiseParams(float density, float randomWalk, float instability, float tau, float turnOn)
        {
            noiseDensity = density;
            biasRandomWalk = randomWalk;
            biasInstability = instability;
            biasCorrelationTime = tau;
            turnOnBiasSigma = turnOn;
        }
    }

    /// <summary>
    /// 6-DOF IMU publishing sensor_msgs/Imu in imu_link (REP-103 FLU).
    /// - Specific force includes gravity (a - g) and lever-arm effects (the IMU point's
    ///   velocity is differentiated every physics step).
    /// - Gyro and accel errors from Allan parameters: white noise, bias random walk,
    ///   Gauss-Markov bias instability and a turn-on bias, per axis, seeded.
    /// - Orientation in ENU (true north, using GeoReference meridian convergence) or
    ///   relative yaw, with roll/pitch/yaw noise and a correlated yaw bias. Covariances
    ///   are filled per axis.
    /// Works with a Rigidbody (preferred) or, without one, by differentiating the transform.
    /// Defaults approximate an Xsens MTi-630-class unit.
    /// </summary>
    public class ImuSensor : Ros2SensorBase<ImuMsg>
    {
        [Header("Physical setup")]
        [SerializeField, Tooltip("Rigidbody the IMU is mounted on. Found in parents if empty. Without one the transform is differentiated.")]
        private Rigidbody _targetRigidbody;
        [SerializeField, Tooltip("Measurement latency (s). Needs a Rigidbody; uses its SensorDelayBuffer. 0 = none.")]
        private float _delaySeconds = 0f;
        [SerializeField, Tooltip("Add gravity to the accelerometer output (specific force). Leave on for a real IMU.")]
        private bool _includeGravity = true;

        [Header("Noise")]
        [SerializeField] private bool _enableNoise = true;
        [SerializeField] private ImuNoiseParams _gyro = new ImuNoiseParams(1.2e-4f, 2.0e-5f, 4.0e-5f, 100f, 5.0e-4f);
        [SerializeField] private ImuNoiseParams _accel = new ImuNoiseParams(6.0e-4f, 1.0e-4f, 1.5e-4f, 300f, 0.01f);

        [Header("Orientation")]
        [SerializeField] private bool _publishOrientation = true;
        [SerializeField] private ImuOrientationMode _orientationMode = ImuOrientationMode.Enu;
        [SerializeField, Tooltip("White roll noise, deg (1 sigma).")] private float _rollNoiseDeg = 0.2f;
        [SerializeField, Tooltip("White pitch noise, deg (1 sigma).")] private float _pitchNoiseDeg = 0.2f;
        [SerializeField, Tooltip("White yaw noise, deg (1 sigma).")] private float _yawNoiseDeg = 0.3f;
        [SerializeField, Tooltip("Correlated yaw (heading) bias, deg (Gauss-Markov stationary sigma).")] private float _yawBiasSigmaDeg = 1.0f;
        [SerializeField, Tooltip("Yaw bias correlation time (s).")] private float _yawBiasTau = 300f;

        // State
        private Vector3 _posInRb;          // IMU position in the Rigidbody's local frame
        private Quaternion _rotInRb = Quaternion.identity;
        private SensorDelayBuffer _delayBuffer;
        private bool _hasKinematics;
        private Vector3 _prevPointVel, _prevPos;
        private ArticulationBody _targetArticulation; // used when the mount has no Rigidbody (articulated robots)
        private Quaternion _prevRot;
        private Vector3 _pointAccelWorld, _omegaWorld, _imuPosWorld;
        private Quaternion _imuRotWorld = Quaternion.identity;
        private ImuAxisError[] _gyroErr = new ImuAxisError[3];
        private ImuAxisError[] _accelErr = new ImuAxisError[3];
        private GaussMarkov _yawBias;
        private double _relativeYaw0;
        private bool _relativeYawSet;

        // ---- Runtime API --------------------------------------------------------------
        public Rigidbody TargetRigidbody { get => _targetRigidbody; set { _targetRigidbody = value; if (_isInitialized) ResolveMount(); } }
        public float DelaySeconds { get => _delaySeconds; set => _delaySeconds = Mathf.Max(0f, value); }
        public bool IncludeGravity { get => _includeGravity; set => _includeGravity = value; }
        public bool EnableNoise { get => _enableNoise; set => _enableNoise = value; }
        public ImuNoiseParams Gyro { get => _gyro; set => _gyro = value; }
        public ImuNoiseParams Accel { get => _accel; set => _accel = value; }
        public bool PublishOrientation { get => _publishOrientation; set => _publishOrientation = value; }
        public ImuOrientationMode OrientationMode { get => _orientationMode; set { _orientationMode = value; _relativeYawSet = false; } }
        public float RollNoiseDeg { get => _rollNoiseDeg; set => _rollNoiseDeg = Mathf.Max(0, value); }
        public float PitchNoiseDeg { get => _pitchNoiseDeg; set => _pitchNoiseDeg = Mathf.Max(0, value); }
        public float YawNoiseDeg { get => _yawNoiseDeg; set => _yawNoiseDeg = Mathf.Max(0, value); }
        public float YawBiasSigmaDeg { get => _yawBiasSigmaDeg; set => _yawBiasSigmaDeg = Mathf.Max(0, value); }
        public float YawBiasTau { get => _yawBiasTau; set => _yawBiasTau = Mathf.Max(0, value); }

        /// <summary>Last published specific force in the IMU's Unity local axes (m/s^2), noise included.</summary>
        public Vector3 LastLinearAcceleration { get; private set; }
        /// <summary>Last published angular velocity in the IMU's Unity local axes (rad/s, Unity convention), noise included.</summary>
        public Vector3 LastAngularVelocity { get; private set; }
        /// <summary>Last published orientation (ROS ENU or relative frame, FLU body).</summary>
        public DQuat LastOrientation { get; private set; } = DQuat.Identity;
        /// <summary>Last true (noise-free) ENU yaw of imu_link, rad, CCW from east, true north referenced.</summary>
        public double LastTrueYawEnu { get; private set; }

        /// <summary>Re-zero the yaw in Relative mode at the current heading (e.g. on scenario reset).</summary>
        public void ResetRelativeHeading() => _relativeYawSet = false;

        // Defaults are set in the constructor so AddComponent at runtime gets them too
        // (Reset() only runs in the Editor). Serialized values still override them.
        public ImuSensor()
        {
            _topicName = "/imu/data";
            _frameId = "imu_link";
            _publishRate = 100f;
        }

        protected override void PreInitialize()
        {
            ResolveMount();
            InitErrors();
        }

        private void ResolveMount()
        {
            if (_targetRigidbody == null) _targetRigidbody = GetComponentInParent<Rigidbody>();
            _hasKinematics = false;
            _targetArticulation = _targetRigidbody == null ? GetComponentInParent<ArticulationBody>() : null;
            if (_targetRigidbody != null)
            {
                _posInRb = Quaternion.Inverse(_targetRigidbody.rotation) * (transform.position - _targetRigidbody.position);
                _rotInRb = Quaternion.Inverse(_targetRigidbody.rotation) * transform.rotation;
                _delayBuffer = SensorDelayBuffer.GetOrCreate(_targetRigidbody);
            }
        }

        private void InitErrors()
        {
            var rng = Rng;
            for (int i = 0; i < 3; i++)
            {
                _gyroErr[i].Init(rng, _gyro.turnOnBiasSigma, _gyro.biasInstability);
                _accelErr[i].Init(rng, _accel.turnOnBiasSigma, _accel.biasInstability);
            }
            _yawBias = default;
            _yawBias.InitStationary(rng, _yawBiasSigmaDeg * Mathf.Deg2Rad);
        }

        protected override void OnReseeded() => InitErrors();

        protected override void FixedUpdate()
        {
            if (_enabled && _isInitialized) UpdateKinematics(Time.fixedDeltaTime);
            base.FixedUpdate();
        }

        /// <summary>Differentiate the IMU point velocity every physics step (lever arm included).</summary>
        private void UpdateKinematics(float dt)
        {
            Vector3 pointVel;
            if (_targetRigidbody != null)
            {
                Vector3 pos, linVel, angVel;
                Quaternion rot;
                if (_delaySeconds > 0f && _delayBuffer != null)
                {
                    var s = _delayBuffer.GetDelayedState(_delaySeconds);
                    pos = s.position; rot = s.rotation; linVel = s.linearVelocity; angVel = s.angularVelocity;
                }
                else
                {
                    pos = _targetRigidbody.position; rot = _targetRigidbody.rotation;
                    linVel = _targetRigidbody.linearVelocity; angVel = _targetRigidbody.angularVelocity;
                }
                Vector3 r = rot * (_posInRb - _targetRigidbody.centerOfMass);
                pointVel = linVel + Vector3.Cross(angVel, r);
                _imuPosWorld = pos + rot * _posInRb;
                _imuRotWorld = rot * _rotInRb;
                _omegaWorld = angVel;
            }
            else if (_targetArticulation != null)
            {
                // Articulated mount: exact point velocity from the solver (lever arm included).
                pointVel = _targetArticulation.GetPointVelocity(transform.position);
                _omegaWorld = _targetArticulation.angularVelocity;
                _imuPosWorld = transform.position;
                _imuRotWorld = transform.rotation;
            }
            else
            {
                Vector3 pos = transform.position;
                Quaternion rot = transform.rotation;
                if (!_hasKinematics) { _prevPos = pos; _prevRot = rot; }
                pointVel = (pos - _prevPos) / dt;
                Quaternion dq = rot * Quaternion.Inverse(_prevRot);
                dq.ToAngleAxis(out float angleDeg, out Vector3 axis);
                if (angleDeg > 180f) angleDeg -= 360f;
                _omegaWorld = float.IsNaN(axis.x) || float.IsInfinity(axis.x) ? Vector3.zero : axis * (angleDeg * Mathf.Deg2Rad / dt);
                _prevPos = pos; _prevRot = rot;
                _imuPosWorld = pos;
                _imuRotWorld = rot;
            }

            if (!_hasKinematics)
            {
                _prevPointVel = pointVel;
                _hasKinematics = true;
            }
            _pointAccelWorld = (pointVel - _prevPointVel) / dt;
            _prevPointVel = pointVel;
        }

        protected override void SampleAndPublish()
        {
            if (!_hasKinematics) return;
            double dt = _publishInterval;
            var rng = Rng;
            Quaternion inv = Quaternion.Inverse(_imuRotWorld);

            // Specific force and angular rate in the IMU's Unity local axes.
            Vector3 f = _includeGravity ? _pointAccelWorld - UnityEngine.Physics.gravity : _pointAccelWorld;
            Vector3 fLocal = inv * f;
            Vector3 wLocal = inv * _omegaWorld;

            // Unity local -> FLU. Angular velocity is an axial vector: the handedness change flips its sign.
            double ax = fLocal.z, ay = -fLocal.x, az = fLocal.y;
            double gx = -wLocal.z, gy = wLocal.x, gz = -wLocal.y;

            double gyroSigma = 0, accelSigma = 0;
            if (_enableNoise)
            {
                gx += _gyroErr[0].Sample(rng, dt, _gyro.noiseDensity, _gyro.biasRandomWalk, _gyro.biasInstability, _gyro.biasCorrelationTime);
                gy += _gyroErr[1].Sample(rng, dt, _gyro.noiseDensity, _gyro.biasRandomWalk, _gyro.biasInstability, _gyro.biasCorrelationTime);
                gz += _gyroErr[2].Sample(rng, dt, _gyro.noiseDensity, _gyro.biasRandomWalk, _gyro.biasInstability, _gyro.biasCorrelationTime);
                ax += _accelErr[0].Sample(rng, dt, _accel.noiseDensity, _accel.biasRandomWalk, _accel.biasInstability, _accel.biasCorrelationTime);
                ay += _accelErr[1].Sample(rng, dt, _accel.noiseDensity, _accel.biasRandomWalk, _accel.biasInstability, _accel.biasCorrelationTime);
                az += _accelErr[2].Sample(rng, dt, _accel.noiseDensity, _accel.biasRandomWalk, _accel.biasInstability, _accel.biasCorrelationTime);
                gyroSigma = ImuAxisError.WhiteSigma(_gyro.noiseDensity, dt);
                accelSigma = ImuAxisError.WhiteSigma(_accel.noiseDensity, dt);
            }

            LastLinearAcceleration = new Vector3((float)-ay, (float)az, (float)ax);
            LastAngularVelocity = new Vector3((float)gy, (float)-gz, (float)-gx);

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new RosMessageTypes.Std.HeaderMsg();
            msg.header.frame_id = _frameId;
            SimClock.Stamp(msg.header);
            EnsureArrays(msg);

            msg.angular_velocity.x = gx; msg.angular_velocity.y = gy; msg.angular_velocity.z = gz;
            msg.linear_acceleration.x = ax; msg.linear_acceleration.y = ay; msg.linear_acceleration.z = az;
            SetDiagonal(msg.angular_velocity_covariance, Math.Max(gyroSigma * gyroSigma, 1e-12));
            SetDiagonal(msg.linear_acceleration_covariance, Math.Max(accelSigma * accelSigma, 1e-12));

            if (_publishOrientation)
            {
                DQuat q = ComputeOrientation(out double trueYaw);
                LastTrueYawEnu = trueYaw;

                double rollVar = 1e-12, pitchVar = 1e-12, yawVar = 1e-12;
                if (_enableNoise)
                {
                    double rs = _rollNoiseDeg * Mathf.Deg2Rad, ps = _pitchNoiseDeg * Mathf.Deg2Rad;
                    double ys = _yawNoiseDeg * Mathf.Deg2Rad, yb = _yawBiasSigmaDeg * Mathf.Deg2Rad;
                    double yawErr = _yawBias.Step(rng, yb, _yawBiasTau, dt) + rng.Gaussian(ys);
                    DQuat bodyErr = DQuat.AxisAngle(1, 0, 0, rng.Gaussian(rs)) * DQuat.AxisAngle(0, 1, 0, rng.Gaussian(ps));
                    q = (DQuat.RotZ(yawErr) * q * bodyErr).Normalized();
                    rollVar = Math.Max(rs * rs, 1e-12);
                    pitchVar = Math.Max(ps * ps, 1e-12);
                    yawVar = Math.Max(ys * ys + yb * yb, 1e-12);
                }
                LastOrientation = q;
                msg.orientation.x = q.X; msg.orientation.y = q.Y; msg.orientation.z = q.Z; msg.orientation.w = q.W;
                Array.Clear(msg.orientation_covariance, 0, 9);
                msg.orientation_covariance[0] = rollVar;
                msg.orientation_covariance[4] = pitchVar;
                msg.orientation_covariance[8] = yawVar;
            }
            else
            {
                msg.orientation.x = 0; msg.orientation.y = 0; msg.orientation.z = 0; msg.orientation.w = 1;
                Array.Clear(msg.orientation_covariance, 0, 9);
                msg.orientation_covariance[0] = -1.0;
            }

            Publish(msg);
        }

        /// <summary>Noise-free orientation of imu_link (FLU) in ENU or the relative frame.</summary>
        private DQuat ComputeOrientation(out double trueYawEnu)
        {
            Vector3 fwd = _imuRotWorld * Vector3.forward;
            Vector3 right = _imuRotWorld * Vector3.right;
            Vector3 up = _imuRotWorld * Vector3.up;
            DQuat qDatum = EnuOrientation.FromUnityAxes(fwd.x, fwd.y, fwd.z, right.x, right.y, right.z, up.x, up.y, up.z);

            // Datum-ENU -> true-north ENU at the IMU position (meridian convergence; ~0 near the datum).
            double beta = GeoReference.NorthBearingAtRad(_imuPosWorld);
            DQuat qTrue = beta != 0.0 ? (DQuat.RotZ(beta) * qDatum).Normalized() : qDatum;
            trueYawEnu = qTrue.Yaw;

            if (_orientationMode == ImuOrientationMode.Enu) return qTrue;

            if (!_relativeYawSet)
            {
                _relativeYaw0 = qTrue.Yaw;
                _relativeYawSet = true;
            }
            return (DQuat.RotZ(-_relativeYaw0) * qTrue).Normalized();
        }

        private static void EnsureArrays(ImuMsg msg)
        {
            if (msg.orientation_covariance == null || msg.orientation_covariance.Length != 9) msg.orientation_covariance = new double[9];
            if (msg.angular_velocity_covariance == null || msg.angular_velocity_covariance.Length != 9) msg.angular_velocity_covariance = new double[9];
            if (msg.linear_acceleration_covariance == null || msg.linear_acceleration_covariance.Length != 9) msg.linear_acceleration_covariance = new double[9];
            if (msg.orientation == null) msg.orientation = new RosMessageTypes.Geometry.QuaternionMsg();
            if (msg.angular_velocity == null) msg.angular_velocity = new RosMessageTypes.Geometry.Vector3Msg();
            if (msg.linear_acceleration == null) msg.linear_acceleration = new RosMessageTypes.Geometry.Vector3Msg();
        }

        private static void SetDiagonal(double[] cov, double variance)
        {
            Array.Clear(cov, 0, 9);
            cov[0] = variance; cov[4] = variance; cov[8] = variance;
        }
    }
}
