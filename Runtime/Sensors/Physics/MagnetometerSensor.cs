using System;
using UnityEngine;
using RosMessageTypes.Sensor;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// 3-axis magnetometer publishing sensor_msgs/MagneticField (tesla) in the sensor frame (FLU).
    /// Earth field from total intensity, inclination and declination (defaults: Drumheller,
    /// AB, 51.47 N 112.7 W: ~56 uT, inclination ~73 deg down, declination ~+13 deg east),
    /// plus a constant hard-iron offset, a host-settable disturbance (e.g. motor currents)
    /// and white noise. Off by default in the rover config; add the component to enable it.
    /// </summary>
    public class MagnetometerSensor : Ros2SensorBase<MagneticFieldMsg>
    {
        [Header("Earth field")]
        [SerializeField, Tooltip("Total field intensity (microtesla).")] private float _totalFieldMicroTesla = 56.0f;
        [SerializeField, Tooltip("Inclination / dip (deg, positive = field points down).")] private float _inclinationDeg = 73.0f;
        [SerializeField, Tooltip("Declination (deg, positive = magnetic north east of true north).")] private float _declinationDeg = 13.0f;

        [Header("Errors")]
        [SerializeField] private bool _enableNoise = true;
        [SerializeField, Tooltip("White noise per axis (microtesla, 1 sigma).")] private float _noiseMicroTesla = 0.3f;
        [SerializeField, Tooltip("Constant hard-iron offset in the sensor's FLU axes (microtesla).")] private Vector3 _hardIronMicroTesla = Vector3.zero;

        /// <summary>Extra field in the sensor's FLU axes (microtesla), e.g. set by the host from motor currents.</summary>
        public Vector3 DisturbanceMicroTesla { get; set; }

        public float TotalFieldMicroTesla { get => _totalFieldMicroTesla; set => _totalFieldMicroTesla = value; }
        public float InclinationDeg { get => _inclinationDeg; set => _inclinationDeg = value; }
        public float DeclinationDeg { get => _declinationDeg; set => _declinationDeg = value; }
        public bool EnableNoise { get => _enableNoise; set => _enableNoise = value; }
        public float NoiseMicroTesla { get => _noiseMicroTesla; set => _noiseMicroTesla = Mathf.Max(0, value); }
        public Vector3 HardIronMicroTesla { get => _hardIronMicroTesla; set => _hardIronMicroTesla = value; }

        /// <summary>Last published field in FLU (microtesla).</summary>
        public Vector3 LastFieldMicroTesla { get; private set; }

        public MagnetometerSensor()
        {
            _topicName = "/imu/mag";
            _frameId = "imu_link";
            _publishRate = 50f;
        }

        /// <summary>Earth field in ENU (microtesla) for the configured intensity, inclination and declination.</summary>
        public Vector3 EarthFieldEnu()
        {
            double inc = _inclinationDeg * Mathf.Deg2Rad, dec = _declinationDeg * Mathf.Deg2Rad;
            double h = _totalFieldMicroTesla * Math.Cos(inc);
            double down = _totalFieldMicroTesla * Math.Sin(inc);
            return new Vector3((float)(h * Math.Sin(dec)), (float)(h * Math.Cos(dec)), (float)-down);
        }

        protected override void SampleAndPublish()
        {
            Vector3 enu = EarthFieldEnu();
            // ENU -> Unity world (x = E, y = U, z = N) -> sensor local -> FLU.
            Vector3 world = new Vector3(enu.x, enu.z, enu.y);
            Vector3 local = Quaternion.Inverse(transform.rotation) * world;
            double bx = local.z, by = -local.x, bz = local.y;

            bx += _hardIronMicroTesla.x + DisturbanceMicroTesla.x;
            by += _hardIronMicroTesla.y + DisturbanceMicroTesla.y;
            bz += _hardIronMicroTesla.z + DisturbanceMicroTesla.z;

            double sigma = _enableNoise ? _noiseMicroTesla : 0.0;
            if (sigma > 0)
            {
                var rng = Rng;
                bx += rng.Gaussian(sigma); by += rng.Gaussian(sigma); bz += rng.Gaussian(sigma);
            }
            LastFieldMicroTesla = new Vector3((float)bx, (float)by, (float)bz);

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new RosMessageTypes.Std.HeaderMsg();
            msg.header.frame_id = _frameId;
            SimClock.Stamp(msg.header);
            if (msg.magnetic_field == null) msg.magnetic_field = new RosMessageTypes.Geometry.Vector3Msg();
            msg.magnetic_field.x = bx * 1e-6;
            msg.magnetic_field.y = by * 1e-6;
            msg.magnetic_field.z = bz * 1e-6;
            if (msg.magnetic_field_covariance == null || msg.magnetic_field_covariance.Length != 9) msg.magnetic_field_covariance = new double[9];
            Array.Clear(msg.magnetic_field_covariance, 0, 9);
            double var = Math.Max(sigma * 1e-6 * sigma * 1e-6, 1e-18);
            msg.magnetic_field_covariance[0] = var;
            msg.magnetic_field_covariance[4] = var;
            msg.magnetic_field_covariance[8] = var;
            Publish(msg);
        }
    }
}
