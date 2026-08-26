using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;
using Ros2UnitySensors.DataTypes;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Simulate a GNSS sensor.
    /// Convert Unity world coordinates into WGS84 Geodetic coordinates.
    /// Publish the sensor_msgs/NavSatFix message.
    /// </summary>
    public class GnssSensor : Ros2SensorBase<NavSatFixMsg>
    {
        [Header("GNSS Configuration")]
        [SerializeField, Tooltip("Set the geographic coordinate of the Unity scene origin.")]
        private GeoCoordinate _sceneOrigin = new GeoCoordinate(42.6683, -83.1931, 285.0); // Set to Oakland University by default.

        [Header("Noise Settings")]
        [SerializeField, Tooltip("Set the Circular Error Probable in meters.")]
        [Range(0f, 5f)]
        private float _positionNoiseCEP = 1.5f;

        public float PositionNoiseCEP => _positionNoiseCEP;

        public Vector3 LastSampledPosition { get; private set; }

        private UtmCoordinateConverter _converter;

        protected override void PreInitialize()
        {
            _converter = new UtmCoordinateConverter(_sceneOrigin);
        }

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void SampleAndPublish()
        {
            Vector3 currentPos = transform.position;
            
            // Add the Gaussian noise.
            if (_positionNoiseCEP > 0)
            {
                currentPos += Stochastic.GenerateWhiteNoiseVector(_positionNoiseCEP);
            }

            LastSampledPosition = currentPos;

            // Convert to WGS84 coordinates.
            GeoCoordinate wgs84 = _converter.ToWgs84(currentPos);

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            if (msg.status == null) msg.status = new NavSatStatusMsg();
            msg.status.status = NavSatStatusMsg.STATUS_FIX;
            msg.status.service = NavSatStatusMsg.SERVICE_GPS;

            msg.latitude = wgs84.latitude;
            msg.longitude = wgs84.longitude;
            msg.altitude = wgs84.altitude;

            if (msg.position_covariance == null || msg.position_covariance.Length != 9)
            {
                msg.position_covariance = new double[9];
            }

            // Calculate the covariance matrix from the Circular Error Probable.
            double variance = Mathf.Pow(_positionNoiseCEP, 2);
            msg.position_covariance[0] = variance;
            msg.position_covariance[4] = variance;
            msg.position_covariance[8] = variance;
            msg.position_covariance_type = NavSatFixMsg.COVARIANCE_TYPE_DIAGONAL_KNOWN;

            _rosTopic.Publish(msg);
        }
    }
}
