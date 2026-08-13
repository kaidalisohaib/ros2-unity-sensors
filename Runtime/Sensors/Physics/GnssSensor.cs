using UnityEngine;
using sensor_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;
using Ros2UnitySensors.DataTypes;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// GNSS / GPS Sensor Publisher.
    /// Publishes sensor_msgs/NavSatFix by converting Unity world coordinates into WGS84 Geodetic coordinates using UTM.
    /// </summary>
    public class GnssSensor : Ros2SensorBase<NavSatFix>
    {
        [Header("GNSS Configuration")]
        [SerializeField, Tooltip("The geographic coordinate of the Unity Scene Origin (0,0,0)")]
        private GeoCoordinate _sceneOrigin = new GeoCoordinate(42.6683, -83.1931, 285.0); // E.g., Oakland University (IGVC)

        [Header("Noise Settings")]
        [SerializeField, Tooltip("Circular Error Probable (CEP) in meters")]
        [Range(0f, 5f)]
        private float _positionNoiseCEP = 1.5f;

        private UtmCoordinateConverter _converter;

        protected override void PreInitialize()
        {
            _converter = new UtmCoordinateConverter(_sceneOrigin);
        }

        protected override void InitSensor()
        {
            _msg.Header = new std_msgs.msg.Header { Frame_id = _frameId };
            _msg.Status = new NavSatStatus 
            { 
                Status = NavSatStatus.STATUS_FIX, 
                Service = NavSatStatus.SERVICE_GPS 
            };
            
            // Set covariance based on CEP (approximate variance)
            double variance = Mathf.Pow(_positionNoiseCEP, 2);
            _msg.Position_covariance[0] = variance;
            _msg.Position_covariance[4] = variance;
            _msg.Position_covariance[8] = variance;
            _msg.Position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN;
        }

        protected override void SampleAndPublish()
        {
            Vector3 currentPos = transform.position;
            
            // Apply Gaussian noise
            if (_positionNoiseCEP > 0)
            {
                currentPos += Stochastic.GenerateWhiteNoiseVector(_positionNoiseCEP);
            }

            // Convert to WGS84
            GeoCoordinate wgs84 = _converter.ToWgs84(currentPos);

            _msg.Latitude = wgs84.latitude;
            _msg.Longitude = wgs84.longitude;
            _msg.Altitude = wgs84.altitude;

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp);
            _publisher.Publish(_msg);
        }
    }
}
