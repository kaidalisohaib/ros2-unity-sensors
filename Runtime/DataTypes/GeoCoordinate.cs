using System;
using UnityEngine;

namespace Ros2UnitySensors.DataTypes
{
    [Serializable]
    public struct GeoCoordinate
    {
        [Tooltip("Latitude in degrees")]
        public double latitude;
        
        [Tooltip("Longitude in degrees")]
        public double longitude;
        
        [Tooltip("Altitude in meters")]
        public double altitude;

        public GeoCoordinate(double lat, double lon, double alt)
        {
            latitude = lat;
            longitude = lon;
            altitude = alt;
        }

        public override string ToString()
        {
            return $"Lat: {latitude}, Lon: {longitude}, Alt: {altitude}";
        }
    }
}
