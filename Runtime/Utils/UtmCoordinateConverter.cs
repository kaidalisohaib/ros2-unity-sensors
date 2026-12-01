using System;
using UnityEngine;
using Ros2UnitySensors.DataTypes;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Convert local Unity coordinates to WGS84 Geodetic coordinates.
    /// Use the Universal Transverse Mercator projection.
    /// Deprecated: it treats Unity +Z as UTM grid north rather than true north.
    /// Use <see cref="Ros2UnitySensors.Core.GeoReference"/> (exact ECEF/ENU tangent plane).
    /// </summary>
    [Obsolete("Use Ros2UnitySensors.Core.GeoReference (true-north local tangent plane).")]
    public class UtmCoordinateConverter
    {
        // Set the WGS84 ellipsoid constants.
        private const double a = 6378137.0; // Set the semi-major axis.
        private const double f = 1.0 / 298.257223563; // Set the flattening.
        private const double k0 = 0.9996; // Set the UTM scale factor.
        
        private readonly double e2; // Set the squared eccentricity.
        private readonly double e4;
        private readonly double e6;
        private readonly double ep2; // Set the second squared eccentricity.

        private readonly GeoCoordinate _origin;
        private readonly double _originEasting;
        private readonly double _originNorthing;
        private readonly int _utmZone;
        private readonly double _centralMeridian;

        public UtmCoordinateConverter(GeoCoordinate origin)
        {
            _origin = origin;
            e2 = 2 * f - f * f;
            e4 = e2 * e2;
            e6 = e4 * e2;
            ep2 = e2 / (1 - e2);

            // Calculate the UTM zone.
            _utmZone = (int)Math.Floor((origin.longitude + 180.0) / 6.0) + 1;
            // Calculate the central meridian.
            _centralMeridian = ((_utmZone - 1) * 6 - 180 + 3) * Math.PI / 180.0;

            // Calculate the easting and northing of the origin.
            LatLonToUtm(origin.latitude, origin.longitude, out _originEasting, out _originNorthing);
        }

        /// <summary>
        /// Convert a local Unity position into a WGS84 GeoCoordinate.
        /// </summary>
        public GeoCoordinate ToWgs84(Vector3 localPosition)
        {
            // Read the local Unity position.
            double easting = _originEasting + localPosition.x;
            double northing = _originNorthing + localPosition.z;
            double altitude = _origin.altitude + localPosition.y;

            UtmToLatLon(easting, northing, out double lat, out double lon);

            return new GeoCoordinate(lat, lon, altitude);
        }

        private void LatLonToUtm(double latDegrees, double lonDegrees, out double easting, out double northing)
        {
            double lat = latDegrees * Math.PI / 180.0;
            double lon = lonDegrees * Math.PI / 180.0;

            double N = a / Math.Sqrt(1 - e2 * Math.Sin(lat) * Math.Sin(lat));
            double T = Math.Tan(lat) * Math.Tan(lat);
            double C = ep2 * Math.Cos(lat) * Math.Cos(lat);
            double A = Math.Cos(lat) * (lon - _centralMeridian);

            double M = a * ((1 - e2 / 4 - 3 * e4 / 64 - 5 * e6 / 256) * lat
                            - (3 * e2 / 8 + 3 * e4 / 32 + 45 * e6 / 1024) * Math.Sin(2 * lat)
                            + (15 * e4 / 256 + 45 * e6 / 1024) * Math.Sin(4 * lat)
                            - (35 * e6 / 3072) * Math.Sin(6 * lat));

            easting = k0 * N * (A + (1 - T + C) * A * A * A / 6
                                  + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * A * A * A * A * A / 120) 
                      + 500000.0;

            northing = k0 * (M + N * Math.Tan(lat) * (A * A / 2 
                                                      + (5 - T + 9 * C + 4 * C * C) * A * A * A * A / 24 
                                                      + (61 - 58 * T + T * T + 600 * C - 330 * ep2) * A * A * A * A * A * A / 720));
            
            // Add the false northing for the southern hemisphere.
            if (latDegrees < 0)
            {
                northing += 10000000.0;
            }
        }

        private void UtmToLatLon(double easting, double northing, out double latDegrees, out double lonDegrees)
        {
            double e1 = (1 - Math.Sqrt(1 - e2)) / (1 + Math.Sqrt(1 - e2));

            double x = easting - 500000.0;
            double y = northing;
            
            // Check the origin latitude. Remove the false northing for the southern hemisphere.
            if (_origin.latitude < 0)
            {
                y -= 10000000.0;
            }

            double M = y / k0;
            double mu = M / (a * (1 - e2 / 4 - 3 * e4 / 64 - 5 * e6 / 256));

            double phi1Rad = mu + (3 * e1 / 2 - 27 * e1 * e1 * e1 / 32) * Math.Sin(2 * mu)
                                + (21 * e1 * e1 / 16 - 55 * e1 * e1 * e1 * e1 / 32) * Math.Sin(4 * mu)
                                + (151 * e1 * e1 * e1 / 96) * Math.Sin(6 * mu);

            double N1 = a / Math.Sqrt(1 - e2 * Math.Sin(phi1Rad) * Math.Sin(phi1Rad));
            double T1 = Math.Tan(phi1Rad) * Math.Tan(phi1Rad);
            double C1 = ep2 * Math.Cos(phi1Rad) * Math.Cos(phi1Rad);
            double R1 = a * (1 - e2) / Math.Pow(1 - e2 * Math.Sin(phi1Rad) * Math.Sin(phi1Rad), 1.5);
            double D = x / (N1 * k0);

            double lat = phi1Rad - (N1 * Math.Tan(phi1Rad) / R1) * 
                         (D * D / 2 - (5 + 3 * T1 + 10 * C1 - 4 * C1 * C1 - 9 * ep2) * D * D * D * D / 24
                          + (61 + 90 * T1 + 298 * C1 + 45 * T1 * T1 - 252 * ep2 - 3 * C1 * C1) * D * D * D * D * D * D / 720);

            double lon = (D - (1 + 2 * T1 + C1) * D * D * D / 6
                          + (5 - 2 * C1 + 28 * T1 - 3 * C1 * C1 + 8 * ep2 + 24 * T1 * T1) * D * D * D * D * D / 120) / Math.Cos(phi1Rad);

            latDegrees = lat * 180.0 / Math.PI;
            lonDegrees = _centralMeridian * 180.0 / Math.PI + lon * 180.0 / Math.PI;
        }
    }
}
