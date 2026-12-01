using System;

namespace Ros2UnitySensors.Numerics
{
    /// <summary>
    /// WGS84 ellipsoid conversions in double precision: geodetic (lat, lon, ellipsoidal h)
    /// &lt;-&gt; ECEF &lt;-&gt; local East-North-Up tangent plane. Pure C#.
    /// </summary>
    public static class Wgs84
    {
        public const double A = 6378137.0;                 // semi-major axis (m)
        public const double F = 1.0 / 298.257223563;       // flattening
        public const double B = A * (1.0 - F);             // semi-minor axis (m)
        public const double E2 = F * (2.0 - F);            // first eccentricity squared
        public const double Deg2Rad = Math.PI / 180.0;
        public const double Rad2Deg = 180.0 / Math.PI;

        public static void GeodeticToEcef(double latDeg, double lonDeg, double h,
                                          out double x, out double y, out double z)
        {
            double lat = latDeg * Deg2Rad, lon = lonDeg * Deg2Rad;
            double sLat = Math.Sin(lat), cLat = Math.Cos(lat);
            double sLon = Math.Sin(lon), cLon = Math.Cos(lon);
            double n = A / Math.Sqrt(1.0 - E2 * sLat * sLat);
            x = (n + h) * cLat * cLon;
            y = (n + h) * cLat * sLon;
            z = (n * (1.0 - E2) + h) * sLat;
        }

        /// <summary>
        /// ECEF to geodetic. Fixed-point iteration on latitude with the pole-safe height
        /// formula; converges to well below 1e-9 m in a handful of iterations.
        /// </summary>
        public static void EcefToGeodetic(double x, double y, double z,
                                          out double latDeg, out double lonDeg, out double h)
        {
            double lon = Math.Atan2(y, x);
            double p = Math.Sqrt(x * x + y * y);
            double lat = Math.Atan2(z, p * (1.0 - E2));
            for (int i = 0; i < 10; i++)
            {
                double s = Math.Sin(lat);
                double n = A / Math.Sqrt(1.0 - E2 * s * s);
                double hh = p * Math.Cos(lat) + z * s - A * A / n;
                double next = Math.Atan2(z, p * (1.0 - E2 * n / (n + hh)));
                if (Math.Abs(next - lat) < 1e-15) { lat = next; break; }
                lat = next;
            }
            double sl = Math.Sin(lat);
            double nn = A / Math.Sqrt(1.0 - E2 * sl * sl);
            h = p * Math.Cos(lat) + z * sl - A * A / nn;
            latDeg = lat * Rad2Deg;
            lonDeg = lon * Rad2Deg;
        }
    }

    /// <summary>
    /// Local tangent plane (ENU) anchored at a geodetic datum. Immutable.
    /// </summary>
    public sealed class LocalTangentPlane
    {
        public double DatumLat { get; }
        public double DatumLon { get; }
        public double DatumAlt { get; }

        private readonly double _x0, _y0, _z0;
        // Rows of the ECEF -> ENU rotation.
        private readonly double _eX, _eY;              // east  = (-sinLon, cosLon, 0)
        private readonly double _nX, _nY, _nZ;         // north = (-sinLat cosLon, -sinLat sinLon, cosLat)
        private readonly double _uX, _uY, _uZ;         // up    = (cosLat cosLon, cosLat sinLon, sinLat)

        public LocalTangentPlane(double latDeg, double lonDeg, double altM)
        {
            DatumLat = latDeg;
            DatumLon = lonDeg;
            DatumAlt = altM;
            Wgs84.GeodeticToEcef(latDeg, lonDeg, altM, out _x0, out _y0, out _z0);
            double lat = latDeg * Wgs84.Deg2Rad, lon = lonDeg * Wgs84.Deg2Rad;
            double sLat = Math.Sin(lat), cLat = Math.Cos(lat), sLon = Math.Sin(lon), cLon = Math.Cos(lon);
            _eX = -sLon; _eY = cLon;
            _nX = -sLat * cLon; _nY = -sLat * sLon; _nZ = cLat;
            _uX = cLat * cLon; _uY = cLat * sLon; _uZ = sLat;
        }

        public void EcefToEnu(double x, double y, double z, out double e, out double n, out double u)
        {
            double dx = x - _x0, dy = y - _y0, dz = z - _z0;
            e = _eX * dx + _eY * dy;
            n = _nX * dx + _nY * dy + _nZ * dz;
            u = _uX * dx + _uY * dy + _uZ * dz;
        }

        public void EnuToEcef(double e, double n, double u, out double x, out double y, out double z)
        {
            // Transpose of the ECEF -> ENU rotation.
            x = _x0 + _eX * e + _nX * n + _uX * u;
            y = _y0 + _eY * e + _nY * n + _uY * u;
            z = _z0 + _nZ * n + _uZ * u;
        }

        public void GeodeticToEnu(double latDeg, double lonDeg, double h, out double e, out double n, out double u)
        {
            Wgs84.GeodeticToEcef(latDeg, lonDeg, h, out double x, out double y, out double z);
            EcefToEnu(x, y, z, out e, out n, out u);
        }

        public void EnuToGeodetic(double e, double n, double u, out double latDeg, out double lonDeg, out double h)
        {
            EnuToEcef(e, n, u, out double x, out double y, out double z);
            Wgs84.EcefToGeodetic(x, y, z, out latDeg, out lonDeg, out h);
        }

        /// <summary>
        /// Bearing (rad, clockwise from datum north) of true north at a point given in
        /// datum ENU. Negative east of the datum in the northern hemisphere (meridian
        /// convergence). A heading measured in the datum frame converts to a true
        /// heading as: trueBearing = datumBearing - NorthBearingAt(...).
        /// </summary>
        public double NorthBearingAt(double e, double n, double u)
        {
            EnuToGeodetic(e, n, u, out double latDeg, out double lonDeg, out _);
            double lat = latDeg * Wgs84.Deg2Rad, lon = lonDeg * Wgs84.Deg2Rad;
            // Local north unit vector in ECEF.
            double nx = -Math.Sin(lat) * Math.Cos(lon);
            double ny = -Math.Sin(lat) * Math.Sin(lon);
            double nz = Math.Cos(lat);
            double ne = _eX * nx + _eY * ny;
            double nn = _nX * nx + _nY * ny + _nZ * nz;
            return Math.Atan2(ne, nn);
        }
    }
}
