using System;
using UnityEngine;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// The scenario datum: the WGS84 point at the Unity world origin.
    /// Unity +X = east, +Z = north (true north at the datum), +Y = up.
    /// Conversions go through ECEF in double precision (exact local tangent plane,
    /// sub-millimetre round trip), so curvature is handled correctly over several km.
    /// The host app calls <see cref="SetDatum"/> when it loads a scenario.
    /// </summary>
    public static class GeoReference
    {
        private static LocalTangentPlane s_plane = new LocalTangentPlane(0, 0, 0);
        private static bool s_hasDatum;

        /// <summary>Raised after the datum changes.</summary>
        public static event Action DatumChanged;

        public static bool HasDatum => s_hasDatum;
        public static double DatumLat => s_plane.DatumLat;
        public static double DatumLon => s_plane.DatumLon;
        /// <summary>Ellipsoidal (WGS84) height of the datum in metres.</summary>
        public static double DatumAlt => s_plane.DatumAlt;

        /// <summary>The underlying tangent plane (immutable; replaced on every SetDatum).</summary>
        public static LocalTangentPlane Plane => s_plane;

        public static void SetDatum(double latDeg, double lonDeg, double ellipsoidalAltM)
        {
            if (double.IsNaN(latDeg) || double.IsNaN(lonDeg) || double.IsNaN(ellipsoidalAltM) ||
                latDeg < -90 || latDeg > 90)
            {
                Debug.LogError($"[GeoReference] Invalid datum ({latDeg}, {lonDeg}, {ellipsoidalAltM}).");
                return;
            }
            s_plane = new LocalTangentPlane(latDeg, lonDeg, ellipsoidalAltM);
            s_hasDatum = true;
            DatumChanged?.Invoke();
        }

        // ---- Unity <-> ENU -------------------------------------------------------------

        public static void UnityToEnu(Vector3 p, out double e, out double n, out double u)
        {
            e = p.x; n = p.z; u = p.y;
        }

        public static Vector3 EnuToUnity(double e, double n, double u) => new Vector3((float)e, (float)u, (float)n);

        // ---- Unity <-> geodetic --------------------------------------------------------

        public static void UnityToGeodetic(Vector3 unityWorldPos, out double latDeg, out double lonDeg, out double altM)
        {
            s_plane.EnuToGeodetic(unityWorldPos.x, unityWorldPos.z, unityWorldPos.y, out latDeg, out lonDeg, out altM);
        }

        /// <summary>Double-precision overload taking ENU metres (east, north, up) from the datum.</summary>
        public static void EnuToGeodetic(double e, double n, double u, out double latDeg, out double lonDeg, out double altM)
        {
            s_plane.EnuToGeodetic(e, n, u, out latDeg, out lonDeg, out altM);
        }

        public static void GeodeticToEnu(double latDeg, double lonDeg, double altM, out double e, out double n, out double u)
        {
            s_plane.GeodeticToEnu(latDeg, lonDeg, altM, out e, out n, out u);
        }

        public static Vector3 GeodeticToUnity(double latDeg, double lonDeg, double altM)
        {
            s_plane.GeodeticToEnu(latDeg, lonDeg, altM, out double e, out double n, out double u);
            return EnuToUnity(e, n, u);
        }

        // ---- Headings ------------------------------------------------------------------

        /// <summary>
        /// True bearing (deg, 0 = north, 90 = east) of a Unity direction, using the datum's north.
        /// Within a few km of the datum the meridian convergence is below ~0.05 deg; use the
        /// overload with a position to correct for it.
        /// </summary>
        public static double TrueBearingDeg(Vector3 unityForward)
        {
            return HeadingMath.BearingDeg(unityForward.x, unityForward.z);
        }

        /// <summary>True bearing (deg) of a Unity direction at a Unity position, with meridian convergence.</summary>
        public static double TrueBearingDeg(Vector3 unityForward, Vector3 unityPosition)
        {
            double datumBearing = HeadingMath.BearingDeg(unityForward.x, unityForward.z);
            return HeadingMath.WrapDeg360(datumBearing - NorthBearingAtRad(unityPosition) * Wgs84.Rad2Deg);
        }

        /// <summary>
        /// Bearing (rad, CW from datum north) of true north at a Unity position.
        /// ENU yaw measured in the datum frame converts to true-north yaw by adding this value.
        /// </summary>
        public static double NorthBearingAtRad(Vector3 unityPosition)
        {
            if (!s_hasDatum) return 0.0;
            return s_plane.NorthBearingAt(unityPosition.x, unityPosition.z, unityPosition.y);
        }

        internal static void ResetStatics()
        {
            s_plane = new LocalTangentPlane(0, 0, 0);
            s_hasDatum = false;
            DatumChanged = null;
        }
    }
}
