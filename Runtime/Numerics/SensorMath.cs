using System;

namespace Ros2UnitySensors.Numerics
{
    /// <summary>GNSS accuracy conversions.</summary>
    public static class GnssMath
    {
        /// <summary>sqrt(2 ln 2): CEP (50 % horizontal radius) of a circular 2D Gaussian divided by its per-axis sigma.</summary>
        public const double CepPerSigma = 1.1774100225154747;

        /// <summary>Per-axis horizontal sigma from CEP: sigma = CEP / 1.1774.</summary>
        public static double CepToSigma(double cep) => cep / CepPerSigma;

        public static double SigmaToCep(double sigma) => sigma * CepPerSigma;

        /// <summary>
        /// Heading sigma (rad) of a dual-antenna baseline: sqrt(2) * sigmaRelPos / baseline.
        /// Both antenna errors contribute, so the relative error is sqrt(2) times the per-antenna sigma.
        /// </summary>
        public static double DualAntennaHeadingSigma(double positionSigma, double baselineM)
        {
            if (baselineM <= 1e-6) return Math.PI;
            return Math.Min(Math.PI, Math.Sqrt(2.0) * positionSigma / baselineM);
        }
    }

    /// <summary>Heading convention helpers. ENU yaw is CCW from east; bearing is CW from north.</summary>
    public static class HeadingMath
    {
        public static double WrapDeg360(double deg)
        {
            deg %= 360.0;
            if (deg < 0) deg += 360.0;
            return deg;
        }

        public static double WrapPi(double rad)
        {
            rad = Math.IEEERemainder(rad, 2.0 * Math.PI);
            return rad;
        }

        /// <summary>ENU yaw (rad, CCW from east) to compass bearing (deg, CW from north, [0,360)).</summary>
        public static double EnuYawToBearingDeg(double yawRad) => WrapDeg360(90.0 - yawRad * Wgs84.Rad2Deg);

        /// <summary>Compass bearing (deg) to ENU yaw (rad, wrapped to [-pi, pi]).</summary>
        public static double BearingDegToEnuYaw(double bearingDeg) => WrapPi((90.0 - bearingDeg) * Wgs84.Deg2Rad);

        /// <summary>Bearing (deg, CW from north) of a horizontal east/north vector.</summary>
        public static double BearingDeg(double east, double north) => WrapDeg360(Math.Atan2(east, north) * Wgs84.Rad2Deg);
    }

    /// <summary>Minimal double-precision quaternion (x, y, z, w), right-handed, Hamilton product.</summary>
    [Serializable]
    public struct DQuat
    {
        public double X, Y, Z, W;

        public DQuat(double x, double y, double z, double w) { X = x; Y = y; Z = z; W = w; }

        public static DQuat Identity => new DQuat(0, 0, 0, 1);

        public static DQuat AxisAngle(double ax, double ay, double az, double angle)
        {
            double n = Math.Sqrt(ax * ax + ay * ay + az * az);
            if (n < 1e-15) return Identity;
            double s = Math.Sin(angle * 0.5) / n;
            return new DQuat(ax * s, ay * s, az * s, Math.Cos(angle * 0.5));
        }

        public static DQuat RotZ(double angle) => new DQuat(0, 0, Math.Sin(angle * 0.5), Math.Cos(angle * 0.5));

        public static DQuat operator *(DQuat a, DQuat b)
        {
            return new DQuat(
                a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
                a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
                a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
                a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);
        }

        public DQuat Normalized()
        {
            double n = Math.Sqrt(X * X + Y * Y + Z * Z + W * W);
            if (n < 1e-15) return Identity;
            // Keep w >= 0 so the output is canonical.
            double s = (W < 0 ? -1.0 : 1.0) / n;
            return new DQuat(X * s, Y * s, Z * s, W * s);
        }

        /// <summary>
        /// Quaternion from a rotation matrix given by its columns (the rotated x, y, z axes).
        /// </summary>
        public static DQuat FromAxes(double xx, double xy, double xz,
                                     double yx, double yy, double yz,
                                     double zx, double zy, double zz)
        {
            // m[row, col]: column 0 = x axis, column 1 = y axis, column 2 = z axis.
            double m00 = xx, m10 = xy, m20 = xz;
            double m01 = yx, m11 = yy, m21 = yz;
            double m02 = zx, m12 = zy, m22 = zz;
            double trace = m00 + m11 + m22;
            DQuat q;
            if (trace > 0)
            {
                double s = Math.Sqrt(trace + 1.0) * 2.0;
                q = new DQuat((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s);
            }
            else if (m00 > m11 && m00 > m22)
            {
                double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2.0;
                q = new DQuat(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
            }
            else if (m11 > m22)
            {
                double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2.0;
                q = new DQuat((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s);
            }
            else
            {
                double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2.0;
                q = new DQuat((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s);
            }
            return q.Normalized();
        }

        /// <summary>Rotate a vector.</summary>
        public void Rotate(double vx, double vy, double vz, out double rx, out double ry, out double rz)
        {
            // v' = v + 2w (q x v) + 2 q x (q x v)
            double tx = 2.0 * (Y * vz - Z * vy);
            double ty = 2.0 * (Z * vx - X * vz);
            double tz = 2.0 * (X * vy - Y * vx);
            rx = vx + W * tx + (Y * tz - Z * ty);
            ry = vy + W * ty + (Z * tx - X * tz);
            rz = vz + W * tz + (X * ty - Y * tx);
        }

        /// <summary>Yaw (rad) about +z of a ZYX (yaw-pitch-roll) decomposition.</summary>
        public double Yaw => Math.Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));
    }

    /// <summary>
    /// Orientation of a Unity transform expressed as REP-103 frames:
    /// body = FLU (x forward, y left, z up), world = ENU with Unity +X east, +Z north, +Y up.
    /// </summary>
    public static class EnuOrientation
    {
        /// <summary>
        /// Body (FLU) orientation in ENU from the transform's Unity world axes
        /// (transform.forward, transform.right, transform.up, each as Unity x, y, z).
        /// </summary>
        public static DQuat FromUnityAxes(double fx, double fy, double fz,
                                          double rx, double ry, double rz,
                                          double ux, double uy, double uz)
        {
            // Unity world (x, y, z) -> ENU (x, z, y).
            // Body x = forward, body y = left = -right, body z = up.
            return DQuat.FromAxes(
                fx, fz, fy,
                -rx, -rz, -ry,
                ux, uz, uy);
        }

        /// <summary>ENU yaw (rad, CCW from east) of a Unity world direction.</summary>
        public static double YawOfUnityDirection(double x, double z) => Math.Atan2(z, x);
    }

    /// <summary>
    /// Stereo (active IR) depth noise model after Intel's RealSense guidance:
    /// d = f B / z,  d' = d + N(0, subpixel),  z' = f B / d'.
    /// The depth RMS error grows as z^2 * subpixel / (f B).
    /// </summary>
    public static class StereoDepthMath
    {
        public static double Disparity(double z, double focalPx, double baselineM) => focalPx * baselineM / z;

        public static double DepthFromDisparity(double d, double focalPx, double baselineM) => focalPx * baselineM / d;

        /// <summary>Expected depth RMS error (m) at depth z (m).</summary>
        public static double DepthRms(double z, double focalPx, double baselineM, double subpixel)
            => z * z * subpixel / (focalPx * baselineM);

        /// <summary>Apply disparity noise to one depth sample; returns 0 when the noisy disparity is non-positive.</summary>
        public static double AddDisparityNoise(double z, double focalPx, double baselineM, double subpixel, double standardNormal)
        {
            if (z <= 0) return 0;
            double d = focalPx * baselineM / z + subpixel * standardNormal;
            return d > 1e-6 ? focalPx * baselineM / d : 0;
        }

        /// <summary>Focal length in pixels for a horizontal FOV across a width in pixels.</summary>
        public static double FocalFromHfov(double widthPx, double hfovDeg)
            => 0.5 * widthPx / Math.Tan(0.5 * hfovDeg * Wgs84.Deg2Rad);
    }
}
