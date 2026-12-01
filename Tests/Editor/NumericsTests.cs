using System;
using NUnit.Framework;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Tests
{
    /// <summary>
    /// EditMode tests for the pure math in Ros2UnitySensors.Numerics. These files have no
    /// UnityEngine dependency, so the same tests also run under plain dotnet.
    /// </summary>
    public class NumericsTests
    {
        // ---- CEP -> sigma -----------------------------------------------------------------

        [Test]
        public void CepToSigma_UsesSqrt2Ln2()
        {
            Assert.AreEqual(1.0, GnssMath.CepToSigma(1.1774100225154747), 1e-12);
            Assert.AreEqual(1.5 / 1.17741, GnssMath.CepToSigma(1.5), 1e-5);
            Assert.AreEqual(2.0, GnssMath.SigmaToCep(GnssMath.CepToSigma(2.0)), 1e-12);
        }

        [Test]
        public void CepToSigma_HalfOfSamplesFallInsideCep()
        {
            var rng = new SensorRng(42);
            double cep = 2.0, sigma = GnssMath.CepToSigma(cep);
            int inside = 0, n = 200000;
            for (int i = 0; i < n; i++)
            {
                double e = rng.Gaussian(sigma), no = rng.Gaussian(sigma);
                if (e * e + no * no <= cep * cep) inside++;
            }
            Assert.AreEqual(0.5, inside / (double)n, 0.005);
        }

        [Test]
        public void DualAntennaHeadingSigma_IsSqrt2SigmaOverBaseline()
        {
            Assert.AreEqual(Math.Sqrt(2) * 0.01 / 1.0, GnssMath.DualAntennaHeadingSigma(0.01, 1.0), 1e-12);
            Assert.AreEqual(Math.Sqrt(2) * 0.02 / 0.5, GnssMath.DualAntennaHeadingSigma(0.02, 0.5), 1e-12);
        }

        // ---- Geodetic conversions ---------------------------------------------------------

        [Test]
        public void Ecef_KnownPoints()
        {
            Wgs84.GeodeticToEcef(0, 0, 0, out double x, out double y, out double z);
            Assert.AreEqual(Wgs84.A, x, 1e-6); Assert.AreEqual(0, y, 1e-6); Assert.AreEqual(0, z, 1e-6);
            Wgs84.GeodeticToEcef(90, 0, 0, out x, out y, out z);
            Assert.AreEqual(0, x, 1e-6); Assert.AreEqual(Wgs84.B, z, 1e-6);
        }

        [Test]
        public void Geodetic_RoundTrip_SubMillimetre()
        {
            double[,] datums = { { 51.4712, -112.7178, 680.0 }, { 0.0, 0.0, 0.0 }, { -33.9, 151.2, 50.0 }, { 89.5, 10.0, 100.0 }, { 45.5048, -73.5772, 30.0 } };
            var rng = new SensorRng(7);
            double worstEnu = 0, worstGeo = 0;
            for (int d = 0; d < datums.GetLength(0); d++)
            {
                var ltp = new LocalTangentPlane(datums[d, 0], datums[d, 1], datums[d, 2]);
                for (int i = 0; i < 2000; i++)
                {
                    double e = rng.Range(-5000, 5000), n = rng.Range(-5000, 5000), u = rng.Range(-500, 500);
                    ltp.EnuToGeodetic(e, n, u, out double lat, out double lon, out double h);
                    ltp.GeodeticToEnu(lat, lon, h, out double e2, out double n2, out double u2);
                    double err = Math.Sqrt((e - e2) * (e - e2) + (n - n2) * (n - n2) + (u - u2) * (u - u2));
                    worstEnu = Math.Max(worstEnu, err);

                    // Geodetic -> ECEF -> geodetic
                    Wgs84.GeodeticToEcef(lat, lon, h, out double x, out double y, out double z);
                    Wgs84.EcefToGeodetic(x, y, z, out double lat2, out double lon2, out double h2);
                    Wgs84.GeodeticToEcef(lat2, lon2, h2, out double x2, out double y2, out double z2);
                    worstGeo = Math.Max(worstGeo, Math.Sqrt((x - x2) * (x - x2) + (y - y2) * (y - y2) + (z - z2) * (z - z2)));
                }
            }
            Assert.Less(worstEnu, 1e-4, "ENU round trip error (m)");
            Assert.Less(worstGeo, 1e-4, "ECEF round trip error (m)");
        }

        [Test]
        public void Enu_AxesPointTheRightWay()
        {
            var ltp = new LocalTangentPlane(51.47, -112.7, 700);
            // 1 km north: latitude grows, longitude unchanged.
            ltp.EnuToGeodetic(0, 1000, 0, out double lat, out double lon, out _);
            Assert.Greater(lat, 51.47);
            Assert.AreEqual(-112.7, lon, 1e-9);
            Assert.AreEqual(1000.0 / 111250.0, lat - 51.47, 2e-4); // ~111.25 km per degree at 51.5 N
            // 1 km east: longitude grows.
            ltp.EnuToGeodetic(1000, 0, 0, out lat, out lon, out double h);
            Assert.Greater(lon, -112.7);
            Assert.Greater(h, 700.0); // the tangent plane rises above the ellipsoid
            Assert.AreEqual(700.0 + 1000.0 * 1000.0 / (2 * 6.38e6), h, 0.01);
        }

        // ---- Headings ---------------------------------------------------------------------

        [Test]
        public void EnuHeading_FromUnityAxes()
        {
            // Facing Unity +Z (north): right = +X, up = +Y.
            DQuat qN = EnuOrientation.FromUnityAxes(0, 0, 1, 1, 0, 0, 0, 1, 0);
            Assert.AreEqual(Math.PI / 2, qN.Yaw, 1e-12);
            Assert.AreEqual(0.0, HeadingMath.EnuYawToBearingDeg(qN.Yaw), 1e-9);
            Assert.AreEqual(0.0, qN.X, 1e-12); Assert.AreEqual(0.0, qN.Y, 1e-12);
            Assert.AreEqual(Math.Sin(Math.PI / 4), qN.Z, 1e-12); Assert.AreEqual(Math.Cos(Math.PI / 4), qN.W, 1e-12);

            // Facing +X (east): right = -Z.
            DQuat qE = EnuOrientation.FromUnityAxes(1, 0, 0, 0, 0, -1, 0, 1, 0);
            Assert.AreEqual(0.0, qE.Yaw, 1e-12);
            Assert.AreEqual(90.0, HeadingMath.EnuYawToBearingDeg(qE.Yaw), 1e-9);

            // Facing -X (west): right = +Z.
            DQuat qW = EnuOrientation.FromUnityAxes(-1, 0, 0, 0, 0, 1, 0, 1, 0);
            Assert.AreEqual(270.0, HeadingMath.EnuYawToBearingDeg(qW.Yaw), 1e-9);

            // Facing south-east.
            double s = Math.Sqrt(0.5);
            DQuat qSE = EnuOrientation.FromUnityAxes(s, 0, -s, -s, 0, -s, 0, 1, 0);
            Assert.AreEqual(135.0, HeadingMath.EnuYawToBearingDeg(qSE.Yaw), 1e-9);

            // Body x axis maps to the ENU forward direction.
            qN.Rotate(1, 0, 0, out double fx, out double fy, out double fz);
            Assert.AreEqual(0, fx, 1e-12); Assert.AreEqual(1, fy, 1e-12); Assert.AreEqual(0, fz, 1e-12);
        }

        [Test]
        public void EnuHeading_PitchedBodyKeepsUpAxis()
        {
            // Nose up 30 deg while facing north: body z (up) tilts toward south.
            double c = Math.Cos(Math.PI / 6), sn = Math.Sin(Math.PI / 6);
            DQuat q = EnuOrientation.FromUnityAxes(0, sn, c, 1, 0, 0, 0, c, -sn);
            q.Rotate(0, 0, 1, out double ux, out double uy, out double uz);
            Assert.AreEqual(0, ux, 1e-12); Assert.AreEqual(-sn, uy, 1e-12); Assert.AreEqual(c, uz, 1e-12);
            Assert.AreEqual(Math.PI / 2, q.Yaw, 1e-9);
        }

        [Test]
        public void BearingConversions_RoundTrip()
        {
            for (double b = 0; b < 360; b += 7.5)
            {
                double yaw = HeadingMath.BearingDegToEnuYaw(b);
                Assert.AreEqual(b, HeadingMath.EnuYawToBearingDeg(yaw), 1e-9);
            }
            Assert.AreEqual(90.0, HeadingMath.BearingDeg(1, 0), 1e-12);
            Assert.AreEqual(180.0, HeadingMath.BearingDeg(0, -1), 1e-12);
        }

        [Test]
        public void MeridianConvergence_SignAndSize()
        {
            var ltp = new LocalTangentPlane(51.47, -112.7, 700);
            Assert.AreEqual(0.0, ltp.NorthBearingAt(0, 0, 0), 1e-12);
            double beta = ltp.NorthBearingAt(5000, 0, 0);
            // East of the datum in the northern hemisphere, true north leans west (negative bearing).
            Assert.Less(beta, 0.0);
            double dLon = 5000.0 / (6.39e6 * Math.Cos(51.47 * Math.PI / 180));
            Assert.AreEqual(-dLon * Math.Sin(51.47 * Math.PI / 180), beta, 2e-5);
        }

        // ---- Stereo depth noise -----------------------------------------------------------

        [Test]
        public void DisparityNoise_GrowsWithDepthSquared()
        {
            double f = StereoDepthMath.FocalFromHfov(848, 87.0), B = 0.095, sub = 0.08;
            Assert.AreEqual(446.8, f, 0.5);
            var rng = new SensorRng(3);
            double[] zs = { 1.0, 2.0, 4.0 };
            double[] std = new double[zs.Length];
            for (int k = 0; k < zs.Length; k++)
            {
                double sum = 0, sum2 = 0; int n = 100000;
                for (int i = 0; i < n; i++)
                {
                    double z = StereoDepthMath.AddDisparityNoise(zs[k], f, B, sub, rng.Gaussian());
                    sum += z; sum2 += z * z;
                }
                double mean = sum / n;
                std[k] = Math.Sqrt(Math.Max(0, sum2 / n - mean * mean));
                Assert.AreEqual(StereoDepthMath.DepthRms(zs[k], f, B, sub), std[k], 0.05 * std[k] + 1e-5);
            }
            Assert.AreEqual(4.0, std[1] / std[0], 0.25);
            Assert.AreEqual(16.0, std[2] / std[0], 1.0);
            // Intel's "<2 % at 4 m" for the D455.
            Assert.Less(std[2] / 4.0, 0.02);
        }

        // ---- Gauss-Markov -----------------------------------------------------------------

        [Test]
        public void GaussMarkov_IsStationaryWithExpectedAutocorrelation()
        {
            foreach (double dt in new[] { 0.01, 0.1, 1.0 })
            {
                var rng = new SensorRng(11);
                double sigma = 2.0, tau = 5.0;
                var gm = new GaussMarkov();
                gm.InitStationary(rng, sigma);
                int n = 400000;
                double sum = 0, sum2 = 0, lag = 0, prev = gm.Value;
                for (int i = 0; i < n; i++)
                {
                    double v = gm.Step(rng, sigma, tau, dt);
                    sum += v; sum2 += v * v; lag += v * prev; prev = v;
                }
                double mean = sum / n;
                double var = sum2 / n - mean * mean;
                double rho = (lag / n - mean * mean) / var;
                // Effective sample count is ~ n * dt / (2 tau); tolerances sized for that.
                double neff = n * dt / (2 * tau);
                double tol = Math.Max(0.03, 4.0 / Math.Sqrt(neff));
                Assert.AreEqual(sigma * sigma, var, tol * sigma * sigma, $"variance at dt={dt}");
                Assert.AreEqual(Math.Exp(-dt / tau), rho, 0.02, $"lag-1 autocorrelation at dt={dt}");
            }
        }

        [Test]
        public void GaussMarkov_FromZeroConvergesToSigma()
        {
            // Many independent chains started at 0: the ensemble variance after t >> tau is sigma^2.
            var rng = new SensorRng(5);
            double sigma = 0.5, tau = 2.0, dt = 0.1;
            int chains = 20000, steps = 200; // t = 20 s = 10 tau
            double sum2 = 0;
            for (int c = 0; c < chains; c++)
            {
                var gm = new GaussMarkov();
                for (int s = 0; s < steps; s++) gm.Step(rng, sigma, tau, dt);
                sum2 += gm.Value * gm.Value;
            }
            Assert.AreEqual(sigma * sigma, sum2 / chains, 0.03 * sigma * sigma);
        }

        [Test]
        public void ImuWhiteNoise_ScalesWithSampleRate()
        {
            Assert.AreEqual(1e-3 * 10.0, ImuAxisError.WhiteSigma(1e-3, 0.01), 1e-15);
            var rng = new SensorRng(9);
            var axis = new ImuAxisError();
            axis.Init(rng, 0, 0);
            double sum2 = 0; int n = 100000;
            for (int i = 0; i < n; i++)
            {
                double v = axis.Sample(rng, 0.01, 1e-3, 0, 0, 100);
                sum2 += v * v;
            }
            Assert.AreEqual(1e-2, Math.Sqrt(sum2 / n), 2e-4);
        }

        // ---- RNG --------------------------------------------------------------------------

        [Test]
        public void Rng_IsDeterministicPerSeed()
        {
            var a = new SensorRng(SensorRng.Mix(1, 100));
            var b = new SensorRng(SensorRng.Mix(1, 100));
            var c = new SensorRng(SensorRng.Mix(1, 101));
            bool differs = false;
            for (int i = 0; i < 100; i++)
            {
                double x = a.Gaussian(), y = b.Gaussian(), z = c.Gaussian();
                Assert.AreEqual(x, y);
                if (x != z) differs = true;
            }
            Assert.IsTrue(differs);
            Assert.AreEqual(SensorRng.StableHash("ImuSensor|/imu/data"), SensorRng.StableHash("ImuSensor|/imu/data"));
        }

        [Test]
        public void Rng_GaussianMoments()
        {
            var r = new SensorRng(123);
            double sum = 0, sum2 = 0; int n = 200000;
            for (int i = 0; i < n; i++) { double g = r.Gaussian(); sum += g; sum2 += g * g; }
            Assert.AreEqual(0.0, sum / n, 0.01);
            Assert.AreEqual(1.0, sum2 / n, 0.01);
        }
    }
}
