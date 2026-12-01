using UnityEngine;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Unity-facing noise helpers. Sensors should use their own seeded stream (Rng in
    /// Ros2SensorBase); the parameterless methods use <see cref="SensorRandom.Shared"/>.
    /// </summary>
    public static class Stochastic
    {
        public static float GenerateGaussian() => (float)SensorRandom.Shared.Gaussian();

        public static Vector3 GenerateWhiteNoiseVector(float stdDev) => SensorRandom.Shared.GaussianVector3(stdDev);

        public static Vector3 GaussianVector3(this SensorRng rng, float stdDev)
        {
            if (stdDev == 0f) return Vector3.zero;
            return new Vector3((float)rng.Gaussian(stdDev), (float)rng.Gaussian(stdDev), (float)rng.Gaussian(stdDev));
        }

        public static float GaussianF(this SensorRng rng, float stdDev) => (float)rng.Gaussian(stdDev);
    }

    /// <summary>
    /// Three independent first-order Gauss-Markov processes (exact discretisation).
    /// Kept for the DVL and other legacy sensors; new code uses Numerics.GaussMarkov.
    /// </summary>
    public class GaussMarkovVector
    {
        private GaussMarkov _x, _y, _z;
        private float _tau, _sigma, _dt;

        public Vector3 CurrentBias => new Vector3((float)_x.Value, (float)_y.Value, (float)_z.Value);

        public GaussMarkovVector(float correlationTime, float biasSigma, float dt)
        {
            RecalculateConstants(correlationTime, biasSigma, dt);
        }

        public void RecalculateConstants(float correlationTime, float biasSigma, float dt)
        {
            _tau = Mathf.Max(correlationTime, 0.001f);
            _sigma = biasSigma;
            _dt = dt;
        }

        public Vector3 Step(SensorRng rng)
        {
            _x.Step(rng, _sigma, _tau, _dt);
            _y.Step(rng, _sigma, _tau, _dt);
            _z.Step(rng, _sigma, _tau, _dt);
            return CurrentBias;
        }

        public Vector3 Step() => Step(SensorRandom.Shared);

        public void Reset()
        {
            _x = default; _y = default; _z = default;
        }
    }
}
