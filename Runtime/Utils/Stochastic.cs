using UnityEngine;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Handles random number generation for sensor noise simulation.
    /// </summary>
    public static class Stochastic
    {
        /// <summary>
        /// Generates a standard normal distribution number (Mean = 0, StdDev = 1)
        /// using the Box-Muller transform.
        /// </summary>
        public static float GenerateGaussian()
        {
            float u1 = 1.0f - Random.value;
            float u2 = Random.value;
            return Mathf.Sqrt(-2.0f * Mathf.Log(u1)) * Mathf.Sin(2.0f * Mathf.PI * u2);
        }

        /// <summary>
        /// Generates a Vector3 where each component is independent Gaussian noise.
        /// </summary>
        public static Vector3 GenerateWhiteNoiseVector(float stdDev)
        {
            return new Vector3(
                GenerateGaussian() * stdDev,
                GenerateGaussian() * stdDev,
                GenerateGaussian() * stdDev
            );
        }
    }

    /// <summary>
    /// Models a First-Order Gauss-Markov process (Bounded Random Walk).
    /// Used for simulating sensor bias instability (like IMU drift) that naturally reverts toward zero.
    /// </summary>
    public class GaussMarkovVector
    {
        private float _coeffA; // Decay coefficient
        private float _coeffB; // Driving noise scale
        
        public Vector3 CurrentBias { get; private set; }

        public GaussMarkovVector(float correlationTime, float biasSigma, float dt)
        {
            RecalculateConstants(correlationTime, biasSigma, dt);
            CurrentBias = Vector3.zero;
        }

        public void RecalculateConstants(float correlationTime, float biasSigma, float dt)
        {
            float beta = 1f / Mathf.Max(correlationTime, 0.001f);
            _coeffA = Mathf.Exp(-beta * dt);
            _coeffB = biasSigma * Mathf.Sqrt(1f - Mathf.Exp(-2f * beta * dt));
        }

        public Vector3 Step()
        {
            Vector3 noise = Stochastic.GenerateWhiteNoiseVector(1.0f);
            
            CurrentBias = new Vector3(
                (CurrentBias.x * _coeffA) + (noise.x * _coeffB),
                (CurrentBias.y * _coeffA) + (noise.y * _coeffB),
                (CurrentBias.z * _coeffA) + (noise.z * _coeffB)
            );

            return CurrentBias;
        }

        public void Reset()
        {
            CurrentBias = Vector3.zero;
        }
    }
}
