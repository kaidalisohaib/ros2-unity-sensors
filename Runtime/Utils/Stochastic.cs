using UnityEngine;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Generate random numbers for the sensor noise simulation.
    /// </summary>
    public static class Stochastic
    {
        /// <summary>
        /// Generate a standard normal distribution number.
        /// Use the Box-Muller transform to calculate the value.
        /// </summary>
        public static float GenerateGaussian()
        {
            float u1 = 1.0f - Random.value;
            float u2 = Random.value;
            return Mathf.Sqrt(-2.0f * Mathf.Log(u1)) * Mathf.Sin(2.0f * Mathf.PI * u2);
        }

        /// <summary>
        /// Generate a Vector3 with independent Gaussian noise components.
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
    /// Model a First-Order Gauss-Markov process.
    /// Simulate the sensor bias instability. The drift reverts toward zero.
    /// </summary>
    public class GaussMarkovVector
    {
        private float _coeffA; // Define the decay coefficient.
        private float _coeffB; // Define the driving noise scale.
        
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
