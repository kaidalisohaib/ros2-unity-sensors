using System;

namespace Ros2UnitySensors.Numerics
{
    /// <summary>
    /// First-order Gauss-Markov process with exact discretisation:
    /// x[k+1] = a x[k] + sigma sqrt(1 - a^2) w,  a = exp(-dt / tau).
    /// The stationary standard deviation is <c>sigma</c> for any dt, which is
    /// what makes it safe to change the sample rate at runtime.
    /// tau &lt;= 0 degenerates to white noise with std sigma.
    /// </summary>
    [Serializable]
    public struct GaussMarkov
    {
        public double Value;

        public static double Decay(double dt, double tau)
        {
            if (tau <= 0.0) return 0.0;
            if (double.IsPositiveInfinity(tau)) return 1.0;
            return Math.Exp(-dt / tau);
        }

        public double Step(SensorRng rng, double sigma, double tau, double dt)
        {
            double a = Decay(dt, tau);
            double q = sigma * Math.Sqrt(Math.Max(0.0, 1.0 - a * a));
            Value = a * Value + q * rng.Gaussian();
            return Value;
        }

        /// <summary>Start from a draw of the stationary distribution (no warm-up transient).</summary>
        public void InitStationary(SensorRng rng, double sigma)
        {
            Value = rng.Gaussian(sigma);
        }

        /// <summary>Rescale the current state when the stationary sigma changes (keeps it stationary).</summary>
        public void Rescale(double oldSigma, double newSigma)
        {
            Value = oldSigma > 1e-15 ? Value * (newSigma / oldSigma) : 0.0;
        }
    }

    /// <summary>
    /// Random walk: x[k+1] = x[k] + K sqrt(dt) w. With K the Allan "random walk"
    /// coefficient (rate random walk for a gyro bias, in rad/s^2/sqrt(Hz)).
    /// </summary>
    [Serializable]
    public struct RandomWalk
    {
        public double Value;

        public double Step(SensorRng rng, double k, double dt)
        {
            if (k > 0.0) Value += k * Math.Sqrt(dt) * rng.Gaussian();
            return Value;
        }
    }

    /// <summary>
    /// One axis of an Allan-variance IMU error model:
    /// output = truth + turnOnBias + biasInstability(GM) + biasRandomWalk + white.
    /// </summary>
    [Serializable]
    public struct ImuAxisError
    {
        public double TurnOnBias;
        public GaussMarkov Instability;
        public RandomWalk Walk;

        public void Init(SensorRng rng, double turnOnSigma, double instabilitySigma)
        {
            TurnOnBias = rng.Gaussian(turnOnSigma);
            Instability = default;
            Instability.InitStationary(rng, instabilitySigma);
            Walk = default;
        }

        /// <summary>Total bias (no white noise).</summary>
        public double Bias => TurnOnBias + Instability.Value + Walk.Value;

        /// <summary>
        /// Advance the bias states by dt and return bias + white noise for one sample.
        /// </summary>
        /// <param name="noiseDensity">White noise density N (unit/sqrt(Hz)); per-sample sigma = N / sqrt(dt).</param>
        /// <param name="randomWalk">Bias random walk K (unit*sqrt(Hz)).</param>
        /// <param name="instabilitySigma">Gauss-Markov stationary sigma (unit).</param>
        /// <param name="instabilityTau">Gauss-Markov correlation time (s).</param>
        public double Sample(SensorRng rng, double dt, double noiseDensity, double randomWalk,
                             double instabilitySigma, double instabilityTau)
        {
            Instability.Step(rng, instabilitySigma, instabilityTau, dt);
            Walk.Step(rng, randomWalk, dt);
            double white = rng.Gaussian(WhiteSigma(noiseDensity, dt));
            return Bias + white;
        }

        /// <summary>Per-sample white-noise sigma for a noise density and sample period.</summary>
        public static double WhiteSigma(double noiseDensity, double dt)
        {
            return dt > 0.0 ? noiseDensity / Math.Sqrt(dt) : 0.0;
        }
    }
}
