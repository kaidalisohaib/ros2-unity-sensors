using System;

namespace Ros2UnitySensors.Numerics
{
    /// <summary>
    /// Small, fast, seedable random stream (SplitMix64) with a Gaussian sampler.
    /// Every sensor owns one stream, so runs are reproducible for a given
    /// <see cref="Ros2UnitySensors.Core.SensorRandom.GlobalSeed"/>.
    /// Pure C#: no UnityEngine dependency, safe to unit test outside Unity.
    /// Not thread-safe; use one stream per thread.
    /// </summary>
    public sealed class SensorRng
    {
        private ulong _state;
        private bool _hasSpare;
        private double _spare;

        public SensorRng(ulong seed)
        {
            Reseed(seed);
        }

        /// <summary>The seed this stream was last (re)started from.</summary>
        public ulong Seed { get; private set; }

        public void Reseed(ulong seed)
        {
            Seed = seed;
            _state = seed;
            _hasSpare = false;
            _spare = 0;
        }

        /// <summary>Next 64 uniformly distributed bits.</summary>
        public ulong NextULong()
        {
            ulong z = (_state += 0x9E3779B97F4A7C15UL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        public uint NextUInt() => (uint)(NextULong() >> 32);

        /// <summary>Uniform in [0, 1).</summary>
        public double NextDouble() => (NextULong() >> 11) * (1.0 / 9007199254740992.0);

        /// <summary>Uniform in [0, 1).</summary>
        public float NextFloat() => (float)NextDouble();

        /// <summary>Uniform in [min, max).</summary>
        public double Range(double min, double max) => min + (max - min) * NextDouble();

        /// <summary>True with probability p.</summary>
        public bool Chance(double p) => NextDouble() < p;

        /// <summary>Standard normal sample (Marsaglia polar method).</summary>
        public double Gaussian()
        {
            if (_hasSpare)
            {
                _hasSpare = false;
                return _spare;
            }

            double u, v, s;
            do
            {
                u = 2.0 * NextDouble() - 1.0;
                v = 2.0 * NextDouble() - 1.0;
                s = u * u + v * v;
            } while (s >= 1.0 || s == 0.0);

            double m = Math.Sqrt(-2.0 * Math.Log(s) / s);
            _spare = v * m;
            _hasSpare = true;
            return u * m;
        }

        /// <summary>Normal sample with the given standard deviation.</summary>
        public double Gaussian(double sigma) => sigma == 0.0 ? 0.0 : Gaussian() * sigma;

        /// <summary>
        /// Mix two 64-bit values into a well distributed seed (SplitMix64 finaliser).
        /// Used to derive per-sensor streams from the global seed.
        /// </summary>
        public static ulong Mix(ulong a, ulong b)
        {
            ulong z = a * 0x9E3779B97F4A7C15UL ^ (b + 0x632BE59BD9B4E019UL + (a << 6) + (a >> 2));
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        /// <summary>Stable 32-bit FNV-1a hash of a string (same value on every run and platform).</summary>
        public static int StableHash(string s)
        {
            unchecked
            {
                uint h = 2166136261u;
                if (s != null)
                {
                    for (int i = 0; i < s.Length; i++)
                    {
                        h ^= s[i];
                        h *= 16777619u;
                    }
                }
                return (int)h;
            }
        }
    }
}
