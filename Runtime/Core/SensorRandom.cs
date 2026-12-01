using System;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Global seed for every sensor's noise. Each sensor draws from its own stream,
    /// derived from (GlobalSeed, sensorId), so adding or removing one sensor does not
    /// change the noise of the others, and a run is reproducible for a given seed.
    /// Setting <see cref="GlobalSeed"/> (even to the same value) restarts every stream
    /// and raises <see cref="Reseeded"/>; sensors subscribe and reset their noise state.
    /// </summary>
    public static class SensorRandom
    {
        private static int s_globalSeed = 1;
        private static SensorRng s_shared;

        /// <summary>Raised after <see cref="GlobalSeed"/> is set. Sensors re-create their streams.</summary>
        public static event Action Reseeded;

        public static int GlobalSeed
        {
            get => s_globalSeed;
            set
            {
                s_globalSeed = value;
                s_shared = null;
                Reseeded?.Invoke();
            }
        }

        /// <summary>A new stream for a sensor id (use <see cref="StableId"/> for a run-stable id).</summary>
        public static SensorRng CreateStream(int sensorId) => new SensorRng(DeriveSeed(s_globalSeed, sensorId));

        public static ulong DeriveSeed(int globalSeed, int sensorId) => SensorRng.Mix((ulong)(uint)globalSeed, (ulong)(uint)sensorId);

        /// <summary>Stable id from a string key, e.g. "ImuSensor|/imu/data". Same on every run.</summary>
        public static int StableId(string key) => SensorRng.StableHash(key);

        /// <summary>A shared stream for code that has no sensor of its own (order dependent).</summary>
        public static SensorRng Shared => s_shared ??= CreateStream(0x5EED);

        /// <summary>Back to the default seed without raising events (domain-reload-off support).</summary>
        internal static void ResetStatics()
        {
            s_globalSeed = 1;
            s_shared = null;
            Reseeded = null;
        }
    }
}
