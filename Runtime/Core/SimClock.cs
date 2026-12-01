using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Simulation time used by every sensor stamp and by /clock.
    /// It starts at 0 on each launch and is never persisted. It is advanced by
    /// <see cref="SimulationClock"/> once per physics step, right after the step,
    /// so a stamp always equals the time of the physics state it was sampled from
    /// and is never ahead of the last published /clock.
    /// Without a SimulationClock in the scene it falls back to Time.fixedTimeAsDouble.
    /// Time is kept as integer nanoseconds, so it does not drift.
    /// </summary>
    public static class SimClock
    {
        private static long s_nanos;
        private static bool s_driven;

        /// <summary>True when a SimulationClock (or the host via <see cref="AdvanceStep"/>) drives the time.</summary>
        public static bool IsDriven => s_driven;

        /// <summary>Current simulation time in nanoseconds.</summary>
        public static long Nanoseconds => s_driven ? s_nanos : (long)Math.Round(UnityEngine.Time.fixedTimeAsDouble * 1e9);

        /// <summary>Current simulation time in seconds.</summary>
        public static double Seconds => Nanoseconds * 1e-9;

        /// <summary>A new TimeMsg holding the current sim time (allocates; prefer <see cref="Stamp(TimeMsg)"/> in hot paths).</summary>
        public static TimeMsg Now
        {
            get
            {
                var t = new TimeMsg();
                Stamp(t);
                return t;
            }
        }

        /// <summary>Fill an existing TimeMsg with the current sim time (zero allocation).</summary>
        public static void Stamp(TimeMsg target) => ToTimeMsg(Nanoseconds, target);

        /// <summary>Fill a header's stamp with the current sim time (creates the stamp if null).</summary>
        public static void Stamp(HeaderMsg header)
        {
            if (header == null) return;
            if (header.stamp == null) header.stamp = new TimeMsg();
            ToTimeMsg(Nanoseconds, header.stamp);
        }

        /// <summary>Write nanoseconds into a TimeMsg (sec/nanosec), for ROS 1 or ROS 2 message layouts.</summary>
        public static void ToTimeMsg(long nanos, TimeMsg target)
        {
            if (target == null) return;
            if (nanos < 0) nanos = 0;
            long sec = nanos / 1000000000L;
#if ROS2
            target.sec = (int)sec;
#else
            target.sec = (uint)sec;
#endif
            target.nanosec = (uint)(nanos - sec * 1000000000L);
        }

        public static void CopyTime(TimeMsg from, TimeMsg to)
        {
            if (from == null || to == null) return;
            to.sec = from.sec;
            to.nanosec = from.nanosec;
        }

        public static long ToNanoseconds(TimeMsg t) => t == null ? 0 : (long)t.sec * 1000000000L + t.nanosec;

        /// <summary>
        /// Advance by one physics step. Called by <see cref="SimulationClock"/>; call it yourself
        /// only if you step physics manually (Physics.simulationMode = Script) and have no SimulationClock.
        /// </summary>
        public static void AdvanceStep(double dtSeconds)
        {
            s_driven = true;
            s_nanos += (long)Math.Round(dtSeconds * 1e9);
        }

        /// <summary>
        /// Set the time back to 0. Not called by anything in the package: the rover keeps /clock
        /// monotonic across scenario resets and only starts from 0 on launch.
        /// </summary>
        public static void Reset()
        {
            s_nanos = 0;
        }

        internal static void MarkDriven() => s_driven = true;

        internal static void ResetStatics()
        {
            s_nanos = 0;
            s_driven = false;
        }
    }
}
