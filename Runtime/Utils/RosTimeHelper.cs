using UnityEngine;
using builtin_interfaces.msg;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Zero-allocation helper for updating ROS timestamps.
    /// Uses Unity's Time.time to populate a builtin_interfaces/Time struct.
    /// </summary>
    public static class RosTimeHelper
    {
        /// <summary>
        /// Updates the timestamp fields of a builtin_interfaces/Time message in place.
        /// Does not allocate a new object. Uses Unity's Time.time.
        /// </summary>
        public static void UpdateStamp(builtin_interfaces.msg.Time stamp)
        {
            double unityTime = UnityEngine.Time.time;
            stamp.Sec = (int)unityTime;
            stamp.Nanosec = (uint)((unityTime - stamp.Sec) * 1e9);
        }

        /// <summary>
        /// Updates the timestamp fields of a builtin_interfaces/Time message in place
        /// using a specific provided time (e.g. from a delayed sensor buffer).
        /// </summary>
        public static void UpdateStamp(builtin_interfaces.msg.Time stamp, float timeSeconds)
        {
            stamp.Sec = (int)timeSeconds;
            stamp.Nanosec = (uint)((timeSeconds - stamp.Sec) * 1e9);
        }
        
        /// <summary>
        /// Creates a new timestamp. Use this only once during initialization to avoid GC allocation.
        /// </summary>
        public static builtin_interfaces.msg.Time CreateStamp()
        {
            return new builtin_interfaces.msg.Time();
        }
    }
}
