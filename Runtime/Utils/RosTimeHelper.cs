using System;
using RosMessageTypes.BuiltinInterfaces;

namespace Ros2UnitySensors.Utils
{
    public static class RosTimeHelper
    {
        /// <summary>
        /// Update the ROS timestamp with the simulation time.
        /// </summary>
        public static void UpdateStamp(TimeMsg stamp)
        {
            double simTime = UnityEngine.Time.timeAsDouble;
            
            // Set the seconds. This matches the ROS-TCP-Connector type definition.
#if !ROS2
            stamp.sec = (uint)Math.Floor(simTime);
#else
            stamp.sec = (int)Math.Floor(simTime);
#endif
            
            // Calculate the nanosecond remainder. This prevents precision loss.
            double fractional = simTime - Math.Floor(simTime);
            stamp.nanosec = (uint)(fractional * 1e9);
        }

        public static void UpdateStamp(RosMessageTypes.Std.HeaderMsg header)
        {
            if (header.stamp == null)
            {
                header.stamp = new TimeMsg();
            }
            UpdateStamp(header.stamp);
        }
    }
}
