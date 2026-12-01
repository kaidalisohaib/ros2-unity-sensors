using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Process-wide switches shared by every sensor.
    /// </summary>
    public static class SensorRuntime
    {
        /// <summary>Master switch for all sensor publishing (e.g. off while a scenario loads).</summary>
        public static bool PublishingEnabled = true;

        /// <summary>
        /// Only publish while the ROS-TCP-Connector is connected (default). Publishing while
        /// disconnected fills queues and replays a stale burst on reconnect.
        /// </summary>
        public static bool RequireConnection = true;

        /// <summary>
        /// Global camera switch. False skips every sensor camera render and readback
        /// (use it for -physics-only / -batchmode -nographics runs).
        /// </summary>
        public static bool CamerasEnabled = true;

        /// <summary>True when a sensor should hand a message to the connector now.</summary>
        public static bool CanPublish => PublishingEnabled && (!RequireConnection || ROSConnection.IsConnected);

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void ResetStatics()
        {
            PublishingEnabled = true;
            RequireConnection = true;
            CamerasEnabled = true;
            SimClock.ResetStatics();
            SensorRandom.ResetStatics();
            GeoReference.ResetStatics();
        }
    }
}
