using ROS2;
using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Factory for common Quality of Service (QoS) profiles used in robotics.
    /// </summary>
    public static class QosPresets
    {
        /// <summary>
        /// Sensor Data Profile: Best effort, volatile, small queue size.
        /// Ideal for high-bandwidth sensors (cameras, lidars) where dropping old frames is better than latency.
        /// </summary>
        public static QualityOfServiceProfile GetSensorDataQos()
        {
            var qos = new QualityOfServiceProfile();
            qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 5);
            qos.SetReliability(ReliabilityPolicy.QOS_POLICY_RELIABILITY_BEST_EFFORT);
            qos.SetDurability(DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE);
            return qos;
        }

        /// <summary>
        /// Reliable Profile: Reliable, volatile, moderate queue size.
        /// Ideal for critical data (odometry, IMU, command velocities) where every message must arrive.
        /// </summary>
        public static QualityOfServiceProfile GetReliableQos()
        {
            var qos = new QualityOfServiceProfile();
            qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 10);
            qos.SetReliability(ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE);
            qos.SetDurability(DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE);
            return qos;
        }

        /// <summary>
        /// TF Profile: Reliable, Transient Local, large queue size.
        /// Ideal for static transforms or /tf_static.
        /// </summary>
        public static QualityOfServiceProfile GetTfStaticQos()
        {
            var qos = new QualityOfServiceProfile();
            qos.SetHistory(HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 1);
            qos.SetReliability(ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE);
            qos.SetDurability(DurabilityPolicy.QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
            return qos;
        }
    }
}
