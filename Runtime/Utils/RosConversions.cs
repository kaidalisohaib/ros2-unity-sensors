using UnityEngine;
using RosMessageTypes.Geometry;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Convert coordinates between the Unity frame and the ROS FLU frame.
    /// </summary>
    public static class RosConversions
    {
        /// <summary>
        /// Convert a Unity position to the ROS frame.
        /// </summary>
        public static void ToFluPosition(this Vector3 unityPos, Vector3Msg outMsg)
        {
            outMsg.x = unityPos.z;
            outMsg.y = -unityPos.x;
            outMsg.z = unityPos.y;
        }
        
        /// <summary>
        /// Convert a Unity point to the ROS frame.
        /// </summary>
        public static void ToFluPoint(this Vector3 unityPos, PointMsg outMsg)
        {
            outMsg.x = unityPos.z;
            outMsg.y = -unityPos.x;
            outMsg.z = unityPos.y;
        }

        /// <summary>
        /// Convert a Unity Quaternion to the ROS frame.
        /// </summary>
        public static void ToFluRotation(this Quaternion unityRot, QuaternionMsg outMsg)
        {
            outMsg.x = -unityRot.z;
            outMsg.y = unityRot.x;
            outMsg.z = -unityRot.y;
            outMsg.w = unityRot.w;
        }

        /// <summary>
        /// Convert a Unity angular velocity to the ROS frame.
        /// Apply the right-hand rule for the axis mapping.
        /// </summary>
        public static void ToFluAngularVelocity(this Vector3 unityAngVel, Vector3Msg outMsg)
        {
            outMsg.x = -unityAngVel.z;
            outMsg.y = unityAngVel.x;
            outMsg.z = -unityAngVel.y;
        }

        /// <summary>
        /// Allocate a 9-element array for the covariance matrix.
        /// Set the diagonal elements to the input variance.
        /// </summary>
        public static double[] CreateDiagonalCovariance(double variance)
        {
            double[] cov = new double[9];
            cov[0] = variance; // x
            cov[4] = variance; // y
            cov[8] = variance; // z
            return cov;
        }
    }
}
