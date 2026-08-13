using UnityEngine;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Utility methods for converting coordinates between Unity (Left-Handed, Y-Up) 
    /// and ROS 2 (Right-Handed FLU: Forward-Left-Up).
    /// </summary>
    public static class RosConversions
    {
        /// <summary>
        /// Converts a Unity position (X:Right, Y:Up, Z:Forward) to ROS FLU (X:Forward, Y:Left, Z:Up).
        /// Equation: X_ros = Z_unity, Y_ros = -X_unity, Z_ros = Y_unity
        /// </summary>
        public static geometry_msgs.msg.Vector3 ToFluPosition(this Vector3 unityPos)
        {
            return new geometry_msgs.msg.Vector3
            {
                X = unityPos.z,
                Y = -unityPos.x,
                Z = unityPos.y
            };
        }
        
        /// <summary>
        /// Converts a Unity point (X:Right, Y:Up, Z:Forward) to ROS FLU (X:Forward, Y:Left, Z:Up).
        /// </summary>
        public static geometry_msgs.msg.Point ToFluPoint(this Vector3 unityPos)
        {
            return new geometry_msgs.msg.Point
            {
                X = unityPos.z,
                Y = -unityPos.x,
                Z = unityPos.y
            };
        }

        /// <summary>
        /// Converts a Unity Quaternion to a ROS FLU Quaternion.
        /// Equation: X_ros = -Z_unity, Y_ros = X_unity, Z_ros = -Y_unity, W_ros = W_unity
        /// </summary>
        public static geometry_msgs.msg.Quaternion ToFluRotation(this Quaternion unityRot)
        {
            return new geometry_msgs.msg.Quaternion
            {
                X = -unityRot.z,
                Y = unityRot.x,
                Z = -unityRot.y,
                W = unityRot.w
            };
        }

        /// <summary>
        /// Converts a Unity angular velocity (pseudovector) to ROS FLU angular velocity.
        /// Due to the right-hand rule, the axis mapping has sign changes compared to position.
        /// Equation: X_ros = -Z_unity, Y_ros = X_unity, Z_ros = -Y_unity
        /// </summary>
        public static geometry_msgs.msg.Vector3 ToFluAngularVelocity(this Vector3 unityAngVel)
        {
            return new geometry_msgs.msg.Vector3
            {
                X = -unityAngVel.z, // Roll: FLU X = Forward. Hand rule flipped = negate Z
                Y = unityAngVel.x,  // Pitch: FLU Y = Left. Hand rule flip + axis flip = cancels out
                Z = -unityAngVel.y  // Yaw: FLU Z = Up. Hand rule flipped = negate Y
            };
        }

        /// <summary>
        /// Allocates a 9-element array for covariance matrices.
        /// Diagonal elements are set to the provided variance.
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
