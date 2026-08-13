using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace Ros2UnitySensors.Sensors.Lidar
{
    /// <summary>
    /// ScriptableObject defining a LiDAR scan pattern (local beam directions).
    /// Used by Burst jobs to generate raycasts.
    /// </summary>
    [CreateAssetMenu(fileName = "NewScanPattern", menuName = "ROS2 Sensors/Lidar Scan Pattern")]
    public class ScanPattern : ScriptableObject
    {
        [Tooltip("Number of vertical channels (lasers)")]
        public int channels = 16;
        
        [Tooltip("Number of horizontal points per 360 degree scan")]
        public int pointsPerScan = 1800;
        
        [Tooltip("Upper vertical angle (degrees)")]
        public float verticalAngleUpper = 15f;
        
        [Tooltip("Lower vertical angle (degrees)")]
        public float verticalAngleLower = -15f;
        
        [Tooltip("Horizontal field of view (degrees)")]
        public float horizontalFov = 360f;

        [HideInInspector]
        public Vector3[] localDirections;

        public int TotalPoints => localDirections != null ? localDirections.Length : 0;

        /// <summary>
        /// Generates a standard spinning LiDAR pattern (like a Velodyne VLP-16).
        /// Can be extended for solid-state (Livox) patterns.
        /// </summary>
        public void GeneratePattern()
        {
            localDirections = new Vector3[channels * pointsPerScan];

            float vAngleStep = channels > 1 ? (verticalAngleUpper - verticalAngleLower) / (channels - 1) : 0;
            float hAngleStep = horizontalFov / pointsPerScan;

            int index = 0;
            for (int h = 0; h < pointsPerScan; h++)
            {
                float hAngle = h * hAngleStep;
                for (int v = 0; v < channels; v++)
                {
                    float vAngle = verticalAngleLower + v * vAngleStep;

                    // Convert spherical to Cartesian direction (Z is forward)
                    Quaternion rotation = Quaternion.Euler(-vAngle, hAngle, 0);
                    localDirections[index++] = rotation * Vector3.forward;
                }
            }
        }

        private void OnValidate()
        {
            if (localDirections == null || localDirections.Length != channels * pointsPerScan)
            {
                GeneratePattern();
            }
        }
    }
}
