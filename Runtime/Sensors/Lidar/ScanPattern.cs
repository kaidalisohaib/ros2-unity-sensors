using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace Ros2UnitySensors.Sensors.Lidar
{
    /// <summary>
    /// Define the LiDAR scan pattern.
    /// The Burst jobs use this ScriptableObject to generate raycasts.
    /// </summary>
    [CreateAssetMenu(fileName = "NewScanPattern", menuName = "ROS2 Sensors/Lidar Scan Pattern")]
    public class ScanPattern : ScriptableObject
    {
        [Tooltip("Set the number of vertical channels.")]
        public int channels = 16;
        
        [Tooltip("Set the number of horizontal points per scan.")]
        public int pointsPerScan = 1800;
        
        [Tooltip("Set the upper vertical angle in degrees.")]
        public float verticalAngleUpper = 15f;
        
        [Tooltip("Set the lower vertical angle in degrees.")]
        public float verticalAngleLower = -15f;
        
        [Tooltip("Set the horizontal field of view in degrees.")]
        public float horizontalFov = 360f;

        [HideInInspector]
        public Vector3[] localDirections;

        public int TotalPoints => localDirections != null ? localDirections.Length : 0;

        /// <summary>
        /// Generate a spinning LiDAR pattern.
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

                    // Convert the spherical direction to a Cartesian direction.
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
