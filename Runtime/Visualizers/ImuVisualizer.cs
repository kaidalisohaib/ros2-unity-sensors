using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the 3D kinematic vectors of the IMU.
    /// Draws proper acceleration and angular velocity arrows.
    /// </summary>
    public class ImuVisualizer : SensorVisualizerBase<ImuSensor>
    {
        [Header("IMU Visualization")]
        [SerializeField] private float _vectorScale = 0.1f;
        [SerializeField] private Color _accelColor = Color.yellow;
        [SerializeField] private Color _gyroColor = Color.cyan;
        [SerializeField, Tooltip("Thickness of the rendered arrows.")] private float _lineThickness = 0.03f;

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            Vector3 accel = Application.isPlaying ? _sensor.LastLinearAcceleration : new Vector3(0, 9.81f, 0);
            
            // Negate the Left-Handed Unity vector to visualize the Right-Handed ROS vector.
            Vector3 gyro = Application.isPlaying ? -_sensor.LastAngularVelocity : new Vector3(0, -0.5f, 0);

            Vector3 worldPos = _sensor.transform.position;
            Vector3 accelWorld = _sensor.transform.TransformDirection(accel);
            Vector3 gyroWorld = _sensor.transform.TransformDirection(gyro);

            if (isGizmo)
            {
                if (accel.sqrMagnitude > 0.01f)
                {
                    Gizmos.color = _accelColor;
                    Gizmos.DrawLine(worldPos, worldPos + accelWorld * _vectorScale);
                    Gizmos.DrawSphere(worldPos + accelWorld * _vectorScale, 0.05f);
                }

                if (gyro.sqrMagnitude > 0.01f)
                {
                    Gizmos.color = _gyroColor;
                    Gizmos.DrawLine(worldPos, worldPos + gyroWorld * _vectorScale);
                    Gizmos.DrawWireSphere(worldPos + gyroWorld * _vectorScale, 0.05f);
                }
            }
            else
            {
                // Real Game View rendering using Graphics.DrawMesh (Works without Gizmos enabled)
                if (accel.sqrMagnitude > 0.01f)
                    DrawThickLine(worldPos, worldPos + accelWorld * _vectorScale, _accelColor, _lineThickness);
                if (gyro.sqrMagnitude > 0.01f)
                    DrawThickLine(worldPos, worldPos + gyroWorld * _vectorScale, _gyroColor, _lineThickness);
            }
        }
    }
}
