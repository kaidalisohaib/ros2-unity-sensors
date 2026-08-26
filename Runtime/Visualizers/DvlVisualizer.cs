using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the Doppler Velocity Log (DVL) sensor.
    /// Draws the acoustic Janus beams and the resulting velocity vector.
    /// </summary>
    public class DvlVisualizer : SensorVisualizerBase<DvlSensor>
    {
        [Header("DVL Visualization")]
        [SerializeField] private Color _beamColor = new Color(0f, 1f, 1f, 0.3f);
        [SerializeField] private Color _velocityColor = Color.cyan;
        [SerializeField] private float _velocityScale = 1.0f;
        
        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            Vector3 sensorPos = _sensor.transform.position;
            Quaternion sensorRot = _sensor.transform.rotation;

            Vector3 localVel = Application.isPlaying ? _sensor.LastMeasuredVelocity : Vector3.zero;
            Vector3 worldVel = sensorRot * localVel * _velocityScale;

            if (isGizmo)
            {
                Gizmos.color = _beamColor;
                
                // Draw 4 Janus beams (30 degrees from vertical down).
                float angle = 30f * Mathf.Deg2Rad;
                float dist = 2f; // Visual length of beams
                
                Vector3[] beamDirs = new Vector3[]
                {
                    new Vector3(Mathf.Sin(angle), -Mathf.Cos(angle), 0),
                    new Vector3(-Mathf.Sin(angle), -Mathf.Cos(angle), 0),
                    new Vector3(0, -Mathf.Cos(angle), Mathf.Sin(angle)),
                    new Vector3(0, -Mathf.Cos(angle), -Mathf.Sin(angle))
                };

                foreach (Vector3 localDir in beamDirs)
                {
                    Vector3 worldDir = sensorRot * localDir * dist;
                    Gizmos.DrawLine(sensorPos, sensorPos + worldDir);
                }

                if (Application.isPlaying && worldVel.sqrMagnitude > 0.001f)
                {
                    Gizmos.color = _velocityColor;
                    DrawGizmoArrow(sensorPos, worldVel);
                }
            }
            else
            {
                if (Application.isPlaying && worldVel.sqrMagnitude > 0.001f)
                {
                    // Draw a thick line with an arrowhead for the velocity
                    DrawThickLine(sensorPos, sensorPos + worldVel, _velocityColor, 0.04f);
                    
                    // Arrowhead
                    Vector3 endPos = sensorPos + worldVel;
                    Vector3 velDir = worldVel.normalized;
                    Vector3 right = Vector3.Cross(velDir, Vector3.up).normalized;
                    if (right.sqrMagnitude < 0.01f) right = Vector3.Cross(velDir, Vector3.right).normalized;
                    Vector3 up = Vector3.Cross(right, velDir).normalized;

                    float headSize = 0.2f;
                    Vector3 p1 = endPos - velDir * headSize + right * (headSize * 0.5f);
                    Vector3 p2 = endPos - velDir * headSize - right * (headSize * 0.5f);
                    Vector3 p3 = endPos - velDir * headSize + up * (headSize * 0.5f);
                    Vector3 p4 = endPos - velDir * headSize - up * (headSize * 0.5f);

                    DrawThickLine(p1, endPos, _velocityColor, 0.02f);
                    DrawThickLine(p2, endPos, _velocityColor, 0.02f);
                    DrawThickLine(p3, endPos, _velocityColor, 0.02f);
                    DrawThickLine(p4, endPos, _velocityColor, 0.02f);
                }
            }
        }

        private void DrawGizmoArrow(Vector3 pos, Vector3 direction)
        {
            Gizmos.DrawLine(pos, pos + direction);
            Vector3 right = Quaternion.LookRotation(direction) * Quaternion.Euler(0, 180 + 20, 0) * new Vector3(0, 0, 1);
            Vector3 left = Quaternion.LookRotation(direction) * Quaternion.Euler(0, 180 - 20, 0) * new Vector3(0, 0, 1);
            Gizmos.DrawLine(pos + direction, pos + direction + right * 0.2f);
            Gizmos.DrawLine(pos + direction, pos + direction + left * 0.2f);
        }
    }
}
