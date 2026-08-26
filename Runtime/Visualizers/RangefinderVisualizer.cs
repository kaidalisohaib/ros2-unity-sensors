using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the rangefinder beam and collision point.
    /// Draws a frustum cone to represent the field of view.
    /// </summary>
    public class RangefinderVisualizer : SensorVisualizerBase<RangefinderSensor>
    {
        [Header("Rangefinder Visualization")]
        [SerializeField] private Color _coneColor = new Color(1f, 1f, 0f, 0.5f);
        [SerializeField] private Color _hitColor = Color.red;

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            Vector3 origin = _sensor.transform.position;
            Vector3 localDir = Vector3.down;
            switch (_sensor.Direction)
            {
                case RangeDirection.Forward: localDir = Vector3.forward; break;
                case RangeDirection.Upward: localDir = Vector3.up; break;
                case RangeDirection.Downward: default: localDir = Vector3.down; break;
            }

            Vector3 worldDir = _sensor.transform.rotation * localDir;

            if (isGizmo)
            {
                Matrix4x4 oldMatrix = Gizmos.matrix;
                Gizmos.matrix = Matrix4x4.TRS(origin, Quaternion.LookRotation(worldDir), Vector3.one);
                
                Gizmos.color = _coneColor;
                
                // Draw field of view frustum.
                Gizmos.DrawFrustum(Vector3.zero, _sensor.FieldOfView, _sensor.MaxRange, _sensor.MinRange, 1.0f);
                
                Gizmos.matrix = oldMatrix;

                if (Application.isPlaying)
                {
                    // Draw the hit disc.
                    Gizmos.color = _hitColor;
                    Vector3 hitPos = origin + worldDir * _sensor.LastMeasuredRange;
                    float halfFov = _sensor.FieldOfView * 0.5f * Mathf.Deg2Rad;
                    float hitRadius = _sensor.LastMeasuredRange * Mathf.Tan(halfFov);
                    Gizmos.DrawWireSphere(hitPos, Mathf.Max(0.05f, hitRadius));
                }
            }
            else
            {
                // Game view overlay using Graphics.DrawMesh so it appears without Gizmos toggle.
                if (Application.isPlaying)
                {
                    Vector3 hitPos = origin + worldDir * _sensor.LastMeasuredRange;
                    DrawThickLine(origin, hitPos, _coneColor, 0.02f);
                    
                    // Simple crosshair at hit point using thick lines.
                    float halfFov = _sensor.FieldOfView * 0.5f * Mathf.Deg2Rad;
                    float hitRadius = _sensor.LastMeasuredRange * Mathf.Tan(halfFov);
                    float crossSize = Mathf.Max(0.05f, hitRadius);

                    // Calculate two orthogonal vectors to the beam direction.
                    Vector3 ortho1 = Vector3.Cross(worldDir, Vector3.up);
                    if (ortho1.sqrMagnitude < 0.01f) ortho1 = Vector3.Cross(worldDir, Vector3.right);
                    ortho1.Normalize();
                    Vector3 ortho2 = Vector3.Cross(worldDir, ortho1).normalized;

                    DrawThickLine(hitPos - ortho1 * crossSize, hitPos + ortho1 * crossSize, _hitColor, 0.04f);
                    DrawThickLine(hitPos - ortho2 * crossSize, hitPos + ortho2 * crossSize, _hitColor, 0.04f);
                }
            }
        }
    }
}
