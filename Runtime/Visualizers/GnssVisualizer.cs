using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the GNSS uncertainty boundary and the UTM origin.
    /// Draws a sphere flattened into a horizontal disk.
    /// </summary>
    public class GnssVisualizer : SensorVisualizerBase<GnssSensor>
    {
        [Header("GNSS Visualization")]
        [SerializeField] private Color _uncertaintyColor = new Color(0f, 1f, 0f, 0.3f);

        private static readonly Vector3[] _circlePoints;
        private const int _circleSegments = 16;

        static GnssVisualizer()
        {
            _circlePoints = new Vector3[_circleSegments + 1];
            for (int i = 0; i <= _circleSegments; i++)
            {
                float angle = (i / (float)_circleSegments) * Mathf.PI * 2f;
                _circlePoints[i] = new Vector3(Mathf.Cos(angle), 0, Mathf.Sin(angle));
            }
        }

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            Vector3 sensorPos = _sensor.transform.position;
            float radius = _sensor.PositionNoiseCEP;

            if (isGizmo)
            {
                // Draw the uncertainty disk (flat horizontal circle).
                Gizmos.color = _uncertaintyColor;
                Matrix4x4 oldMatrix = Gizmos.matrix;
                Gizmos.matrix = Matrix4x4.TRS(sensorPos, Quaternion.Euler(90, 0, 0), new Vector3(1, 1, 0.001f));
                Gizmos.DrawSphere(Vector3.zero, radius);
                Gizmos.matrix = oldMatrix;
                
                // Draw the UTM origin reference line.
                Gizmos.color = Color.magenta;
                Gizmos.DrawWireCube(Vector3.zero, Vector3.one * 0.5f);
                Gizmos.DrawLine(Vector3.zero, sensorPos);

                // Draw the actual noisy sampled point sent to ROS.
                Vector3 noisyPos = _sensor.LastSampledPosition;
                if (noisyPos != Vector3.zero)
                {
                    Gizmos.color = Color.yellow;
                    Gizmos.DrawSphere(noisyPos, 0.2f);
                    Gizmos.DrawLine(sensorPos, noisyPos);
                }
            }
            else
            {
                if (Application.isPlaying)
                {
                    // Draw a polygon to approximate the circular uncertainty boundary using cached unit points.
                    for (int i = 0; i < _circleSegments; i++)
                    {
                        Vector3 p1 = sensorPos + _circlePoints[i] * radius;
                        Vector3 p2 = sensorPos + _circlePoints[i + 1] * radius;

                        DrawThickLine(p1, p2, _uncertaintyColor, 0.04f);
                    }
                    
                    Vector3 noisyPos = _sensor.LastSampledPosition;
                    if (noisyPos != Vector3.zero)
                    {
                        DrawThickLine(sensorPos, noisyPos, Color.yellow, 0.02f);
                    }
                }
            }
        }
    }
}
