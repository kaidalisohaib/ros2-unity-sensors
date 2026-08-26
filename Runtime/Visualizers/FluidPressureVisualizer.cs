using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the fluid pressure sensor relative to the fluid datum.
    /// Draws a dotted line from the sensor to the reference plane.
    /// </summary>
    public class FluidPressureVisualizer : SensorVisualizerBase<FluidPressureSensor>
    {
        [Header("Fluid Plane Visualization")]
        [SerializeField] private Color _lineColor = Color.blue;
        [SerializeField] private float _dashSize = 0.5f;

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            Vector3 sensorPos = _sensor.transform.position;
            float datumY = _sensor.ReferenceY; 

            Vector3 trueSurfacePos = new Vector3(sensorPos.x, datumY, sensorPos.z);

            // Calculate direction to the surface
            Vector3 dir = (trueSurfacePos - sensorPos).normalized;
            if (dir.sqrMagnitude < 0.001f) dir = Vector3.up; // Fallback

            // The noisy distance calculation
            float distance = Application.isPlaying ? Mathf.Abs(_sensor.LastMeasuredDepth) : Mathf.Abs(sensorPos.y - datumY);
            
            // The perceived sensor position jitters due to noise. The true surface never moves.
            Vector3 perceivedSensorPos = trueSurfacePos - dir * distance;

            if (isGizmo)
            {
                Gizmos.color = _lineColor;
                
                // Draw an elastic dashed line that stretches perfectly to fit the distance
                if (distance > 0.001f)
                {
                    int numDashes = Mathf.Max(1, Mathf.RoundToInt(distance / (_dashSize * 2f)));
                    float dynamicDashSize = distance / (numDashes * 2f);

                    for (int i = 0; i < numDashes; i++)
                    {
                        float d = i * dynamicDashSize * 2f;
                        Vector3 start = trueSurfacePos - dir * d;
                        Vector3 end = trueSurfacePos - dir * (d + dynamicDashSize);
                        Gizmos.DrawLine(start, end);
                    }
                }

                // Draw the surface disk at the true immovable surface.
                Gizmos.DrawWireSphere(trueSurfacePos, 0.5f);
                
                // Draw a small indicator at the noisy perceived sensor depth.
                Gizmos.DrawWireCube(perceivedSensorPos, Vector3.one * 0.1f);
            }
            else
            {
                // Game View rendering using Graphics.DrawMesh.
                if (Application.isPlaying)
                {
                    if (distance > 0.001f)
                    {
                        int numDashes = Mathf.Max(1, Mathf.RoundToInt(distance / (_dashSize * 2f)));
                        float dynamicDashSize = distance / (numDashes * 2f);

                        for (int i = 0; i < numDashes; i++)
                        {
                            float d = i * dynamicDashSize * 2f;
                            Vector3 start = trueSurfacePos - dir * d;
                            Vector3 end = trueSurfacePos - dir * (d + dynamicDashSize);
                            DrawThickLine(start, end, _lineColor, 0.02f);
                        }
                    }
                    
                    float s = 0.5f;
                    // Surface crosshair stays perfectly still
                    DrawThickLine(trueSurfacePos - Vector3.right * s, trueSurfacePos + Vector3.right * s, _lineColor, 0.04f);
                    DrawThickLine(trueSurfacePos - Vector3.forward * s, trueSurfacePos + Vector3.forward * s, _lineColor, 0.04f);
                    
                    // Small cube marker for the noisy perceived sensor depth
                    DrawThickLine(perceivedSensorPos - Vector3.right * 0.05f, perceivedSensorPos + Vector3.right * 0.05f, _lineColor, 0.02f);
                    DrawThickLine(perceivedSensorPos - Vector3.forward * 0.05f, perceivedSensorPos + Vector3.forward * 0.05f, _lineColor, 0.02f);
                }
            }
        }
    }
}
