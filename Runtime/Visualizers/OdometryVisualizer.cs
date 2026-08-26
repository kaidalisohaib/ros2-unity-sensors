using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize the ground-truth trajectory of the vehicle.
    /// Uses a zero-allocation circular buffer and a LineRenderer.
    /// </summary>
    [RequireComponent(typeof(LineRenderer))]
    public class OdometryVisualizer : SensorVisualizerBase<OdometrySensor>
    {
        [Header("Trajectory Settings")]
        [SerializeField, Tooltip("Maximum number of points in the history ribbon.")]
        private int _maxPoints = 500;
        
        [SerializeField, Tooltip("Minimum distance required before adding a new point.")]
        private float _minDistanceDelta = 0.5f;
        
        [SerializeField, Tooltip("Color of the trajectory ribbon.")]
        private Color _ribbonColor = Color.green;
        
        [SerializeField, Tooltip("Width of the trajectory ribbon in meters.")]
        private float _ribbonWidth = 0.1f;

        [Header("Velocity Visualization (Twist)")]
        [SerializeField, Tooltip("Draw the linear and angular velocity vectors.")]
        private bool _showVelocity = true;
        
        [SerializeField] private float _velocityScale = 0.2f;
        [SerializeField] private Color _linearVelocityColor = Color.magenta;
        [SerializeField] private Color _angularVelocityColor = new Color(1f, 0.5f, 0f); // Orange
        [SerializeField, Tooltip("Thickness of the rendered arrows.")] private float _lineThickness = 0.03f;

        private LineRenderer _lineRenderer;
        private Vector3[] _positions;
        private int _currentIndex = 0;
        private int _pointCount = 0;

        private void Awake()
        {
        }

        private void Start()
        {
            _lineRenderer = GetComponent<LineRenderer>();
            _lineRenderer.useWorldSpace = true;
            _lineRenderer.startWidth = _ribbonWidth;
            _lineRenderer.endWidth = _ribbonWidth;
            
            // Set a basic unlit color material.
            Shader shader = Shader.Find("Sprites/Default");
            if (shader != null)
            {
                _lineRenderer.material = new Material(shader);
            }
            
            // Fade out the tail.
            _lineRenderer.startColor = _ribbonColor;
            _lineRenderer.endColor = new Color(_ribbonColor.r, _ribbonColor.g, _ribbonColor.b, 0f);

            _positions = new Vector3[_maxPoints];
        }

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_sensor == null) return;

            if (!isGizmo)
            {
                if (!Application.isPlaying) return;

                Vector3 currentPos = _sensor.transform.position;
                float sqrDelta = _minDistanceDelta * _minDistanceDelta;

                int lastIndex = (_currentIndex - 1 + _maxPoints) % _maxPoints;

                // Add a new point if we moved far enough.
                if (_pointCount == 0 || Vector3.SqrMagnitude(currentPos - _positions[lastIndex]) > sqrDelta)
                {
                    _positions[_currentIndex] = currentPos;
                    _currentIndex = (_currentIndex + 1) % _maxPoints;
                    if (_pointCount < _maxPoints) _pointCount++;

                    _lineRenderer.positionCount = _pointCount;
                    
                    // Iterate backwards so the newest point is at index 0 (startColor).
                    for (int i = 0; i < _pointCount; i++)
                    {
                        int arrayIndex = (_currentIndex - 1 - i + _maxPoints) % _maxPoints;
                        _lineRenderer.SetPosition(i, _positions[arrayIndex]);
                    }
                }
                
                _lineRenderer.enabled = _showInGameView || _showInSceneView;
            }

            // Draw Twist Velocities
            if (_showVelocity && Application.isPlaying)
            {
                Vector3 worldPos = _sensor.transform.position;
                Vector3 linearVel = _sensor.LastLinearVelocity;
                // Negate angular velocity for Right-Handed ROS representation
                Vector3 angularVel = -_sensor.LastAngularVelocity;

                Vector3 linearWorld = _sensor.transform.TransformDirection(linearVel);
                Vector3 angularWorld = _sensor.transform.TransformDirection(angularVel);

                if (isGizmo)
                {
                    if (linearVel.sqrMagnitude > 0.01f)
                    {
                        Gizmos.color = _linearVelocityColor;
                        Gizmos.DrawLine(worldPos, worldPos + linearWorld * _velocityScale);
                        Gizmos.DrawSphere(worldPos + linearWorld * _velocityScale, 0.05f);
                    }
                    if (angularVel.sqrMagnitude > 0.01f)
                    {
                        Gizmos.color = _angularVelocityColor;
                        Gizmos.DrawLine(worldPos, worldPos + angularWorld * _velocityScale);
                        Gizmos.DrawWireSphere(worldPos + angularWorld * _velocityScale, 0.05f);
                    }
                }
                else
                {
                    if (linearVel.sqrMagnitude > 0.01f)
                        DrawThickLine(worldPos, worldPos + linearWorld * _velocityScale, _linearVelocityColor, _lineThickness);
                    if (angularVel.sqrMagnitude > 0.01f)
                        DrawThickLine(worldPos, worldPos + angularWorld * _velocityScale, _angularVelocityColor, _lineThickness);
                }
            }
        }
    }
}
