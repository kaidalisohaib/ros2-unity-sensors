using UnityEngine;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Provide a base class for all sensor visualizers.
    /// Separate the rendering logic from the physical sensor logic.
    /// Provide toggles for Gizmo (Scene View) and Runtime (Game View) rendering.
    /// </summary>
    public abstract class SensorVisualizerBase<TSensor> : MonoBehaviour where TSensor : Ros2SensorBase
    {
        [Header("Visualizer Settings")]
        [SerializeField, Tooltip("The sensor component to visualize. Drag and drop the sensor here.")]
        protected TSensor _sensor;

        [SerializeField, Tooltip("Draw the visualizer in the Scene view using Unity Gizmos.")]
        protected bool _showInSceneView = true;

        [SerializeField, Tooltip("Draw the visualizer in the Game view during runtime.")]
        protected bool _showInGameView = false;

        [SerializeField, Tooltip("Draw the FLU (Forward-Left-Up) axes to show ROS orientation.")]
        protected bool _showFluAxes = true;

        [SerializeField, Tooltip("Length of the FLU axes lines in meters.")]
        protected float _fluAxisLength = 0.5f;

        protected static Mesh _primitiveCubeMesh;
        protected static Material _primitiveLineMaterial;
        protected MaterialPropertyBlock _primitivePropBlock;

        protected virtual void Reset()
        {
            // Attempt to auto-assign the sensor if it is on the same GameObject.
            _sensor = GetComponent<TSensor>();
        }

        protected virtual void OnDrawGizmos()
        {
            if (_sensor != null && _showFluAxes)
            {
                DrawFluAxes(true);
            }

            if (!_showInSceneView || _sensor == null) return;
            DrawVisualizer(isGizmo: true);
        }

        protected virtual void Update()
        {
            if (_sensor != null && _showFluAxes && _showInGameView)
            {
                DrawFluAxes(false);
            }

            if (!_showInGameView || _sensor == null) return;
            DrawVisualizer(isGizmo: false);
        }

        private void DrawFluAxes(bool isGizmo)
        {
            Vector3 origin = _sensor.transform.position;
            
            // ROS X = Forward (Unity Z) -> Red
            Vector3 rosX = _sensor.transform.forward;
            // ROS Y = Left (Unity -X) -> Green
            Vector3 rosY = -_sensor.transform.right;
            // ROS Z = Up (Unity Y) -> Blue
            Vector3 rosZ = _sensor.transform.up;

            if (isGizmo)
            {
                float thickness = 0.02f;
                Matrix4x4 oldMatrix = Gizmos.matrix;

                // X Axis (Red)
                Gizmos.color = Color.red;
                Gizmos.matrix = Matrix4x4.TRS(origin + rosX * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosX, rosZ), new Vector3(thickness, thickness, _fluAxisLength));
                Gizmos.DrawCube(Vector3.zero, Vector3.one);

                // Y Axis (Green)
                Gizmos.color = Color.green;
                Gizmos.matrix = Matrix4x4.TRS(origin + rosY * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosY, rosZ), new Vector3(thickness, thickness, _fluAxisLength));
                Gizmos.DrawCube(Vector3.zero, Vector3.one);

                // Z Axis (Blue)
                Gizmos.color = Color.blue;
                Gizmos.matrix = Matrix4x4.TRS(origin + rosZ * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosZ, rosX), new Vector3(thickness, thickness, _fluAxisLength));
                Gizmos.DrawCube(Vector3.zero, Vector3.one);

                Gizmos.matrix = oldMatrix;
            }
            else if (Application.isPlaying)
            {
                EnsurePrimitiveResources();
                if (_primitiveCubeMesh == null || _primitiveLineMaterial == null) return;

                float thickness = 0.02f;

                // X Axis (Red)
                Matrix4x4 matX = Matrix4x4.TRS(origin + rosX * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosX, rosZ), new Vector3(thickness, thickness, _fluAxisLength));
                _primitivePropBlock.SetColor("_Color", Color.red);
                Graphics.DrawMesh(_primitiveCubeMesh, matX, _primitiveLineMaterial, gameObject.layer, null, 0, _primitivePropBlock, false, false, false);

                // Y Axis (Green)
                Matrix4x4 matY = Matrix4x4.TRS(origin + rosY * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosY, rosZ), new Vector3(thickness, thickness, _fluAxisLength));
                _primitivePropBlock.SetColor("_Color", Color.green);
                Graphics.DrawMesh(_primitiveCubeMesh, matY, _primitiveLineMaterial, gameObject.layer, null, 0, _primitivePropBlock, false, false, false);

                // Z Axis (Blue)
                Matrix4x4 matZ = Matrix4x4.TRS(origin + rosZ * (_fluAxisLength * 0.5f), Quaternion.LookRotation(rosZ, rosX), new Vector3(thickness, thickness, _fluAxisLength));
                _primitivePropBlock.SetColor("_Color", Color.blue);
                Graphics.DrawMesh(_primitiveCubeMesh, matZ, _primitiveLineMaterial, gameObject.layer, null, 0, _primitivePropBlock, false, false, false);
            }
        }

        protected void EnsurePrimitiveResources()
        {
            if (_primitiveCubeMesh == null)
            {
                GameObject temp = GameObject.CreatePrimitive(PrimitiveType.Cube);
                _primitiveCubeMesh = temp.GetComponent<MeshFilter>().sharedMesh;
                Destroy(temp);
            }

            if (_primitiveLineMaterial == null)
            {
                Shader shader = Shader.Find("Sprites/Default");
                if (shader != null)
                {
                    _primitiveLineMaterial = new Material(shader);
                }
            }

            if (_primitivePropBlock == null)
            {
                _primitivePropBlock = new MaterialPropertyBlock();
            }
        }

        protected void DrawThickLine(Vector3 start, Vector3 end, Color color, float thickness)
        {
            EnsurePrimitiveResources();
            if (_primitiveCubeMesh == null || _primitiveLineMaterial == null) return;

            Vector3 direction = end - start;
            float length = direction.magnitude;
            if (length < 0.001f) return;

            Vector3 center = start + direction * 0.5f;
            Quaternion rotation = Quaternion.LookRotation(direction);
            
            Vector3 scale = new Vector3(thickness, thickness, length);
            Matrix4x4 matrix = Matrix4x4.TRS(center, rotation, scale);
            
            _primitivePropBlock.SetColor("_Color", color);
            Graphics.DrawMesh(_primitiveCubeMesh, matrix, _primitiveLineMaterial, gameObject.layer, null, 0, _primitivePropBlock, false, false, false);
        }

        /// <summary>
        /// Execute the rendering commands.
        /// </summary>
        /// <param name="isGizmo">True if drawing from OnDrawGizmos, false if drawing from Update.</param>
        protected abstract void DrawVisualizer(bool isGizmo);
    }
}
