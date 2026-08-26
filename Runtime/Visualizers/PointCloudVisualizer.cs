using UnityEngine;
using Unity.Collections;
using Ros2UnitySensors.Sensors.Lidar;
using Ros2UnitySensors.Sensors.Lidar.Jobs;

namespace Ros2UnitySensors.Visualizers
{
    /// <summary>
    /// Visualize LiDAR point clouds in real-time.
    /// Use ComputeBuffer and Graphics.DrawProcedural for zero-allocation rendering.
    /// </summary>
    public class PointCloudVisualizer : SensorVisualizerBase<RaycastLidarSensor>
    {
        public enum PointCloudColorMode
        {
            Intensity = 0,
            Height = 1
        }

        [Header("Rendering")]
        [SerializeField, Tooltip("Material using the PointCloudBillboard shader.")]
        private Material _pointCloudMaterial;

        [Header("Color Mapping")]
        [SerializeField, Tooltip("Choose how to color the points.")]
        private PointCloudColorMode _colorMode = PointCloudColorMode.Height;

        [SerializeField, Tooltip("Max intensity for the color gradient (only used in Intensity mode).")]
        private float _maxIntensity = 50f;

        [SerializeField, Tooltip("Min height for the color gradient (only used in Height mode).")]
        private float _minHeight = 0f;

        [SerializeField, Tooltip("Max height for the color gradient (only used in Height mode).")]
        private float _maxHeight = 5f;

        [SerializeField, Tooltip("Physical size of each point in meters.")]
        private float _pointSize = 0.05f;

        private ComputeBuffer _computeBuffer;
        private int _pointCount = 0;
        private Bounds _bounds = new Bounds(Vector3.zero, new Vector3(10000, 10000, 10000)); // Large bounds to prevent frustum culling.

        private void Awake()
        {
            if (_pointCloudMaterial == null)
            {
                Shader shader = Shader.Find("Sensor/PointCloudBillboard");
                if (shader != null)
                {
                    _pointCloudMaterial = new Material(shader);
                }
                else
                {
                    Debug.LogWarning("[PointCloudVisualizer] PointCloudBillboard shader not found. Please assign the material manually.");
                }
            }
        }

        private void OnEnable()
        {
            if (_sensor != null)
            {
                _sensor.OnDataReady += HandleDataReady;
            }
        }

        private void OnDisable()
        {
            if (_sensor != null)
            {
                _sensor.OnDataReady -= HandleDataReady;
            }
            ReleaseBuffer();
        }

        private void HandleDataReady(NativeArray<PointXYZI_Raw> data)
        {
            if (!_showInGameView && !_showInSceneView) return;

            _pointCount = data.Length;

            if (_computeBuffer == null || _computeBuffer.count != _pointCount)
            {
                ReleaseBuffer();
                // 16 bytes per point (4 floats: x, y, z, intensity).
                _computeBuffer = new ComputeBuffer(_pointCount, 16);
                
                if (_pointCloudMaterial != null)
                {
                    _pointCloudMaterial.SetBuffer("_PointBuffer", _computeBuffer);
                }
            }

            // Upload the Burst array to the GPU.
            _computeBuffer.SetData(data);
        }

        private void ReleaseBuffer()
        {
            if (_computeBuffer != null)
            {
                _computeBuffer.Release();
                _computeBuffer = null;
            }
        }

        protected override void DrawVisualizer(bool isGizmo)
        {
            if (_computeBuffer == null || _pointCloudMaterial == null || _pointCount == 0) return;

            // Set the transform matrix so points move with the sensor.
            _pointCloudMaterial.SetMatrix("_SensorLocalToWorld", _sensor.transform.localToWorldMatrix);
            
            // Set Color Mode properties.
            _pointCloudMaterial.SetFloat("_ColorMode", (float)_colorMode);
            _pointCloudMaterial.SetFloat("_IntensityMax", _maxIntensity);
            _pointCloudMaterial.SetFloat("_HeightMin", _minHeight);
            _pointCloudMaterial.SetFloat("_HeightMax", _maxHeight);
            _pointCloudMaterial.SetFloat("_PointSize", _pointSize);

            // Draw procedural triangles (6 vertices per point).
            Graphics.DrawProcedural(_pointCloudMaterial, _bounds, MeshTopology.Triangles, _pointCount * 6, 1, 
                null, null, UnityEngine.Rendering.ShadowCastingMode.Off, false, gameObject.layer);
        }
    }
}
