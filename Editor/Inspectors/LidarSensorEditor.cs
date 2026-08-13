using UnityEditor;
using UnityEngine;
using Ros2UnitySensors.Sensors.Lidar;

namespace Ros2UnitySensors.Editor.Inspectors
{
    [CustomEditor(typeof(RaycastLidarSensor))]
    public class LidarSensorEditor : UnityEditor.Editor
    {
        public override void OnInspectorGUI()
        {
            serializedObject.Update();

            EditorGUILayout.LabelField("ROS 2 Sensor Framework", EditorStyles.boldLabel);
            EditorGUILayout.HelpBox("Publishes sensor_msgs/PointCloud2 using Burst-compiled raycasts for extreme performance.", MessageType.Info);

            DrawDefaultInspector();

            serializedObject.ApplyModifiedProperties();
        }
    }
}
