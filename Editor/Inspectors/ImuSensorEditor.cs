using UnityEditor;
using UnityEngine;
using Ros2UnitySensors.Sensors.Physics;

namespace Ros2UnitySensors.Editor.Inspectors
{
    [CustomEditor(typeof(ImuSensor))]
    public class ImuSensorEditor : UnityEditor.Editor
    {
        public override void OnInspectorGUI()
        {
            serializedObject.Update();

            EditorGUILayout.LabelField("ROS 2 Sensor Framework", EditorStyles.boldLabel);
            EditorGUILayout.HelpBox("Publishes sensor_msgs/Imu with Gauss-Markov drift.", MessageType.Info);

            DrawDefaultInspector();

            serializedObject.ApplyModifiedProperties();
        }
    }
}
