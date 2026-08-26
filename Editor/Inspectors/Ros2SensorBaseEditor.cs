using UnityEditor;
using UnityEngine;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Editor.Inspectors
{
    [CustomEditor(typeof(Ros2SensorBase), true)]
    [CanEditMultipleObjects]
    public class Ros2SensorBaseEditor : UnityEditor.Editor
    {
        public override void OnInspectorGUI()
        {
            var sensor = (Ros2SensorBase)target;
            
            // Show the exact ROS 2 message type at the top of the inspector
            string messageType = sensor.GetMessageType();
            EditorGUILayout.HelpBox($"Publishes ROS 2 Message:\n{messageType}", MessageType.Info);
            
            EditorGUILayout.Space();

            // Draw the rest of the default inspector fields
            DrawDefaultInspector();
        }
    }
}
