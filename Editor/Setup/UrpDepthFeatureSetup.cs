#if USING_URP
using System.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using Ros2UnitySensors.Sensors.Vision;

namespace Ros2UnitySensors.Editor
{
    /// <summary>
    /// Menu "Ros2UnitySensors/Setup URP Depth Feature": adds <see cref="SensorDepthRendererFeature"/>
    /// to every renderer of the active URP asset (the default renderer first). Idempotent.
    /// The feature is optional: depth sensors also inject their pass from script. Adding it makes
    /// the dependency visible in the renderer asset and lets you turn AutoInject off.
    /// </summary>
    public static class UrpDepthFeatureSetup
    {
        [MenuItem("Ros2UnitySensors/Setup URP Depth Feature")]
        public static void Setup()
        {
            var urp = GraphicsSettings.currentRenderPipeline as UniversalRenderPipelineAsset;
            if (urp == null)
            {
                EditorUtility.DisplayDialog("Ros2UnitySensors", "The active render pipeline is not URP.", "OK");
                return;
            }

            var so = new SerializedObject(urp);
            var list = so.FindProperty("m_RendererDataList");
            int added = 0, present = 0;
            for (int i = 0; list != null && i < list.arraySize; i++)
            {
                var data = list.GetArrayElementAtIndex(i).objectReferenceValue as ScriptableRendererData;
                if (data == null) continue;
                if (data.rendererFeatures.Any(f => f is SensorDepthRendererFeature)) { present++; continue; }
                AddFeature(data);
                added++;
            }
            Debug.Log($"[Ros2UnitySensors] SensorDepthRendererFeature added to {added} renderer(s); already present on {present}.");
        }

        private static void AddFeature(ScriptableRendererData data)
        {
            var feature = ScriptableObject.CreateInstance<SensorDepthRendererFeature>();
            feature.name = nameof(SensorDepthRendererFeature);
            Undo.RegisterCreatedObjectUndo(feature, "Add Sensor Depth Feature");
            AssetDatabase.AddObjectToAsset(feature, data);
            AssetDatabase.TryGetGUIDAndLocalFileIdentifier(feature, out _, out long localId);

            var so = new SerializedObject(data);
            var features = so.FindProperty("m_RendererFeatures");
            var map = so.FindProperty("m_RendererFeatureMap");
            features.arraySize++;
            features.GetArrayElementAtIndex(features.arraySize - 1).objectReferenceValue = feature;
            if (map != null)
            {
                map.arraySize++;
                map.GetArrayElementAtIndex(map.arraySize - 1).longValue = localId;
            }
            so.ApplyModifiedProperties();
            data.SetDirty();
            EditorUtility.SetDirty(data);
            AssetDatabase.SaveAssetIfDirty(data);
        }
    }
}
#endif
