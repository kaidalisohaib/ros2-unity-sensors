#if USING_URP
using UnityEngine;
using UnityEngine.Rendering.Universal;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Optional URP renderer feature. Add it to the URP renderer asset (e.g. PC_Renderer) via
    /// "Add Renderer Feature", or run the menu "Ros2UnitySensors/Setup URP Depth Feature".
    /// It only acts on cameras that carry a depth sensor.
    /// </summary>
    public sealed class SensorDepthRendererFeature : ScriptableRendererFeature
    {
        [SerializeField] private RenderPassEvent _passEvent = RenderPassEvent.AfterRenderingTransparents;

        public override void Create() { }

        public override void AddRenderPasses(ScriptableRenderer renderer, ref RenderingData renderingData)
        {
            UrpLinearDepth.EnqueueFromFeature(renderer, renderingData.cameraData.camera, _passEvent);
        }
    }
}
#endif
