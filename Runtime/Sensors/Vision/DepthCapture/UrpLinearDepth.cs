#if USING_URP
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using UnityEngine.Rendering.RenderGraphModule;
using UnityEngine.Rendering.RenderGraphModule.Util;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// URP 17 (RenderGraph) linear-depth capture for sensor cameras.
    /// Cameras register an RFloat target; while such a camera renders, a RenderGraph pass
    /// reads URP's camera depth texture and writes linear eye depth (metres) into the target.
    /// The pass is only enqueued for registered cameras, so other cameras pay nothing.
    ///
    /// Injection: by default the pass is enqueued from RenderPipelineManager.beginCameraRendering
    /// (no renderer-asset change needed). Adding <see cref="SensorDepthRendererFeature"/> to the
    /// URP renderer is also supported (and required if you set <see cref="AutoInject"/> false);
    /// the two never enqueue the pass twice for the same camera render.
    /// </summary>
    public static class UrpLinearDepth
    {
        internal const string ShaderResourcePath = "Ros2UnitySensors/URPLinearEyeDepth";
        internal const string ShaderName = "Hidden/Ros2UnitySensors/URPLinearEyeDepth";

        /// <summary>Enqueue the pass from script for registered cameras (default true).</summary>
        public static bool AutoInject = true;

        internal sealed class Target
        {
            public RTHandle Handle;
            public int EnqueuedAtBegin = -1;
        }

        private static readonly Dictionary<Camera, Target> s_targets = new Dictionary<Camera, Target>();
        private static SensorLinearDepthPass s_pass;
        private static Material s_material;
        private static bool s_hooked;
        private static int s_beginCounter;

        public static bool IsUrpActive => GraphicsSettings.currentRenderPipeline is UniversalRenderPipelineAsset;

        public static void Register(Camera camera, RenderTexture target)
        {
            if (camera == null || target == null) return;
            Unregister(camera);
            s_targets[camera] = new Target { Handle = RTHandles.Alloc(target) };
            if (!s_hooked)
            {
                RenderPipelineManager.beginCameraRendering += OnBeginCameraRendering;
                s_hooked = true;
            }
        }

        public static void Unregister(Camera camera)
        {
            if (camera == null) return;
            if (s_targets.TryGetValue(camera, out var t))
            {
                t.Handle?.Release();
                s_targets.Remove(camera);
            }
        }

        internal static bool TryGetTarget(Camera camera, out Target target) => s_targets.TryGetValue(camera, out target);

        internal static Material Material
        {
            get
            {
                if (s_material == null)
                {
                    Shader shader = Resources.Load<Shader>(ShaderResourcePath);
                    if (shader == null) shader = Shader.Find(ShaderName);
                    if (shader == null)
                    {
                        Debug.LogError("[Ros2UnitySensors] Shader " + ShaderName + " not found (expected in Resources/" + ShaderResourcePath + ").");
                        return null;
                    }
                    s_material = CoreUtils.CreateEngineMaterial(shader);
                }
                return s_material;
            }
        }

        internal static SensorLinearDepthPass Pass => s_pass ??= new SensorLinearDepthPass();

        private static void OnBeginCameraRendering(ScriptableRenderContext context, Camera camera)
        {
            s_beginCounter++;
            if (!AutoInject || camera == null || !s_targets.TryGetValue(camera, out var t)) return;
            var data = camera.GetUniversalAdditionalCameraData();
            var renderer = data != null ? data.scriptableRenderer : null;
            if (renderer == null) return;
            renderer.EnqueuePass(Pass);
            t.EnqueuedAtBegin = s_beginCounter;
        }

        /// <summary>Called by the renderer feature: enqueue unless the script hook already did for this render.</summary>
        internal static void EnqueueFromFeature(ScriptableRenderer renderer, Camera camera, RenderPassEvent evt)
        {
            if (camera == null || !s_targets.TryGetValue(camera, out var t)) return;
            if (t.EnqueuedAtBegin == s_beginCounter) return;
            Pass.renderPassEvent = evt;
            renderer.EnqueuePass(Pass);
            t.EnqueuedAtBegin = s_beginCounter;
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void ResetStatics()
        {
            foreach (var t in s_targets.Values) t.Handle?.Release();
            s_targets.Clear();
            AutoInject = true;
            s_beginCounter = 0;
        }
    }

    /// <summary>RenderGraph pass: camera depth texture -> linear eye depth (m) in the camera's registered RFloat target.</summary>
    public sealed class SensorLinearDepthPass : ScriptableRenderPass
    {
        public SensorLinearDepthPass()
        {
            renderPassEvent = RenderPassEvent.AfterRenderingTransparents;
            profilingSampler = new ProfilingSampler("Ros2UnitySensors Linear Depth");
            ConfigureInput(ScriptableRenderPassInput.Depth);
        }

        public override void RecordRenderGraph(RenderGraph renderGraph, ContextContainer frameData)
        {
            var cameraData = frameData.Get<UniversalCameraData>();
            if (!UrpLinearDepth.TryGetTarget(cameraData.camera, out var target) || target.Handle == null) return;
            Material material = UrpLinearDepth.Material;
            if (material == null) return;

            var resourceData = frameData.Get<UniversalResourceData>();
            TextureHandle depth = resourceData.cameraDepthTexture;
            if (!depth.IsValid()) return;

            TextureHandle destination = renderGraph.ImportTexture(target.Handle);
            var blit = new RenderGraphUtils.BlitMaterialParameters(depth, destination, material, 0);
            renderGraph.AddBlitPass(blit, passName: "Ros2UnitySensors Linear Depth");
        }
    }
}
#endif
