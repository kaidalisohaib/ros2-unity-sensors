#if USING_HDRP
using UnityEngine;
using UnityEngine.Rendering.HighDefinition;
using UnityEngine.Rendering;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Extract the _CameraDepthTexture during the rendering pipeline.
    /// </summary>
    public class HDRPDepthCapturePass : CustomPass
    {
        public Material linearDepthMaterial;
        public RenderTexture outputRenderTexture;

        protected override void Execute(CustomPassContext ctx)
        {
            if (linearDepthMaterial != null && outputRenderTexture != null)
            {
                // Set the RFloat texture as the target. Clear the target.
                CoreUtils.SetRenderTarget(ctx.cmd, outputRenderTexture, ClearFlag.Color);
                
                // Run the HDRPLinearDepthBlit shader across the screen.
                // This shader samples the HDRP depth buffer.
                CoreUtils.DrawFullScreen(ctx.cmd, linearDepthMaterial);
            }
        }
    }
}
#endif
