// Converts URP's camera depth texture into linear eye depth (metres, view-space Z).
// 0 = no return (sky / far plane). Used by the RenderGraph pass in SensorDepthRendererFeature.
Shader "Hidden/Ros2UnitySensors/URPLinearEyeDepth"
{
    SubShader
    {
        Tags { "RenderType" = "Opaque" "RenderPipeline" = "UniversalPipeline" }
        ZWrite Off
        ZTest Always
        Cull Off
        Blend Off

        Pass
        {
            Name "LinearEyeDepth"

            HLSLPROGRAM
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
            #include "Packages/com.unity.render-pipelines.core/Runtime/Utilities/Blit.hlsl"

            #pragma vertex Vert
            #pragma fragment Frag

            float4 Frag(Varyings input) : SV_Target0
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                float raw = SAMPLE_TEXTURE2D_X_LOD(_BlitTexture, sampler_PointClamp, input.texcoord.xy, 0).r;
            #if UNITY_REVERSED_Z
                if (raw <= 1e-7) return float4(0, 0, 0, 0);
            #else
                if (raw >= 1.0 - 1e-7) return float4(0, 0, 0, 0);
            #endif
                float z = LinearEyeDepth(raw, _ZBufferParams);
                return float4(z, 0, 0, 0);
            }
            ENDHLSL
        }
    }
    Fallback Off
}
