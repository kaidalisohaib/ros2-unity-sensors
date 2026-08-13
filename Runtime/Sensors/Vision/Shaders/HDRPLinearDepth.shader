Shader "Sensor/HDRPLinearDepth"
{
    HLSLINCLUDE

    #pragma vertex Vert

    #pragma target 4.5
    #pragma only_renderers d3d11 playstation xboxone xboxseries vulkan metal switch

    #include "Packages/com.unity.render-pipelines.high-definition/Runtime/RenderPipeline/RenderPass/CustomPass/CustomPassCommon.hlsl"

    // The frag function is called for each pixel
    float4 Frag(Varyings varyings) : SV_Target
    {
        // Get the depth from the HDRP global depth buffer
        float depth = LoadCameraDepth(varyings.positionCS.xy);
        
        // Convert non-linear depth to linear depth in meters
        float linearDepth = LinearEyeDepth(depth, _ZBufferParams);
        
        // Output the linear depth into the R channel
        return float4(linearDepth, linearDepth, linearDepth, 1.0);
    }

    ENDHLSL

    SubShader
    {
        Tags{ "RenderPipeline" = "HDRenderPipeline" }
        Pass
        {
            Name "Custom Pass 0"

            ZWrite Off
            ZTest Always
            Blend Off
            Cull Off

            HLSLPROGRAM
                #pragma fragment Frag
            ENDHLSL
        }
    }
    Fallback Off
}
