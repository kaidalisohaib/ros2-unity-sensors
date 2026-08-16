Shader "Sensor/URPLinearDepthBlit"
{
    Properties
    {
        _MainTex ("Source Depth Texture", 2D) = "white" {}
    }
    SubShader
    {
        Tags { "RenderPipeline" = "UniversalPipeline" "RenderType" = "Opaque" }
        Pass
        {
            Name "LinearDepthBlit"
            ZWrite Off
            ZTest Always
            Blend Off
            Cull Off

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            struct Attributes
            {
                float4 positionOS : POSITION;
                float2 uv : TEXCOORD0;
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float2 uv : TEXCOORD0;
            };

            Texture2D _MainTex;
            SamplerState sampler_MainTex;
            float4 _CustomZBufferParams;

            Varyings Vert(Attributes input)
            {
                Varyings output;
                // Map [0, 1] mesh coordinates to full [-1, 1] clip space (all 4 quadrants)
                output.positionCS = float4(input.positionOS.xy * 2.0 - 1.0, 0.0, 1.0);
                output.uv = input.uv;
                return output;
            }

            float4 Frag(Varyings input) : SV_Target
            {
                // Sample the hardware depth texture passed via Graphics.Blit
                float rawDepth = _MainTex.Sample(sampler_MainTex, input.uv).r;

                // Handle Skybox / Infinite background
                #if UNITY_REVERSED_Z
                if (rawDepth <= 0.00001)
                {
                    float nan = asfloat(0x7FC00000);
                    return float4(nan, nan, nan, 1.0); // No return / skybox
                }
                #else
                if (rawDepth >= 0.99999)
                {
                    float nan = asfloat(0x7FC00000);
                    return float4(nan, nan, nan, 1.0);
                }
                #endif

                // Convert to linear depth in meters
                float linearDepth = 1.0 / (_CustomZBufferParams.z * rawDepth + _CustomZBufferParams.w);
                return float4(linearDepth, linearDepth, linearDepth, 1.0);
            }
            ENDHLSL
        }
    }
    Fallback Off
}
