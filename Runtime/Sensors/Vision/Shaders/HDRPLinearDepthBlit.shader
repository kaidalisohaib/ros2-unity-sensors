Shader "Hidden/Sensor/HDRPLinearDepthBlit_Dummy"
{
    SubShader
    {
        Pass
        {
            ZWrite Off ZTest Always Cull Off Blend Off
            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            struct Varyings { float4 positionCS : SV_POSITION; };
            Varyings Vert(uint vertexID : SV_VertexID) { Varyings v; v.positionCS = float4(0,0,0,0); return v; }
            float4 Frag(Varyings input) : SV_Target { return 0; }
            ENDHLSL
        }
    }
}
