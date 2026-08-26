Shader "Sensor/PointCloudBillboard"
{
    Properties
    {
        _PointSize ("Point Size", Float) = 0.05
        _IntensityMax ("Max Intensity", Float) = 100
        _ColorMode ("Color Mode (0=Intensity, 1=Height)", Float) = 1
        _HeightMin ("Min Height", Float) = 0.0
        _HeightMax ("Max Height", Float) = 5.0
    }
    SubShader
    {
        Tags { "RenderType"="Opaque" "Queue"="Geometry" }
        LOD 100

        Pass
        {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 4.5
            
            #include "UnityCG.cginc"

            StructuredBuffer<float4> _PointBuffer; // x, y, z, intensity (ROS FLU coordinates)
            float4x4 _SensorLocalToWorld;
            float _PointSize;
            float _IntensityMax;
            float _ColorMode;
            float _HeightMin;
            float _HeightMax;

            struct v2f
            {
                float4 pos : SV_POSITION;
                float4 color : COLOR;
                float2 uv : TEXCOORD0;
            };

            // Standard Vibrant Jet Colormap
            float3 JetColormap(float v) 
            {
                float3 c = float3(1.0, 1.0, 1.0);
                v = saturate(v);
                c.r = saturate(4.0 * v - 1.5) - saturate(4.0 * v - 4.5);
                c.g = saturate(4.0 * v - 0.5) - saturate(4.0 * v - 3.5);
                c.b = saturate(4.0 * v + 0.5) - saturate(4.0 * v - 2.5);
                return c;
            }

            v2f vert(uint vid : SV_VertexID)
            {
                v2f o;
                uint pointId = vid / 6;
                uint cornerId = vid % 6;

                float4 pt = _PointBuffer[pointId];
                
                // Drop invalid points.
                if (pt.x == 0 && pt.y == 0 && pt.z == 0)
                {
                    o.pos = float4(0, 0, 0, 0);
                    o.color = float4(0, 0, 0, 0);
                    o.uv = float2(0,0);
                    return o;
                }

                // Convert ROS FLU back to Unity Left-Handed.
                float3 localPos = float3(-pt.y, pt.z, pt.x);
                
                // Transform to world space.
                float3 worldPos = mul(_SensorLocalToWorld, float4(localPos, 1.0)).xyz;

                // Create a Billboard composed of 2 Triangles.
                float2 offsets[6] = { 
                    float2(-1, 1), float2(1, 1), float2(1, -1), // Triangle 1: TL, TR, BR
                    float2(-1, 1), float2(1, -1), float2(-1, -1) // Triangle 2: TL, BR, BL
                };
                float2 offset = offsets[cornerId] * _PointSize;

                // View-space billboard.
                float4 viewPos = mul(UNITY_MATRIX_V, float4(worldPos, 1.0));
                viewPos.xy += offset;
                
                o.pos = mul(UNITY_MATRIX_P, viewPos);
                o.uv = offsets[cornerId];

                // Coloring.
                float value = (_ColorMode < 0.5) ? (pt.w / _IntensityMax) : ((worldPos.y - _HeightMin) / (_HeightMax - _HeightMin + 0.0001));
                o.color = float4(JetColormap(value), 1.0);
                
                return o;
            }

            fixed4 frag(v2f i) : SV_Target
            {
                // Discard corners to render circular points instead of quads.
                if (dot(i.uv, i.uv) > 1.0) discard;
                return i.color;
            }
            ENDCG
        }
    }
}
