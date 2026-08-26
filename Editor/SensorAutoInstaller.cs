#if UNITY_EDITOR
using UnityEditor;
using UnityEngine;
using System.IO;

namespace Ros2UnitySensors.Editor
{
    [InitializeOnLoad]
    public class SensorAutoInstaller
    {
        static SensorAutoInstaller()
        {
#if USING_HDRP
            InstallHDRPShader();
#endif
            
            // Wait for the next editor update. This prevents Shader.Find from failing.
            EditorApplication.delayCall += () => {
                AddAlwaysIncludedShader("Sensor/URPLinearDepthBlit");
                AddAlwaysIncludedShader("Sensor/PointCloudBillboard");
#if USING_HDRP
                AddAlwaysIncludedShader("Sensor/HDRPLinearDepthBlit");
#endif
            };
        }

        private static void InstallHDRPShader()
        {
#if USING_HDRP
            string targetDir = "Assets/Resources";
            if (!Directory.Exists(targetDir)) Directory.CreateDirectory(targetDir);
            
            string targetPath = "Assets/Resources/HDRPLinearDepthBlit.shader";
            
            // Stop if the shader exists.
            if (File.Exists(targetPath)) return;

            string shaderCode = @"Shader ""Sensor/HDRPLinearDepthBlit""
{
    Properties
    {
        _MainTex (""Texture"", 2D) = ""white"" {}
    }
    SubShader
    {
        Tags { ""RenderPipeline""=""HDRP"" }
        Pass
        {
            Name ""HDRPLinearDepthBlit""
            ZWrite Off ZTest Always Cull Off Blend Off

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
" + "\n            \x23include \"Packages/com.unity.render-pipelines.core/ShaderLibrary/Common.hlsl\"\n" +
"            \x23include \"Packages/com.unity.render-pipelines.high-definition/Runtime/ShaderLibrary/ShaderVariables.hlsl\"\n" + @"

            struct Attributes { uint vertexID : SV_VertexID; };
            struct Varyings { float4 positionCS : SV_POSITION; float2 texcoord : TEXCOORD0; };

            Varyings Vert(Attributes input)
            {
                Varyings output;
                output.positionCS = GetFullScreenTriangleVertexPosition(input.vertexID);
                output.texcoord = GetFullScreenTriangleTexCoord(input.vertexID);
                return output;
            }

            float4 Frag(Varyings input) : SV_Target
            {
                float2 uv = input.texcoord;
                
                // Read the HDRP depth buffer.
                uint2 pixelCoords = uint2(uv * _ScreenSize.xy);
                float depthRaw = LoadCameraDepth(pixelCoords);
                
                // Calculate the linear Z depth.
                float linearZ = LinearEyeDepth(depthRaw, _ZBufferParams);

                return float4(linearZ, linearZ, linearZ, 1.0);
            }
            ENDHLSL
        }
    }
}";

            try
            {
                File.WriteAllText(targetPath, shaderCode);
                AssetDatabase.Refresh();
                Debug.Log("[Ros2UnitySensors] HDRP successfully detected. Generated Sensor/HDRPLinearDepthBlit shader in Assets folder.");
            }
            catch (System.Exception e)
            {
                Debug.LogError($"[Ros2UnitySensors] Failed to generate HDRP shader: {e.Message}");
            }
#endif
        }

        private static void AddAlwaysIncludedShader(string shaderName)
        {
            Shader shader = Shader.Find(shaderName);
            if (shader == null) return;

            var graphicsSettingsObj = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/GraphicsSettings.asset");
            if (graphicsSettingsObj == null || graphicsSettingsObj.Length == 0) return;

            SerializedObject graphicsSettings = new SerializedObject(graphicsSettingsObj[0]);
            SerializedProperty alwaysIncludedShaders = graphicsSettings.FindProperty("m_AlwaysIncludedShaders");
            if (alwaysIncludedShaders == null) return;

            bool hasShader = false;
            for (int i = 0; i < alwaysIncludedShaders.arraySize; ++i)
            {
                SerializedProperty arrayItem = alwaysIncludedShaders.GetArrayElementAtIndex(i);
                if (arrayItem.objectReferenceValue == shader)
                {
                    hasShader = true;
                    break;
                }
            }

            if (!hasShader)
            {
                int arrayIndex = alwaysIncludedShaders.arraySize;
                alwaysIncludedShaders.InsertArrayElementAtIndex(arrayIndex);
                SerializedProperty arrayItem = alwaysIncludedShaders.GetArrayElementAtIndex(arrayIndex);
                arrayItem.objectReferenceValue = shader;
                graphicsSettings.ApplyModifiedProperties();
                Debug.Log($"[Ros2UnitySensors] Automatically added '{shaderName}' to GraphicsSettings AlwaysIncludedShaders to ensure it works in Builds!");
            }
        }
    }
}
#endif
