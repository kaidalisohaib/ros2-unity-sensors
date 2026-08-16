using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ros2UnitySensors.Sensors.Vision.Jobs
{
    /// <summary>
    /// Unproject the depth into 3D space and pack the RGB color.
    /// Output the PointCloud2 byte array.
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast, FloatPrecision = FloatPrecision.Low)]
    public struct RgbdToPointCloud2Job : IJobParallelFor
    {
        [ReadOnly] public NativeArray<byte> srcRgb;
        [ReadOnly] public NativeArray<float> srcDepth;

        public float fx;
        public float fy;
        public float cx;
        public float cy;
        public int width;
        public int height;

        [NativeDisableParallelForRestriction]
        [WriteOnly] public NativeArray<PointXYZRGB_Raw> outputPoints;

        public void Execute(int index)
        {
            // Unity's AsyncGPUReadback returns pixels from bottom-to-top.
            int u = index % width;
            int y_unity = index / width;
            
            // Map to a standard top-down image.
            int v = height - 1 - y_unity;
            int outputIndex = v * width + u;

            float z = srcDepth[index];

            // Set invalid depth values to NaN.
            if (z <= 0.001f || float.IsInfinity(z) || float.IsNaN(z))
            {
                outputPoints[outputIndex] = new PointXYZRGB_Raw
                {
                    x = float.NaN,
                    y = float.NaN,
                    z = float.NaN,
                    rgb = 0f
                };
                return;
            }

            // Unproject into the Optical Frame (+X Right, +Y Down, +Z Forward).
            float x = (u - cx) * z / fx;
            float y = (v - cy) * z / fy;

            // Extract the RGB values from the RGB24 format.
            int rgbIndex = index * 3;
            byte r = srcRgb[rgbIndex];
            byte g = srcRgb[rgbIndex + 1];
            byte b = srcRgb[rgbIndex + 2];

            // Pack the color into a float32. ROS expects 0x00RRGGBB.
            uint packedRgb = ((uint)r << 16) | ((uint)g << 8) | ((uint)b);
            float floatRgb = math.asfloat(packedRgb);

            outputPoints[outputIndex] = new PointXYZRGB_Raw
            {
                x = x,
                y = y,
                z = z,
                rgb = floatRgb
            };
        }
    }

    [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
    public struct PointXYZRGB_Raw
    {
        public float x;
        public float y;
        public float z;
        public float rgb;
    }
}
