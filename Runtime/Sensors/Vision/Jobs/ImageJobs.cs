using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ros2UnitySensors.Sensors.Vision.Jobs
{
    /// <summary>
    /// Per-frame exposure gain and per-pixel Gaussian read noise on an RGB24 buffer, in place.
    /// Deterministic: each pixel's random state is a hash of (frameSeed, index).
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast)]
    public struct ImageNoiseJob : IJobParallelFor
    {
        // One job index = one pixel = 3 bytes. Writes are disjoint, so the parallel-for restriction is lifted.
        [NativeDisableParallelForRestriction] public NativeArray<byte> rgb;
        public float gain;
        public float readNoiseSigma;
        public uint frameSeed;

        public void Execute(int pixel)
        {
            var rng = new Random(math.hash(new uint2(frameSeed, (uint)pixel)) | 1u);
            int i = pixel * 3;
            for (int c = 0; c < 3; c++)
            {
                float v = rgb[i + c] * gain;
                if (readNoiseSigma > 0f)
                {
                    // Fast zero-transcendental Gaussian (sum of 4 uniforms: mean 0, variance 1.0 exactly).
                    float g = (rng.NextFloat() + rng.NextFloat() + rng.NextFloat() + rng.NextFloat() - 2f) * 1.7320508f;
                    v += readNoiseSigma * g;
                }
                rgb[i + c] = (byte)math.clamp((int)math.round(v), 0, 255);
            }
        }
    }

    /// <summary>
    /// RealSense-style depth post-processing of a linear-depth readback (metres, bottom-up rows):
    /// disparity-domain Gaussian noise (z' = fB / (fB/z + N(0, subpixel)), so error grows with z^2),
    /// invalid (0) below min Z / beyond max range, random holes, optional dropout at depth edges and
    /// an optional invalid band on the left (left-imager origin). Writes:
    ///  - outMillimetres: uint16 depth in mm, top-down (ROS row order), written through a pointer
    ///    into the message's byte[] (pinned by the caller);
    ///  - outMetres: noisy depth in metres, bottom-up (same order as the input), 0 = invalid.
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Default)]
    public unsafe struct StereoDepthNoiseJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<float> srcMetres;
        [WriteOnly, NativeDisableParallelForRestriction] public NativeArray<float> outMetres;
        [NativeDisableUnsafePtrRestriction] public ushort* outMillimetres;

        public int width;
        public int height;
        public bool enableNoise;
        public float focalPx;       // depth-imager focal length (px) used for the disparity model
        public float baselineM;
        public float subpixel;      // disparity noise sigma (px)
        public float minZ;
        public float maxZ;
        public float holeFraction;
        public float edgeRelativeJump;   // e.g. 0.05 = 5 % depth jump to a neighbour counts as an edge
        public float edgeDropoutProbability;
        public int leftInvalidBandPx;
        public uint frameSeed;
        /// <summary>Write outMillimetres in input (bottom-up) order instead of ROS top-down (for PNG encoding).</summary>
        public bool millimetresBottomUp;

        public void Execute(int index)
        {
            int u = index % width;
            int yUnity = index / width;
            float z = srcMetres[index];
            bool valid = z > 0f && !float.IsNaN(z) && !float.IsInfinity(z);

            if (valid && enableNoise)
            {
                var rng = new Random(math.hash(new uint2(frameSeed, (uint)index)) | 1u);
                if (u < leftInvalidBandPx) valid = false;
                else if (holeFraction > 0f && rng.NextFloat() < holeFraction) valid = false;
                else
                {
                    if (edgeDropoutProbability > 0f && IsEdge(index, u, yUnity, z) && rng.NextFloat() < edgeDropoutProbability)
                    {
                        valid = false;
                    }
                    else if (subpixel > 0f)
                    {
                        float g = (rng.NextFloat() + rng.NextFloat() + rng.NextFloat() + rng.NextFloat() - 2f) * 1.7320508f;
                        float fb = focalPx * baselineM;
                        float d = fb / z + subpixel * g;
                        if (d > 1e-6f) z = fb / d; else valid = false;
                    }
                }
            }
            if (valid && (z < minZ || z > maxZ)) valid = false;

            float zm = valid ? z : 0f;
            outMetres[index] = zm;
            int outIndex = millimetresBottomUp ? index : (height - 1 - yUnity) * width + u;
            outMillimetres[outIndex] = valid ? (ushort)math.clamp((int)math.round(zm * 1000f), 1, 65535) : (ushort)0;
        }

        private bool IsEdge(int index, int u, int y, float z)
        {
            float thr = edgeRelativeJump * z;
            if (u > 0 && math.abs(srcMetres[index - 1] - z) > thr) return true;
            if (u < width - 1 && math.abs(srcMetres[index + 1] - z) > thr) return true;
            if (y > 0 && math.abs(srcMetres[index - width] - z) > thr) return true;
            if (y < height - 1 && math.abs(srcMetres[index + width] - z) > thr) return true;
            return false;
        }
    }
}

namespace Ros2UnitySensors.Sensors.Vision.Jobs
{
    /// <summary>
    /// Linear depth (metres, bottom-up) to a top-down 32FC1 image; values outside
    /// [minZ, maxZ] or 0 become NaN (REP 118 "no return").
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance)]
    public unsafe struct DepthToFloatImageJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<float> srcMetres;
        [NativeDisableUnsafePtrRestriction] public float* dst;
        public int width, height;
        public float minZ, maxZ;

        public void Execute(int index)
        {
            int u = index % width, y = index / width;
            float z = srcMetres[index];
            bool valid = z > 0f && z >= minZ && z <= maxZ && !float.IsNaN(z);
            dst[(height - 1 - y) * width + u] = valid ? z : float.NaN;
        }
    }
}
