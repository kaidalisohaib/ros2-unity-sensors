using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using Random = Unity.Mathematics.Random;

namespace Ros2UnitySensors.Sensors.Lidar.Jobs
{
    /// <summary>
    /// Generate the distance noise.
    /// Use the Box-Muller transform.
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast, FloatPrecision = FloatPrecision.Low)]
    public struct GaussianNoiseJob : IJobParallelFor
    {
        [ReadOnly] public float sigma;
        public Random random;
        [WriteOnly] public NativeArray<float> noises;

        public void Execute(int index)
        {
            float u1 = random.NextFloat();
            float u2 = random.NextFloat();
            // Prevent a logarithm of zero.
            u1 = math.max(u1, 0.0001f);
            
            float normrand = math.sqrt(-2.0f * math.log(u1)) * math.cos(2.0f * math.PI * u2);
            noises[index] = sigma * normrand;
        }
    }
}
