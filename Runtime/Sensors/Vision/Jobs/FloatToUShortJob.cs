using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;

namespace Ros2UnitySensors.Sensors.Vision.Jobs
{
    /// <summary>
    /// Convert the 32-bit float depth to 16-bit unsigned integer depth.
    /// Change the unit from meters to millimeters.
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast, FloatPrecision = FloatPrecision.Low)]
    public struct FloatToUShortJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<float> srcDepthMeters;
        [WriteOnly] public NativeArray<ushort> dstDepthMillimeters;

        public void Execute(int index)
        {
            float d = srcDepthMeters[index];
            
            // Set invalid depth values to zero. 
            // The ROS standard requires zero for out-of-range measurements.
            if (d <= 0.001f || float.IsInfinity(d) || float.IsNaN(d))
            {
                dstDepthMillimeters[index] = 0;
            }
            else
            {
                // Round to the nearest millimeter. Prevent overflow artifacts.
                dstDepthMillimeters[index] = (ushort)UnityEngine.Mathf.Clamp(UnityEngine.Mathf.RoundToInt(d * 1000.0f), 0, 65535);
            }
        }
    }
}
