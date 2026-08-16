using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;

namespace Ros2UnitySensors.Sensors.Vision.Jobs
{
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast, FloatPrecision = FloatPrecision.Low)]
    public unsafe struct FlipRowsJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<byte> src;
        [NativeDisableUnsafePtrRestriction] public byte* dstPtr;
        public int rowStride;
        public int height;

        public void Execute(int y)
        {
            byte* srcPtr = (byte*)src.GetUnsafeReadOnlyPtr();
            int srcOffset = y * rowStride;
            int dstOffset = (height - 1 - y) * rowStride;

            // Copy the rows in reverse order. This matches the standard top-down image format.
            UnsafeUtility.MemCpy(dstPtr + dstOffset, srcPtr + srcOffset, rowStride);
        }
    }
}
