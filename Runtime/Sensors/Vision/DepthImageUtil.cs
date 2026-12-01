using Unity.Collections;
using Unity.Jobs;
using RosMessageTypes.Sensor;
using Ros2UnitySensors.Sensors.Vision.Jobs;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>Helpers shared by the depth sensors.</summary>
    public static class DepthImageUtil
    {
        public static void EnsureBuffer<T>(ref NativeArray<T> buffer, int length) where T : struct
        {
            if (buffer.IsCreated && buffer.Length == length) return;
            if (buffer.IsCreated) buffer.Dispose();
            buffer = new NativeArray<T>(length, Allocator.Persistent, NativeArrayOptions.ClearMemory);
        }

        /// <summary>
        /// Run the depth post-processing job and write a 16UC1 (mm, top-down) image into msg.data.
        /// <paramref name="noisyMetres"/> receives the processed depth in metres (bottom-up, 0 = invalid).
        /// </summary>
        public static unsafe void FillDepth16(ImageMsg msg, NativeArray<float> srcMetres, NativeArray<float> noisyMetres,
                                              int w, int h, StereoDepthNoiseJob settings)
        {
            int n = w * h;
            msg.height = (uint)h;
            msg.width = (uint)w;
            msg.encoding = "16UC1";
            msg.is_bigendian = 0;
            msg.step = (uint)(w * 2);
            if (msg.data == null || msg.data.Length != n * 2) msg.data = new byte[n * 2];
            fixed (byte* dst = msg.data)
            {
                settings.srcMetres = srcMetres;
                settings.outMetres = noisyMetres;
                settings.outMillimetres = (ushort*)dst;
                settings.width = w;
                settings.height = h;
                settings.millimetresBottomUp = false;
                settings.Schedule(n, 256).Complete();
            }
        }
    }
}
