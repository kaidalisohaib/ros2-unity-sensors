using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using RosMessageTypes.Sensor;
using Ros2UnitySensors.Core;
using Unity.Collections;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Experimental.Rendering;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Encodes camera JPEGs on worker threads so the main thread only copies the readback buffer.
    /// ImageConversion.EncodeNativeArrayToJPG is thread safe. The message (header already stamped) is owned by the
    /// job until it is published from the main thread on the next frame, so ROS publish order and message pools
    /// stay on the main thread. When too many encodes are queued (slow machine) it encodes inline instead.
    /// </summary>
    public static class JpegEncodeQueue
    {
        /// <summary>Encode off the main thread (default on). Off = encode inline, as before.</summary>
        public static bool Enabled = true;
        public static int MaxInFlight = 6;

        class Job
        {
            public NativeArray<byte> Src;
            public int W, H, Quality;
            public CompressedImageMsg Msg;
            public RosTopicState Topic;
            public MessagePool<CompressedImageMsg> Pool;
            public bool Ok;
        }

        static readonly ConcurrentQueue<Job> s_done = new ConcurrentQueue<Job>();
        static readonly Dictionary<int, Stack<NativeArray<byte>>> s_buffers = new Dictionary<int, Stack<NativeArray<byte>>>();
        static int s_inFlight;
        static Pump s_pump;

        public static int InFlight => Volatile.Read(ref s_inFlight);

        /// <summary>
        /// Queue an encode of a bottom-up RGB24 frame into msg (format/header already set). Returns false when the
        /// caller should encode inline (queue disabled or full).
        /// </summary>
        public static bool TryQueue(NativeArray<byte> frame, int w, int h, int quality, CompressedImageMsg msg,
                                    RosTopicState topic, MessagePool<CompressedImageMsg> pool)
        {
            if (!Enabled || !Application.isPlaying || Volatile.Read(ref s_inFlight) >= MaxInFlight) return false;
            EnsurePump();
            int len = w * h * 3;
            var job = new Job { Src = Rent(len), W = w, H = h, Quality = quality, Msg = msg, Topic = topic, Pool = pool };
            NativeArray<byte>.Copy(frame, job.Src, len);
            Interlocked.Increment(ref s_inFlight);
            Task.Run(() =>
            {
                try
                {
                    var jpg = ImageConversion.EncodeNativeArrayToJPG(job.Src, GraphicsFormat.R8G8B8_SRGB, (uint)job.W, (uint)job.H, (uint)(job.W * 3), job.Quality);
                    try
                    {
                        int n = jpg.Length;
                        var m = job.Msg;
                        if (m.data == null || m.data.Length < n) m.data = new byte[Mathf.Max(n + n / 2, 64 * 1024)];
                        NativeArray<byte>.Copy(jpg, 0, m.data, 0, n);
                        m.dataLength = n;
                        job.Ok = true;
                    }
                    finally { jpg.Dispose(); }
                }
                catch (System.Exception e) { Debug.LogException(e); }
                finally { s_done.Enqueue(job); }
            });
            return true;
        }

        /// <summary>Publish finished encodes (main thread). Called every frame by the pump.</summary>
        public static void Drain()
        {
            while (s_done.TryDequeue(out var job))
            {
                Interlocked.Decrement(ref s_inFlight);
                Return(job.Src);
                if (job.Ok && job.Topic != null && SensorRuntime.CanPublish) job.Topic.Publish(job.Msg);
                else job.Pool?.AddMessage(job.Msg);
            }
        }

        static NativeArray<byte> Rent(int len)
        {
            if (s_buffers.TryGetValue(len, out var st) && st.Count > 0) return st.Pop();
            return new NativeArray<byte>(len, Allocator.Persistent, NativeArrayOptions.UninitializedMemory);
        }

        static void Return(NativeArray<byte> a)
        {
            if (!a.IsCreated) return;
            if (!s_buffers.TryGetValue(a.Length, out var st)) s_buffers[a.Length] = st = new Stack<NativeArray<byte>>();
            if (st.Count < 8) st.Push(a); else a.Dispose();
        }

        static void EnsurePump()
        {
            if (s_pump != null) return;
            var go = new GameObject("JpegEncodeQueue") { hideFlags = HideFlags.HideAndDontSave };
            Object.DontDestroyOnLoad(go);
            s_pump = go.AddComponent<Pump>();
        }

        static void Shutdown()
        {
            // Wait for running encodes, then free every buffer.
            for (int i = 0; i < 200 && Volatile.Read(ref s_inFlight) > 0; i++)
            {
                while (s_done.TryDequeue(out var j)) { Interlocked.Decrement(ref s_inFlight); if (j.Src.IsCreated) j.Src.Dispose(); }
                Thread.Sleep(5);
            }
            foreach (var st in s_buffers.Values) while (st.Count > 0) st.Pop().Dispose();
            s_buffers.Clear();
            s_pump = null;
        }

        [DefaultExecutionOrder(-1000)]
        class Pump : MonoBehaviour
        {
            void Update() => Drain();
            void OnDestroy() => Shutdown();
        }
    }
}
