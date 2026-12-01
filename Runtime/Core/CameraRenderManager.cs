using System.Collections.Generic;
using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>A sensor that owns one or more cameras rendered on its own schedule.</summary>
    public interface ICameraCaptureClient
    {
        /// <summary>Captures per second (sim time).</summary>
        float CaptureRateHz { get; }
        /// <summary>True when a capture is useful now (enabled, publishing allowed, or a preview is requested).</summary>
        bool WantsCapture { get; }
        /// <summary>Render and start the GPU readbacks. Return false when busy (previous readback pending); it is retried next frame.</summary>
        bool Capture();
    }

    /// <summary>
    /// Central scheduler for sensor cameras. Sensor cameras stay disabled (Camera.enabled = false)
    /// and are rendered with Camera.Render() only when their sensor is due, in sim time, and only
    /// while someone needs the image (ROS connected and publishing, or a preview). Nothing renders
    /// when <see cref="SensorRuntime.CamerasEnabled"/> is false (physics-only runs).
    /// Created automatically (hidden, DontDestroyOnLoad) when the first camera sensor registers.
    /// Runs in LateUpdate, after physics and animation, so stamps match the rendered pose.
    /// </summary>
    [DefaultExecutionOrder(1000)]
    [AddComponentMenu("")]
    public sealed class CameraRenderManager : MonoBehaviour
    {
        private sealed class Entry
        {
            public ICameraCaptureClient Client;
            public long NextDueNanos;
            public double Phase;
            public bool Scheduled;
        }

        private static CameraRenderManager s_instance;
        private static readonly List<Entry> s_entries = new List<Entry>();
        private static int s_cursor;

        /// <summary>Limit on captures per rendered frame (0 = unlimited). Spreads GPU load across frames.</summary>
        public static int MaxCapturesPerFrame = 0;

        /// <summary>Number of captures issued in the last LateUpdate.</summary>
        public static int LastFrameCaptureCount { get; private set; }

        public static void Register(ICameraCaptureClient client, double phase01 = 0.0)
        {
            if (client == null) return;
            for (int i = 0; i < s_entries.Count; i++) if (s_entries[i].Client == client) return;
            s_entries.Add(new Entry { Client = client, Phase = phase01 - System.Math.Floor(phase01) });
            EnsureInstance();
        }

        public static void Unregister(ICameraCaptureClient client)
        {
            for (int i = s_entries.Count - 1; i >= 0; i--)
                if (s_entries[i].Client == client) s_entries.RemoveAt(i);
        }

        private static void EnsureInstance()
        {
            if (s_instance != null || !Application.isPlaying) return;
            var go = new GameObject("[Ros2UnitySensors CameraRenderManager]") { hideFlags = HideFlags.HideInHierarchy | HideFlags.DontSave };
            DontDestroyOnLoad(go);
            s_instance = go.AddComponent<CameraRenderManager>();
        }

        private void LateUpdate()
        {
            LastFrameCaptureCount = 0;
            if (!SensorRuntime.CamerasEnabled || s_entries.Count == 0) return;
            if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return; // -nographics

            long now = SimClock.Nanoseconds;
            int n = s_entries.Count;
            int start = s_cursor % n;
            for (int k = 0; k < n; k++)
            {
                int i = (start + k) % n;
                Entry e = s_entries[i];
                var c = e.Client;
                if (c == null || (c is Object o && o == null)) continue;

                long period = (long)(1e9 / Mathf.Max(0.01f, c.CaptureRateHz));
                if (!c.WantsCapture)
                {
                    e.Scheduled = false;
                    continue;
                }
                if (!e.Scheduled)
                {
                    e.NextDueNanos = now + (long)(e.Phase * period * 0.25); // small stagger on (re)start
                    e.Scheduled = true;
                }
                if (now < e.NextDueNanos) continue;
                if (MaxCapturesPerFrame > 0 && LastFrameCaptureCount >= MaxCapturesPerFrame)
                {
                    s_cursor = i; // resume here next frame (round robin)
                    return;
                }
                // Multi-camera sensors (like RealSense D455) render 2 cameras per Capture(); run them solo on their frame
                // to prevent 3-camera draw-call & triangle burst spikes.
                bool isMultiCam = c is Ros2UnitySensors.Sensors.Vision.RealSenseD455Sensor;
                if (isMultiCam && MaxCapturesPerFrame > 0 && LastFrameCaptureCount > 0)
                {
                    s_cursor = i;
                    return;
                }
                if (!c.Capture()) continue; // busy: retry next frame

                LastFrameCaptureCount += isMultiCam ? 2 : 1;
                e.NextDueNanos += period;
                if (e.NextDueNanos <= now) e.NextDueNanos = now + period; // fell behind: drop the backlog
            }
            s_cursor = 0;
        }

        private void OnDestroy()
        {
            if (s_instance == this) s_instance = null;
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void ResetStatics()
        {
            s_entries.Clear();
            s_instance = null;
            s_cursor = 0;
            MaxCapturesPerFrame = 0;
        }
    }
}
