using System;
using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// Pinhole intrinsics in the ROS / OpenCV pixel convention (pixel i is centred at i, so a
    /// centred principal point is (w-1)/2). No lens distortion is rendered; D is all zeros.
    /// </summary>
    [Serializable]
    public struct CameraIntrinsics
    {
        public int width, height;
        public double fx, fy, cx, cy;

        public static CameraIntrinsics FromHorizontalFov(int width, int height, double hfovDeg)
        {
            double f = 0.5 * width / Math.Tan(0.5 * hfovDeg * Math.PI / 180.0);
            return new CameraIntrinsics { width = width, height = height, fx = f, fy = f, cx = (width - 1) * 0.5, cy = (height - 1) * 0.5 };
        }

        public double HorizontalFovDeg => 2.0 * Math.Atan(0.5 * width / fx) * 180.0 / Math.PI;
        public double VerticalFovDeg => 2.0 * Math.Atan(0.5 * height / fy) * 180.0 / Math.PI;

        /// <summary>Make the Unity camera render exactly these intrinsics.</summary>
        public void ApplyTo(Camera cam, float near, float far)
        {
            cam.nearClipPlane = near;
            cam.farClipPlane = far;
            double cxc = cx + 0.5, cyc = cy + 0.5; // continuous image coordinates
            bool centred = Math.Abs(cxc - width * 0.5) < 1e-6 && Math.Abs(cyc - height * 0.5) < 1e-6;
            if (centred && Math.Abs(fx - fy) < 1e-9)
            {
                cam.ResetProjectionMatrix();
                cam.usePhysicalProperties = false;
                cam.aspect = width / (float)height;
                cam.fieldOfView = (float)VerticalFovDeg;
                return;
            }
            var p = Matrix4x4.zero;
            p[0, 0] = (float)(2.0 * fx / width);
            p[0, 2] = (float)(1.0 - 2.0 * cxc / width);
            p[1, 1] = (float)(2.0 * fy / height);
            p[1, 2] = (float)(2.0 * cyc / height - 1.0);
            p[2, 2] = -(far + near) / (far - near);
            p[2, 3] = -2f * far * near / (far - near);
            p[3, 2] = -1f;
            cam.projectionMatrix = p;
        }

        /// <summary>Fill the K, P, R, D arrays (allocates them once).</summary>
        public void FillArrays(ref double[] k, ref double[] p, ref double[] r, ref double[] d)
        {
            if (k == null || k.Length != 9) k = new double[9];
            if (p == null || p.Length != 12) p = new double[12];
            if (r == null || r.Length != 9) r = new double[9];
            if (d == null || d.Length != 5) d = new double[5];
            Array.Clear(k, 0, 9); Array.Clear(p, 0, 12); Array.Clear(r, 0, 9); Array.Clear(d, 0, 5);
            k[0] = fx; k[2] = cx; k[4] = fy; k[5] = cy; k[8] = 1;
            p[0] = fx; p[2] = cx; p[5] = fy; p[6] = cy; p[10] = 1;
            r[0] = 1; r[4] = 1; r[8] = 1;
        }
    }

    /// <summary>Pooled sensor_msgs/CameraInfo publisher for one camera.</summary>
    public sealed class CameraInfoPublisher
    {
        private double[] _k, _p, _r, _d;
        private CameraIntrinsics _cached;
        private bool _hasCache;
        private readonly Unity.Robotics.ROSTCPConnector.MessagePool<CameraInfoMsg> _pool = new Unity.Robotics.ROSTCPConnector.MessagePool<CameraInfoMsg>(6);
        private Unity.Robotics.ROSTCPConnector.RosTopicState _topic;

        public Unity.Robotics.ROSTCPConnector.MessagePool<CameraInfoMsg> Pool => _pool;
        public void SetTopic(Unity.Robotics.ROSTCPConnector.RosTopicState topic) => _topic = topic;

        public void Publish(in CameraIntrinsics intr, string frameId, TimeMsg stamp)
        {
            if (_topic == null) return;
            if (!_hasCache || !intr.Equals(_cached))
            {
                // New arrays so messages still queued keep their old values.
                _k = null; _p = null; _r = null; _d = null;
                intr.FillArrays(ref _k, ref _p, ref _r, ref _d);
                _cached = intr;
                _hasCache = true;
            }
            var m = _pool.GetOrCreateMessage();
            if (m.header == null) m.header = new RosMessageTypes.Std.HeaderMsg();
            if (m.header.stamp == null) m.header.stamp = new TimeMsg();
            SimClock.CopyTime(stamp, m.header.stamp);
            m.header.frame_id = frameId;
            m.width = (uint)intr.width;
            m.height = (uint)intr.height;
            m.distortion_model = "plumb_bob";
            m.k = _k; m.p = _p; m.r = _r; m.d = _d;
            m.binning_x = 0; m.binning_y = 0;
            if (m.roi == null) m.roi = new RegionOfInterestMsg();
            if (SensorRuntime.CanPublish) _topic.Publish(m);
            else _pool.AddMessage(m);
        }
    }

    public static class CameraTopics
    {
        /// <summary>"/a/b/image_raw" -> "/a/b" (also strips image_rect_raw / image_color / image).</summary>
        public static string BaseOf(string imageTopic)
        {
            if (string.IsNullOrEmpty(imageTopic)) return imageTopic;
            string[] suffixes = { "/image_raw", "/image_rect_raw", "/image_rect", "/image_color", "/image" };
            foreach (var s in suffixes)
                if (imageTopic.EndsWith(s)) return imageTopic.Substring(0, imageTopic.Length - s.Length);
            return imageTopic;
        }
    }
}
