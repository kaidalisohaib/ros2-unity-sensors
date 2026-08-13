using UnityEngine;

namespace Ros2UnitySensors.DataTypes
{
    public interface IPointInterface
    {
        Vector3 position { get; set; }
    }

    public struct PointXYZ : IPointInterface
    {
        public Vector3 position { get; set; }
    }

    public struct PointXYZI : IPointInterface
    {
        public Vector3 position { get; set; }
        public float intensity;
    }

    public struct PointXYZRGB : IPointInterface
    {
        public Vector3 position { get; set; }
        public Color32 rgb;
    }
}
