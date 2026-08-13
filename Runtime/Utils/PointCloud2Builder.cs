using sensor_msgs.msg;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Utility to construct PointCloud2 field descriptors.
    /// </summary>
    public static class PointCloud2Builder
    {
        public static PointField[] CreateXYZFields()
        {
            return new PointField[]
            {
                new PointField { Name = "x", Offset = 0, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "y", Offset = 4, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "z", Offset = 8, Datatype = PointField.FLOAT32, Count = 1 }
            };
        }

        public static PointField[] CreateXYZIFields()
        {
            return new PointField[]
            {
                new PointField { Name = "x", Offset = 0, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "y", Offset = 4, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "z", Offset = 8, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "intensity", Offset = 12, Datatype = PointField.FLOAT32, Count = 1 }
            };
        }

        public static PointField[] CreateXYZRGBFields()
        {
            return new PointField[]
            {
                new PointField { Name = "x", Offset = 0, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "y", Offset = 4, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "z", Offset = 8, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "rgb", Offset = 12, Datatype = PointField.FLOAT32, Count = 1 } // Actually packed as a float
            };
        }
    }
}
