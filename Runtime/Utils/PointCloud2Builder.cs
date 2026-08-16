using RosMessageTypes.Sensor;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Construct the PointCloud2 field descriptors.
    /// </summary>
    public static class PointCloud2Builder
    {
        public static PointFieldMsg[] CreateXYZFields()
        {
            return new PointFieldMsg[]
            {
                new PointFieldMsg { name = "x", offset = 0, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "y", offset = 4, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "z", offset = 8, datatype = PointFieldMsg.FLOAT32, count = 1 }
            };
        }

        public static PointFieldMsg[] CreateXYZIFields()
        {
            return new PointFieldMsg[]
            {
                new PointFieldMsg { name = "x", offset = 0, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "y", offset = 4, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "z", offset = 8, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "intensity", offset = 12, datatype = PointFieldMsg.FLOAT32, count = 1 }
            };
        }

        public static PointFieldMsg[] CreateXYZRGBFields()
        {
            return new PointFieldMsg[]
            {
                new PointFieldMsg { name = "x", offset = 0, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "y", offset = 4, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "z", offset = 8, datatype = PointFieldMsg.FLOAT32, count = 1 },
                new PointFieldMsg { name = "rgb", offset = 12, datatype = PointFieldMsg.FLOAT32, count = 1 } // Pack the color as a float.
            };
        }
    }
}
