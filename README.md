# ROS 2 Unity Sensors

A deterministic, high-performance sensor suite for Unity. It simulates robotics sensors using the ROS-TCP-Connector.

## Features

* **Cross-Platform**: Works on Windows, Linux, and macOS without C++ compilation.
* **Cross-Pipeline**: Supports both URP (Universal Render Pipeline) and HDRP (High Definition Render Pipeline) natively.
* **Zero-Allocation**: Uses `MessagePool<T>` to prevent C# garbage collection spikes.
* **High Performance**: Uses the C# Burst Job System and `NativeArray<T>` for LiDAR and Vision unprojection calculations.
* **Asynchronous Readback**: Vision sensors download GPU textures asynchronously to prevent main thread stalls.

## Included Sensors

### Vision
* **RGB Camera**: Publishes `sensor_msgs/Image` (rgb8) and `sensor_msgs/CameraInfo`. Supports direct hardware JPEG compression.
* **Depth Camera**: Publishes `sensor_msgs/Image` (32FC1). Outputs linear Z depth in meters.
* **RGB-D Camera**: Publishes `sensor_msgs/PointCloud2`. Computes aligned 3D point clouds via Burst jobs.

### Physics & Navigation
* **IMU**: Publishes `sensor_msgs/Imu`. Calculates tangential and centripetal acceleration. Simulates Gauss-Markov bias instability.
* **GNSS (GPS)**: Publishes `sensor_msgs/NavSatFix`. Converts Unity coordinates to WGS84 Geodetic coordinates via UTM projection.
* **Odometry**: Publishes `nav_msgs/Odometry` with ground-truth relative poses.
* **Fluid Pressure**: Publishes `sensor_msgs/FluidPressure`. Simulates hydrostatic depth gauges and barometers.
* **Rangefinder**: Publishes `sensor_msgs/Range`. Simulates acoustic sonars, altimeters, and infrared ToF sensors.
* **DVL**: Publishes `geometry_msgs/TwistWithCovarianceStamped`. Simulates acoustic bottom tracking.

### LiDAR
* **Raycast LiDAR**: Publishes `sensor_msgs/PointCloud2`. Uses batched `RaycastCommand` jobs for spinning or solid-state patterns.

## Installation

1. **Crucial:** You must install our optimized forks of the ROS-TCP-Connector and ROS-TCP-Endpoint. The official versions will bottleneck on high-bandwidth sensor data.
   - **ROS-TCP-Connector (Unity)**: Install via Unity Package Manager using git URL:
     `https://github.com/kaidalisohaib/ROS-TCP-Connector.git?path=/com.unity.robotics.ros-tcp-connector#main-ros2-optimized`
   - **ROS-TCP-Endpoint (ROS 2)**: Clone the `main-ros2-optimized` branch from [kaidalisohaib/ROS-TCP-Endpoint](https://github.com/kaidalisohaib/ROS-TCP-Endpoint) into your `ros2_ws` and build it.
2. Install this package via the Unity Package Manager (UPM).
3. Ensure you have `com.unity.burst`, `com.unity.mathematics`, and `com.unity.collections` installed.
4. Attach a sensor script to a `GameObject`.
5. Configure the sensor properties in the Inspector.

## Performance Tuning

To prevent bottlenecking the `ros_tcp_endpoint` (which is single-threaded Python):
1. **Use Compressed Images**: Check `Publish Compressed` on RGB cameras.
2. **Increase Socket Buffers**: Start the ROS 2 endpoint with a larger socket buffer (e.g. 4 MB):
   ```bash
   ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p buffer_size:=4194304
   ```