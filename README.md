# ROS 2 Unity Sensors

Seeded, sim-time-stamped robotics sensors for Unity 6, published over the ROS-TCP-Connector.

## What it does

* **Sim time everywhere.** `SimulationClock` publishes `/clock` from fixed-step physics time, starting at 0 on each launch. Every stamp comes from `SimClock`, so no message is ever stamped ahead of `/clock`.
* **Reproducible noise.** `SensorRandom.GlobalSeed` seeds one stream per sensor (derived from the seed and a stable sensor id).
* **Connection gating.** Nothing is queued while the connector is disconnected (`SensorRuntime.CanPublish`).
* **Cameras render on demand.** `CameraRenderManager` renders each sensor camera only on its own schedule and only while the image is needed. Camera components stay disabled.
* **Little per-frame garbage.** Messages come from `MessagePool<T>`, and JPEG goes from `AsyncGPUReadback` data through `ImageConversion.EncodeNativeArrayToJPG` into a reused buffer (`CompressedImageMsg.dataLength`).
* **Georeferencing.** `GeoReference` maps Unity to WGS84 exactly, through ECEF and the local ENU tangent plane in double precision. Unity +X is east, +Z is north and +Y is up.
* **URP 17 (RenderGraph) depth.** A RenderGraph pass writes linear eye depth into an RFloat target, only for cameras that carry a depth sensor. The HDRP custom-pass path is kept.

## Sensors

| Component | Output |
|---|---|
| `ImuSensor` | `sensor_msgs/Imu`. Allan-variance noise. ENU (true north) or relative orientation. |
| `MagnetometerSensor` | `sensor_msgs/MagneticField`. Earth field from intensity, inclination and declination. |
| `GnssSensor` | `NavSatFix` with standalone, SBAS, RTK float and RTK fixed modes. Gauss-Markov plus white noise, sky mask. Also `/gps/vel`, `/gps/heading` (dual antenna or COG) and legacy `roverGPSData`. |
| `RealSenseD455Sensor` | Colour (rgb8 and jpeg), depth 16UC1, aligned depth, camera_info and an optional PointCloud2. Intel disparity-noise model. |
| `CompressedWebcamSensor` | C920-like JPEG `CompressedImage` and camera_info. |
| `RgbCameraSensor`, `DepthCameraSensor`, `RgbdCameraSensor` | Generic camera, depth and point-cloud sensors. |
| `RaycastLidarSensor` | `PointCloud2` XYZI. No-returns are dropped or set to NaN. |
| `OdometrySensor`, `FluidPressureSensor`, `RangefinderSensor`, `DvlSensor` | As before. |

Full parameter reference and rover integration: `docs/SENSORS.md` in the rover sim repository.

## Installation

1. Add the McGill ROS-TCP-Connector fork (v0.7.0-mcgill.3 or later) to the project manifest. UPM packages cannot depend on git URLs, so it is not listed in `package.json`:
   `https://github.com/mcgill-robotics/ROS-TCP-Connector.git?path=/com.unity.robotics.ros-tcp-connector#v0.7.0-mcgill.3`
2. Add this package by git URL, pinned to a tag: `"com.ros2unity.sensors": "https://github.com/kaidalisohaib/ros2-unity-sensors.git#v1.1.0"`. To edit the package from a project, clone it into that project's `Packages/` folder; an embedded package there takes precedence over the manifest entry.
3. On URP, depth sensors work out of the box. The pass is injected from script. To make the dependency explicit, run **Ros2UnitySensors > Setup URP Depth Feature**, which adds `SensorDepthRendererFeature` to the active URP renderer(s).
4. To run the EditMode tests, add `"testables": ["com.ros2unity.sensors"]` to the project's `Packages/manifest.json`.

## Performance tuning

* Prefer compressed images. Raw rgb8 at 1280x720 and 15 Hz is about 41 MB/s.
* Start the ROS 2 endpoint with a larger socket buffer:
  ```bash
  ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p buffer_size:=4194304
  ```
* `CameraRenderManager.MaxCapturesPerFrame` spreads camera renders over frames.
* `SensorRuntime.CamerasEnabled = false` turns every camera off for physics-only runs.
