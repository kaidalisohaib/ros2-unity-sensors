# Contributing to ROS2 Unity Sensors

## Coding Standards

### 1. Zero-Allocation Guidelines
- **No `new` in `FixedUpdate` or `Update`**: Pre-allocate all ROS 2 messages, arrays, and objects during `InitSensor()` or `Awake()`.
- **Structs over Classes**: Use structs for intermediate data to allocate on the stack rather than the heap.
- **AsyncGPUReadback**: Always use `AsyncGPUReadback` for retrieving texture data from the GPU. Never use `Texture2D.ReadPixels()` which blocks the main thread.
- **NativeArrays**: For Burst jobs, always use `NativeArray` and dispose of them correctly in `OnDestroy()`.
- **Time/Stamp**: Use `SimClock.Stamp(header)` (fixed-step sim time, zero allocation). Never stamp from `Time.time`.

### 2. Dependency Management
- **No app singletons**: Sensors must not depend on host-app globals (e.g. `GameManager`). Configuration is `[SerializeField]` fields with matching public properties, settable from code at runtime. The only package-level statics are `SimClock`, `GeoReference`, `SensorRandom`, `SensorRuntime` and `CameraRenderManager`.
- **Transport**: The package uses the McGill ROS-TCP-Connector fork (`MessagePool`, `RosTopicState.SetMessagePool`, `CompressedImageMsg.dataLength`). Publish through `Publish` / `TryPublish` in `Ros2SensorBase` so connection gating applies.
- **Render pipelines**: URP code goes under `#if USING_URP`, HDRP under `#if USING_HDRP` (both set by `versionDefines`), so the package compiles with either or neither.
- **Noise**: Draw from the sensor's own `Rng` stream (seeded from `SensorRandom.GlobalSeed`), never from `UnityEngine.Random`. Put pure math in `Runtime/Numerics` (no UnityEngine) and test it in `Tests/Editor`.

### 3. Physics & Determinism
- **FixedUpdate Only**: Physics-based sensors (IMU, DVL, GNSS, Lidar) must update exclusively in `FixedUpdate()` to remain synchronized with Unity's physics engine.
- **Time Accumulator**: Base classes subtract the period (drift-free) and sample at most once per physics step. Cameras are scheduled in sim time by `CameraRenderManager`.
- **Staggering**: Use `Ros2SensorBase`'s golden-ratio offset to prevent all sensors from publishing on the exact same frame and causing CPU spikes.

### 4. Coordinate Systems
- **Unity**: Left-Handed, Y-Up (Forward: +Z, Right: +X, Up: +Y)
- **ROS 2 (FLU)**: Right-Handed, Z-Up (Forward: +X, Left: +Y, Up: +Z)
- Use `RosConversions.cs` extension methods to convert vectors, quaternions, and matrices. Explicitly document any mathematical transforms.
