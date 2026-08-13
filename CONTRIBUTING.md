# Contributing to ROS2 Unity Sensors

## Coding Standards

### 1. Zero-Allocation Guidelines
- **No `new` in `FixedUpdate` or `Update`**: Pre-allocate all ROS 2 messages, arrays, and objects during `InitSensor()` or `Awake()`.
- **Structs over Classes**: Use structs for intermediate data to allocate on the stack rather than the heap.
- **AsyncGPUReadback**: Always use `AsyncGPUReadback` for retrieving texture data from the GPU. Never use `Texture2D.ReadPixels()` which blocks the main thread.
- **NativeArrays**: For Burst jobs, always use `NativeArray` and dispose of them correctly in `OnDestroy()`.
- **Time/Stamp**: Use `RosTimeHelper.UpdateStamp()` to update message timestamps without allocating a new `builtin_interfaces.msg.Time` object.

### 2. Dependency Management
- **No Singletons**: Sensors should not rely on global singletons (e.g. `GameManager`, `SimulationSettings`). All configuration should be exposed via the Inspector (`[SerializeField]`).
- **ros2cs References**: This package relies on `ros2-for-unity`. All scripts must be compiled within `Ros2UnitySensors.asmdef` which uses `overrideReferences: true` to link against the compiled `ros2cs` DLLs.

### 3. Physics & Determinism
- **FixedUpdate Only**: Physics-based sensors (IMU, DVL, GNSS, Lidar) must update exclusively in `FixedUpdate()` to remain synchronized with Unity's physics engine.
- **Time Accumulator**: Base classes use a while-loop accumulator to ensure no physics steps are missed if the configured sensor rate doesn't perfectly align with `fixedDeltaTime`.
- **Staggering**: Use `Ros2SensorBase`'s golden-ratio offset to prevent all sensors from publishing on the exact same frame and causing CPU spikes.

### 4. Coordinate Systems
- **Unity**: Left-Handed, Y-Up (Forward: +Z, Right: +X, Up: +Y)
- **ROS 2 (FLU)**: Right-Handed, Z-Up (Forward: +X, Left: +Y, Up: +Z)
- Use `RosConversions.cs` extension methods to convert vectors, quaternions, and matrices. Explicitly document any mathematical transforms.
