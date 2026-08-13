using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace Ros2UnitySensors.Sensors.Lidar.Jobs
{
    /// <summary>
    /// Burst job to transform local beam directions into global RaycastCommands.
    /// </summary>
    [BurstCompile]
    public struct UpdateRaycastCommandsJob : IJobParallelFor
    {
        [ReadOnly] public float3 origin;
        [ReadOnly] public quaternion rotation;
        [ReadOnly] public float maxRange;
        [ReadOnly] public QueryParameters queryParameters;
        [ReadOnly] public NativeArray<float3> localDirections;
        [ReadOnly] public int indexOffset;
        
        [WriteOnly] public NativeArray<RaycastCommand> commands;

        public void Execute(int index)
        {
            int directionIndex = (index + indexOffset) % localDirections.Length;
            float3 globalDir = math.mul(rotation, localDirections[directionIndex]);
            
            commands[index] = new RaycastCommand(origin, math.normalize(globalDir), queryParameters, maxRange);
        }
    }
}
