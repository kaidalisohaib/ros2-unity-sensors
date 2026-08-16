using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace Ros2UnitySensors.Sensors.Lidar.Jobs
{
    /// <summary>
    /// Convert RaycastHits into a PointCloud2 byte array.
    /// This prevents memory allocations.
    /// Layout: 16 bytes per point.
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance, FloatMode = FloatMode.Fast, FloatPrecision = FloatPrecision.Low)]
    public struct RaycastHitsToPointCloud2Job : IJobParallelFor
    {
        [ReadOnly] public float minRange;
        [ReadOnly] public float sqrMinRange;
        [ReadOnly] public float maxRange;
        [ReadOnly] public float maxIntensity;
        [ReadOnly] public NativeArray<float3> localDirections;
        [ReadOnly] public int indexOffset;
        [ReadOnly] public NativeArray<RaycastHit> raycastHits;
        [ReadOnly] public NativeArray<float> noises;

        // Define the output byte array.
        // The length must equal the number of points multiplied by 16.
        [NativeDisableParallelForRestriction]
        public NativeArray<PointXYZI_Raw> outputPoints;

        public void Execute(int index)
        {
            float distance = raycastHits[index].distance;
            float distanceNoised = distance + noises[index];
            
            // Check if the hit is valid.
            bool isValid = (minRange < distance && distance < maxRange && 
                            minRange < distanceNoised && distanceNoised < maxRange);
            
            distance = isValid ? distanceNoised : 0;

            int directionIndex = (index + indexOffset) % localDirections.Length;
            float3 localDir = localDirections[directionIndex];

            // Calculate the local position.
            float3 position = localDir * distance;
            
            // Calculate the intensity.
            float intensity = (distance != 0) ? maxIntensity * sqrMinRange / (distance * distance) : 0;

            // Convert the position to the ROS frame.
            float3 fluPosition = new float3(position.z, -position.x, position.y);

            // Write the data.
            outputPoints[index] = new PointXYZI_Raw
            {
                x = fluPosition.x,
                y = fluPosition.y,
                z = fluPosition.z,
                intensity = intensity
            };
        }
    }
    
    [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
    public struct PointXYZI_Raw
    {
        public float x;
        public float y;
        public float z;
        public float intensity;
    }
}
