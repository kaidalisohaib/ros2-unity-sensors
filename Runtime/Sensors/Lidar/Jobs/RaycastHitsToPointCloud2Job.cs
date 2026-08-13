using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace Ros2UnitySensors.Sensors.Lidar.Jobs
{
    /// <summary>
    /// Burst job to convert RaycastHits directly into a PointCloud2 byte array.
    /// Eliminates intermediate structs and serialization overhead.
    /// Layout: 16 bytes per point [x (float32), y (float32), z (float32), intensity (float32)]
    /// </summary>
    [BurstCompile]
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

        // Output byte array for PointCloud2.Data
        // Length must be pointsNum * 16
        [NativeDisableParallelForRestriction]
        public NativeArray<byte> outputBytes;

        public void Execute(int index)
        {
            float distance = raycastHits[index].distance;
            float distanceNoised = distance + noises[index];
            
            // Check if valid hit
            bool isValid = (minRange < distance && distance < maxRange && 
                            minRange < distanceNoised && distanceNoised < maxRange);
            
            distance = isValid ? distanceNoised : 0;

            int directionIndex = (index + indexOffset) % localDirections.Length;
            float3 localDir = localDirections[directionIndex];

            // Local position of the point
            float3 position = localDir * distance;
            
            // Calculate intensity (inverse square law approximation)
            float intensity = (distance != 0) ? maxIntensity * sqrMinRange / (distance * distance) : 0;

            // Convert to ROS FLU (Forward Left Up)
            // Unity: X=Right, Y=Up, Z=Forward
            // ROS: X=Forward, Y=Left, Z=Up
            float3 fluPosition = new float3(position.z, -position.x, position.y);

            // Write directly into the byte array (16 bytes per point)
            int byteOffset = index * 16;
            WriteFloatToBytes(fluPosition.x, byteOffset);
            WriteFloatToBytes(fluPosition.y, byteOffset + 4);
            WriteFloatToBytes(fluPosition.z, byteOffset + 8);
            WriteFloatToBytes(intensity, byteOffset + 12);
        }

        // Helper to write float into byte array (Burst compatible, fast memory copy)
        private void WriteFloatToBytes(float value, int offset)
        {
            // Reinterpret float as uint to extract bytes
            uint bits = math.asuint(value);
            outputBytes[offset] = (byte)(bits & 0xFF);
            outputBytes[offset + 1] = (byte)((bits >> 8) & 0xFF);
            outputBytes[offset + 2] = (byte)((bits >> 16) & 0xFF);
            outputBytes[offset + 3] = (byte)((bits >> 24) & 0xFF);
        }
    }
}
