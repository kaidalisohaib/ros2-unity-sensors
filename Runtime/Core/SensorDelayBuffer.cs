using System.Collections.Generic;
using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Store the Rigidbody state history in a ring buffer.
    /// This buffer simulates sensor latency.
    /// 
    /// Architecture Note:
    /// This centralized buffer prevents memory overflow.
    /// Child sensors query this buffer instead of storing their own history.
    /// The child sensors transform the historical world state into their local frames.
    /// </summary>
    [DefaultExecutionOrder(-75)]
    public class SensorDelayBuffer : MonoBehaviour
    {
        [Header("Latency Buffer Settings")]
        [Tooltip("Set the sensor delay in seconds.")]
        public float delayTime = 0.15f;

        private const int BUFFER_SIZE = 128; // ~2.5 seconds at 50Hz
        private RigidbodyStateSample[] _ringBuffer = new RigidbodyStateSample[BUFFER_SIZE];
        private int _headIndex = 0;
        private int _count = 0;

        private Rigidbody _rb;
        private Vector3 _lastVelocity;

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
        }

        public static SensorDelayBuffer GetOrCreate(Rigidbody targetRb)
        {
            if (targetRb == null) return null;
            var buf = targetRb.GetComponent<SensorDelayBuffer>();
            if (buf == null)
            {
                buf = targetRb.gameObject.AddComponent<SensorDelayBuffer>();
            }
            return buf;
        }

        public void ResetState()
        {
            _count = 0;
            _headIndex = 0;

            if (_rb != null)
            {
                _lastVelocity = _rb.linearVelocity;
                RecordSample(Time.time);
            }
        }

        private void FixedUpdate()
        {
            if (_rb == null) return;
            RecordSample(Time.time);
        }

        private void RecordSample(float currentTime)
        {
            Vector3 currentVelocity = _rb.linearVelocity;
            Vector3 accel = (currentVelocity - _lastVelocity) / Time.fixedDeltaTime;
            _lastVelocity = currentVelocity;

            var sample = new RigidbodyStateSample
            {
                timestamp = currentTime,
                position = _rb.position,
                linearVelocity = currentVelocity,
                rotation = _rb.rotation,
                angularVelocity = _rb.angularVelocity,
                linearAcceleration = accel
            };

            _headIndex = (_headIndex + 1) % BUFFER_SIZE;
            _ringBuffer[_headIndex] = sample;
            if (_count < BUFFER_SIZE) _count++;
        }

        public RigidbodyStateSample GetDelayedState(float delaySeconds = -1f)
        {
            if (delaySeconds < 0f) delaySeconds = delayTime;

            if (_count == 0)
            {
                if (_rb != null)
                {
                    return new RigidbodyStateSample
                    {
                        timestamp = Time.time,
                        position = _rb.position,
                        linearVelocity = _rb.linearVelocity,
                        rotation = _rb.rotation,
                        angularVelocity = _rb.angularVelocity,
                        linearAcceleration = Vector3.zero
                    };
                }
                return new RigidbodyStateSample { rotation = Quaternion.identity };
            }

            // Calculate the target index directly. This prevents search loops.
            int framesAgo = Mathf.Clamp(Mathf.RoundToInt(delaySeconds / Time.fixedDeltaTime), 0, _count - 1);
            int targetIndex = (_headIndex - framesAgo + BUFFER_SIZE) % BUFFER_SIZE;
            
            return _ringBuffer[targetIndex];
        }

        public Vector3 GetDelayedVelocityAtLocalOffset(Vector3 localSensorOffset, float delaySeconds = -1f)
        {
            var sample = GetDelayedState(delaySeconds);
            Vector3 r = sample.rotation * localSensorOffset;
            return sample.linearVelocity + Vector3.Cross(sample.angularVelocity, r);
        }
    }

    public struct RigidbodyStateSample
    {
        public float timestamp;
        public Vector3 position;
        public Vector3 linearVelocity;
        public Quaternion rotation;
        public Vector3 angularVelocity;
        public Vector3 linearAcceleration;
    }
}
