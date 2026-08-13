using System.Collections.Generic;
using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Implements a time-stamped Ring Buffer / Queue that records a Rigidbody's state.
    /// Simulates sensor latency and implements Zero-Order Hold acoustic throttling for DVL.
    /// </summary>
    [DefaultExecutionOrder(-75)]
    public class SensorDelayBuffer : MonoBehaviour
    {
        [Header("Latency Buffer Settings")]
        [Tooltip("Sensor latency delay in seconds (e.g., 0.15 for 150ms delay)")]
        public float delayTime = 0.15f;

        private Rigidbody _rb;
        private List<RigidbodyStateSample> _buffer = new List<RigidbodyStateSample>();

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
            _buffer.Clear();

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
            PruneBuffer(Time.time);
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

            _buffer.Add(sample);
        }

        private void PruneBuffer(float currentTime)
        {
            while (_buffer.Count > 1 && (currentTime - _buffer[0].timestamp) > 2.0f)
            {
                _buffer.RemoveAt(0);
            }
        }

        public RigidbodyStateSample GetDelayedState(float delaySeconds = -1f)
        {
            if (delaySeconds < 0f) delaySeconds = delayTime;

            if (_buffer.Count == 0)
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

            float targetTime = Time.time - delaySeconds;
            int bestIndex = 0;
            float minDiff = Mathf.Abs(_buffer[0].timestamp - targetTime);

            for (int i = 1; i < _buffer.Count; i++)
            {
                float diff = Mathf.Abs(_buffer[i].timestamp - targetTime);
                if (diff < minDiff)
                {
                    minDiff = diff;
                    bestIndex = i;
                }
                else break;
            }

            return _buffer[bestIndex];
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
