using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Non-generic base class to allow custom Inspector styling across all sensors.
    /// </summary>
    public abstract class Ros2SensorBase : MonoBehaviour
    {
#if UNITY_EDITOR
        public abstract string GetMessageType();
#endif
    }

    /// <summary>
    /// Provide a base class for all Unity ROS 2 sensors.
    /// Distribute publishing schedules to prevent CPU spikes.
    /// Initialize publishers and zero-allocation MessagePools.
    /// </summary>
    [DefaultExecutionOrder(10)]
    public abstract class Ros2SensorBase<T> : Ros2SensorBase where T : Message, new()
    {
        [Header("ROS 2 TCP Configuration")]
        [SerializeField] protected string _topicName = "/sensor_data";
        [SerializeField] protected string _frameId = "sensor_link";
        [SerializeField, Range(0.1f, 1000f)] protected float _publishRate = 30f;
        [SerializeField] protected bool _enabled = true;

        protected float _timeAccumulator;
        protected float _publishInterval;
        protected static int _globalSensorCount = 0;
        protected int _sensorId;
        protected bool _isInitialized = false;

        protected RosTopicState _rosTopic;
        protected MessagePool<T> _messagePool;

        protected virtual void Awake()
        {
            _sensorId = _globalSensorCount++;
            _publishRate = Mathf.Max(_publishRate, 0.1f);
            _publishInterval = 1f / _publishRate;

            // Use double precision. This prevents data loss for large hash integers.
            double typeHash = Math.Abs(GetType().Name.GetHashCode());
            double seed = (_sensorId + typeHash * 0.0001) * 0.618033988749895;
            double normalizedOffset = seed - Math.Floor(seed);
            
            _timeAccumulator = (float)(normalizedOffset * _publishInterval);
        }

        protected virtual void Start()
        {
            _rosTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<T>(_topicName);
            
            // Scale the pool capacity. This prevents GC spikes if the TCP thread stalls.
            int poolCapacity = Mathf.Max(10, Mathf.CeilToInt(_publishRate * 0.25f));
            _messagePool = new MessagePool<T>(poolCapacity);
            
            _rosTopic.SetMessagePool(_messagePool);

            PreInitialize();
            InitSensor();
            _isInitialized = true;
        }

        protected virtual void FixedUpdate()
        {
            if (!_enabled || !_isInitialized || _rosTopic == null) return;

            _timeAccumulator += Time.fixedDeltaTime;
            while (_timeAccumulator >= _publishInterval)
            {
                SampleAndPublish();
                _timeAccumulator -= _publishInterval;
            }
        }

        protected virtual void PreInitialize() { }
        protected abstract void InitSensor();
        protected abstract void SampleAndPublish();
        protected virtual void OnSensorDestroy() { }

        protected virtual void OnDestroy()
        {
            if (_isInitialized) OnSensorDestroy();
        }

#if UNITY_EDITOR
        public override string GetMessageType()
        {
            // MessageRegistry may not be initialized in Edit Mode. 
            // Instantiate a dummy message to safely read the constant name.
            var dummyMsg = new T();
            return dummyMsg.RosMessageName;
        }
#endif
    }
}
