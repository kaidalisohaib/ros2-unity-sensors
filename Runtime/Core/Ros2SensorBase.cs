using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Non-generic base for all sensors: the runtime-configurable surface every sensor shares.
    /// All properties can be set from code before or after Start (e.g. from a JSON config right
    /// after AddComponent). Setting <see cref="TopicName"/> after Start re-advertises the topics.
    /// </summary>
    public abstract class Ros2SensorBase : MonoBehaviour
    {
        [Header("ROS 2")]
        [SerializeField] protected string _topicName = "/sensor_data";
        [SerializeField] protected string _frameId = "sensor_link";
        [SerializeField, Range(0.1f, 1000f)] protected float _publishRate = 30f;
        [SerializeField] protected bool _enabled = true;
        [SerializeField, Tooltip("Added to the sensor's stable id when deriving its noise stream from SensorRandom.GlobalSeed.")]
        protected int _seedOffset = 0;

        public string TopicName
        {
            get => _topicName;
            set
            {
                if (_topicName == value) return;
                _topicName = value;
                OnTopicNameChanged();
            }
        }

        public string FrameId { get => _frameId; set => _frameId = value; }

        public float PublishRate
        {
            get => _publishRate;
            set
            {
                _publishRate = Mathf.Clamp(value, 0.1f, 1000f);
                OnPublishRateChanged();
            }
        }

        /// <summary>When false the sensor neither samples nor publishes.</summary>
        public bool Enabled { get => _enabled; set => _enabled = value; }

        public int SeedOffset
        {
            get => _seedOffset;
            set
            {
                _seedOffset = value;
                OnSeedChanged();
            }
        }

        protected virtual void OnTopicNameChanged() { }
        protected virtual void OnPublishRateChanged() { }
        protected virtual void OnSeedChanged() { }

#if UNITY_EDITOR
        public abstract string GetMessageType();
#endif
    }

    /// <summary>
    /// Base class for a sensor that publishes a message type T.
    /// - Publishes from FixedUpdate with a drift-free accumulator (sample k at k / rate).
    /// - Gated on <see cref="SensorRuntime.CanPublish"/>: sampling continues while disconnected
    ///   (bias states and visualisers keep running), messages are not queued.
    /// - Pooled messages (MessagePool) and a seeded per-sensor noise stream (<see cref="Rng"/>).
    /// - Stamps come from <see cref="SimClock"/>.
    /// Subclass hooks: PreInitialize, InitSensor, RegisterPublishers, SampleAndPublish, OnReseeded, OnSensorDestroy.
    /// </summary>
    [DefaultExecutionOrder(10)]
    public abstract class Ros2SensorBase<T> : Ros2SensorBase where T : Message, new()
    {
        protected double _timeAccumulator;
        protected double _publishInterval;
        protected bool _isInitialized;

        protected RosTopicState _rosTopic;
        protected MessagePool<T> _messagePool;

        private SensorRng _rng;
        private bool _warnedRate;

        /// <summary>This sensor's seeded noise stream.</summary>
        protected SensorRng Rng => _rng ??= SensorRandom.CreateStream(StableSensorId);

        /// <summary>
        /// Run-stable id used to derive the noise stream: hash of the type name and topic, plus SeedOffset.
        /// Override for sensors that share a topic name.
        /// </summary>
        public virtual int StableSensorId => SensorRandom.StableId(GetType().Name + "|" + _topicName) + _seedOffset;

        public bool IsInitialized => _isInitialized;

        protected virtual void Awake()
        {
            _publishRate = Mathf.Max(_publishRate, 0.1f);
            _publishInterval = 1.0 / _publishRate;
        }

        protected virtual void Start()
        {
            _publishInterval = 1.0 / _publishRate;
            // Stagger the first sample with a golden-ratio phase derived from the stable id,
            // so sensors on the same rate do not all fire on the same step.
            double phase = ((uint)StableSensorId * 0.618033988749895) % 1.0;
            _timeAccumulator = phase * _publishInterval;

            _rng = SensorRandom.CreateStream(StableSensorId);
            SensorRandom.Reseeded += HandleReseeded;

            int poolCapacity = Mathf.Max(10, Mathf.CeilToInt(_publishRate * 0.25f));
            _messagePool = new MessagePool<T>(poolCapacity);

            PreInitialize();
            RegisterPublishers();
            InitSensor();
            _isInitialized = true;
        }

        /// <summary>
        /// Advertise every topic of this sensor. The base advertises <see cref="Ros2SensorBase.TopicName"/>
        /// with type T. Subclasses call base and add their secondary topics. Called again if the topic changes.
        /// </summary>
        protected virtual void RegisterPublishers()
        {
            _rosTopic = Advertise(_topicName, _messagePool);
        }

        /// <summary>Advertise a topic (or reuse an existing publisher) and attach a message pool.</summary>
        protected static RosTopicState Advertise<TM>(string topic, MessagePool<TM> pool) where TM : Message, new()
        {
            if (string.IsNullOrEmpty(topic)) return null;
            var ros = ROSConnection.GetOrCreateInstance();
            RosTopicState state = ros.GetOrCreateTopic(topic, MessageRegistry.GetRosMessageName<TM>());
            if (!state.IsPublisher) state = ros.RegisterPublisher<TM>(topic);
            if (pool != null) state.SetMessagePool(pool);
            return state;
        }

        /// <summary>Hand a message to the connector if publishing is allowed, otherwise recycle it.</summary>
        protected static bool TryPublish<TM>(RosTopicState topic, MessagePool<TM> pool, TM msg) where TM : Message, new()
        {
            if (msg == null) return false;
            if (topic != null && SensorRuntime.CanPublish)
            {
                topic.Publish(msg);
                return true;
            }
            pool?.AddMessage(msg);
            return false;
        }

        /// <summary>Publish on the main topic (gated).</summary>
        protected bool Publish(T msg) => TryPublish(_rosTopic, _messagePool, msg);

        protected override void OnTopicNameChanged()
        {
            if (_isInitialized) RegisterPublishers();
        }

        protected override void OnPublishRateChanged()
        {
            _publishInterval = 1.0 / _publishRate;
        }

        protected override void OnSeedChanged()
        {
            if (_isInitialized) HandleReseeded();
        }

        private void HandleReseeded()
        {
            _rng = SensorRandom.CreateStream(StableSensorId);
            OnReseeded();
        }

        protected virtual void FixedUpdate()
        {
            if (!_enabled || !_isInitialized) return;

            _timeAccumulator += Time.fixedDeltaTime;
            if (_timeAccumulator + 1e-9 < _publishInterval) return;

            _timeAccumulator -= _publishInterval;
            if (_timeAccumulator >= _publishInterval)
            {
                // Rate above the physics rate: one sample per step at most, drop the backlog.
                if (!_warnedRate)
                {
                    _warnedRate = true;
                    Debug.LogWarning($"[{GetType().Name}] {_topicName}: publish rate {_publishRate} Hz is above the physics rate " +
                                     $"{1f / Time.fixedDeltaTime:F0} Hz; publishing once per physics step.");
                }
                _timeAccumulator = 0;
            }
            SampleAndPublish();
        }

        /// <summary>Called once before topics are advertised (resolve references, allocate buffers).</summary>
        protected virtual void PreInitialize() { }
        /// <summary>Called once after topics are advertised.</summary>
        protected virtual void InitSensor() { }
        /// <summary>Take one sample and publish it (use <see cref="Publish"/> / TryPublish so gating applies).</summary>
        protected abstract void SampleAndPublish();
        /// <summary>Called after the global seed (or SeedOffset) changed; reset noise state here.</summary>
        protected virtual void OnReseeded() { }
        protected virtual void OnSensorDestroy() { }

        protected virtual void OnDestroy()
        {
            SensorRandom.Reseeded -= HandleReseeded;
            if (_isInitialized) OnSensorDestroy();
        }

#if UNITY_EDITOR
        public override string GetMessageType()
        {
            var dummyMsg = new T();
            return dummyMsg.RosMessageName;
        }
#endif
    }
}
