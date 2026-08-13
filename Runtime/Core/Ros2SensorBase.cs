using System;
using UnityEngine;
using ROS2;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Base class for all ROS 2 Sensors in Unity.
    /// Provides deterministic publishing loop and temporal staggering to prevent CPU frame spikes.
    /// </summary>
    /// <typeparam name="T">ROS 2 Message Type (must have a parameterless constructor)</typeparam>
    [DefaultExecutionOrder(10)]
    public abstract class Ros2SensorBase<T> : MonoBehaviour where T : Message, new()
    {
        [Header("ROS 2 Configuration")]
        [SerializeField, Tooltip("The ROS 2 topic name")]
        protected string _topicName = "sensor_data";

        [SerializeField, Tooltip("The TF frame ID for the sensor")]
        protected string _frameId = "sensor_link";

        [SerializeField, Tooltip("Publish rate in Hz")]
        [Min(1f)]
        protected float _publishRate = 30f;

        [SerializeField, Tooltip("If true, uses Best Effort (SensorData) QoS. If false, uses Reliable QoS.")]
        protected bool _useSensorQos = true;

        [SerializeField, Tooltip("Toggle sensor publishing")]
        protected bool _enabled = true;

        // Internal timing and state
        private float _timeAccumulator;
        private float _publishInterval;
        private static int _globalSensorCount = 0;
        private int _sensorId;
        private bool _isInitialized = false;

        // ROS 2 components
        protected ROS2.INode _ros2Node;
        protected IPublisher<T> _publisher;
        
        // Pre-allocated message
        protected T _msg;

        protected virtual void Awake()
        {
            _sensorId = _globalSensorCount++;
            UpdatePublishRateInterval();
            InitializeStaggeredOffset();
            // Message allocation and PreInitialize moved to Start() to ensure DLL paths are loaded
        }

        protected virtual void Start()
        {
            // Find the global ROS2Node using reflection to avoid hard dependency on Assembly-CSharp
            var ros2UnityType = System.Type.GetType("ROS2.ROS2UnityComponent, Assembly-CSharp");
            if (ros2UnityType != null)
            {
                var ros2Unity = FindAnyObjectByType(ros2UnityType);
                if (ros2Unity != null)
                {
                    // Calling Ok() forces LazyConstruct() to run, setting the absolutePath for Linux .so files
                    var okMethod = ros2UnityType.GetMethod("Ok");
                    okMethod?.Invoke(ros2Unity, null);

                    // Create the node using CreateNode(string name)
                    var createNodeMethod = ros2UnityType.GetMethod("CreateNode", new System.Type[] { typeof(string) });
                    if (createNodeMethod != null)
                    {
                        object ros2NodeWrapper = createNodeMethod.Invoke(ros2Unity, new object[] { gameObject.name + "_node_" + System.Guid.NewGuid().ToString("N").Substring(0, 8) });
                        if (ros2NodeWrapper != null)
                        {
                            var nodeField = ros2NodeWrapper.GetType().GetField("node", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                            if (nodeField != null)
                            {
                                _ros2Node = (ROS2.INode)nodeField.GetValue(ros2NodeWrapper);
                            }
                        }
                    }
                }
            }
            
            if (_ros2Node == null)
            {
                Debug.LogError($"[{GetType().Name}] Could not find ROS2UnityComponent or ROS2Node. Disabling sensor.");
                _enabled = false;
                return;
            }

            // NOW it is safe to instantiate ROS 2 messages
            _msg = new T();
            
            // Allow subclasses to perform pre-initialization
            PreInitialize();

            InitializeRos2();
        }

        protected virtual void FixedUpdate()
        {
            if (!_enabled || !_isInitialized || _ros2Node == null) return;

            _timeAccumulator += Time.fixedDeltaTime;

            // While loop handles cases where fixedDeltaTime > publishInterval
            while (_timeAccumulator >= _publishInterval)
            {
                SampleAndPublish();
                _timeAccumulator -= _publishInterval;
            }
        }

        private void InitializeRos2()
        {
            // Create the publisher with the appropriate QoS
            QualityOfServiceProfile qos = _useSensorQos ? QosPresets.GetSensorDataQos() : QosPresets.GetReliableQos();
            _publisher = _ros2Node.CreatePublisher<T>(_topicName, qos);

            // Call subclass initialization
            InitSensor();

            _isInitialized = true;
            Debug.Log($"[{GetType().Name}] Initialized ROS 2 publisher on topic '{_topicName}' at {_publishRate} Hz.");
        }

        /// <summary>
        /// Calculates a staggered starting offset for this sensor using the Golden Ratio.
        /// This ensures that if 100 sensors are in the scene running at 10Hz, they don't all 
        /// execute and publish on the exact same physics frame.
        /// </summary>
        private void InitializeStaggeredOffset()
        {
            int typeHash = GetType().Name.GetHashCode();
            // Golden ratio fractional part
            float seed = (_sensorId * 16777619 + typeHash) * 0.618033988749895f;
            float normalizedOffset = seed % 1.0f;
            if (normalizedOffset < 0) normalizedOffset += 1.0f;
            
            // Start the accumulator partway to the next publish interval
            _timeAccumulator = normalizedOffset * _publishInterval;
        }

        /// <summary>
        /// Updates the internal interval value when publish rate changes.
        /// </summary>
        protected void UpdatePublishRateInterval()
        {
            _publishRate = Mathf.Max(_publishRate, 0.1f);
            _publishInterval = 1f / _publishRate;
        }

        /// <summary>
        /// Called during Awake() before ROS2 is initialized.
        /// </summary>
        protected virtual void PreInitialize() { }

        /// <summary>
        /// Called when ROS2 has successfully initialized and the node/publisher are created.
        /// </summary>
        protected abstract void InitSensor();

        /// <summary>
        /// Called exactly at the _publishRate. Subclasses must sample data, populate _msg, and call _publisher.Publish(_msg).
        /// </summary>
        protected abstract void SampleAndPublish();

        /// <summary>
        /// Called on destruction for cleanup.
        /// </summary>
        protected virtual void OnSensorDestroy() { }

        protected virtual void OnDestroy()
        {
            if (_isInitialized)
            {
                OnSensorDestroy();
                
                if (_ros2Node != null && _publisher != null)
                {
                    _ros2Node.RemovePublisher((IPublisherBase)_publisher);
                }
            }
        }
    }
}
