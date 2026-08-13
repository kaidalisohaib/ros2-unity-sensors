using ROS2;
using UnityEngine;
using rosgraph_msgs.msg;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Enforces the simulation's fixedDeltaTime and publishes to /clock.
    /// In ROS 2, nodes using 'use_sim_time' will synchronize with this clock.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class SimulationClock : MonoBehaviour
    {
        [Header("Time Configuration")]
        [SerializeField, Tooltip("Target physics update rate (Hz). Usually 50 or 100.")]
        private int _physicsRateHz = 50;
        
        [SerializeField, Tooltip("Time scale. 1.0 is real-time, 2.0 is 2x faster.")]
        [Min(0.1f)]
        private float _timeScale = 1.0f;

        [Header("ROS 2 Configuration")]
        [SerializeField, Tooltip("Publish to /clock topic?")]
        private bool _publishClock = true;

        private bool _isInitialized = false;
        private ROS2.INode _ros2Node;
        private IPublisher<rosgraph_msgs.msg.Clock> _clockPublisher;
        private rosgraph_msgs.msg.Clock _clockMsg;

        private void Awake()
        {
            // Enforce physics rate
            Time.fixedDeltaTime = 1.0f / Mathf.Max(1, _physicsRateHz);
            Time.timeScale = _timeScale;
        }

        private void Start()
        {
            if (!_publishClock) return;

            // Find the global ROS2Node using reflection to avoid hard dependency on Assembly-CSharp
            var ros2UnityType = System.Type.GetType("ROS2.ROS2UnityComponent, Assembly-CSharp");
            if (ros2UnityType != null)
            {
                var ros2Unity = FindAnyObjectByType(ros2UnityType);
                if (ros2Unity != null)
                {
                    var okMethod = ros2UnityType.GetMethod("Ok");
                    okMethod?.Invoke(ros2Unity, null); // Force DLL Load

                    var createNodeMethod = ros2UnityType.GetMethod("CreateNode", new System.Type[] { typeof(string) });
                    if (createNodeMethod != null)
                    {
                        object ros2NodeWrapper = createNodeMethod.Invoke(ros2Unity, new object[] { "simulation_clock_node_" + System.Guid.NewGuid().ToString("N").Substring(0, 8) });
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
                Debug.LogError("[SimulationClock] ROS2UnityComponent or ROS2Node not found. /clock will not be published.");
                _publishClock = false;
                return;
            }

            // Safe to instantiate ROS messages now
            _clockMsg = new rosgraph_msgs.msg.Clock();
            _clockMsg.Clock_ = Utils.RosTimeHelper.CreateStamp();
        }

        private void FixedUpdate()
        {
            if (!_publishClock || _ros2Node == null) return;

            // Wait for node to be valid
            if (!_isInitialized)
            {
                _clockPublisher = _ros2Node.CreatePublisher<rosgraph_msgs.msg.Clock>("clock", QosPresets.GetSensorDataQos());
                Debug.Log($"[SimulationClock] Publishing to /clock at {_physicsRateHz} Hz.");
                _isInitialized = true;
            }// Update timestamp using zero-allocation helper
            Utils.RosTimeHelper.UpdateStamp(_clockMsg.Clock_);
            
            _clockPublisher.Publish(_clockMsg);
        }

        private void OnValidate()
        {
            if (Application.isPlaying)
            {
                Time.fixedDeltaTime = 1.0f / Mathf.Max(1, _physicsRateHz);
                Time.timeScale = _timeScale;
            }
        }

        private void OnDestroy()
        {
            if (_ros2Node != null && _clockPublisher != null)
            {
                _ros2Node.RemovePublisher((IPublisherBase)_clockPublisher);
            }
        }
    }
}
