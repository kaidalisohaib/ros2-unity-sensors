using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Rosgraph;

namespace Ros2UnitySensors.Core
{
    [DefaultExecutionOrder(-100)]
    public class SimulationClock : MonoBehaviour
    {
        [Header("Time Configuration")]
        [SerializeField] private int _physicsRateHz = 50;
        [SerializeField, Min(0.1f)] private float _timeScale = 1.0f;
        [Header("ROS 2 Configuration")]
        [SerializeField] private bool _publishClock = true;

        private RosTopicState _clockTopic;
        private MessagePool<ClockMsg> _clockPool;

        private void Awake()
        {
            Time.fixedDeltaTime = 1.0f / Mathf.Max(1, _physicsRateHz);
            Time.timeScale = _timeScale;
        }

        private void Start()
        {
            if (!_publishClock) return;
            _clockTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<ClockMsg>("/clock");
            _clockPool = new MessagePool<ClockMsg>(5);
            _clockTopic.SetMessagePool(_clockPool);
        }

        private void FixedUpdate()
        {
            if (!_publishClock || _clockTopic == null) return;

            ClockMsg msg = _clockPool.GetOrCreateMessage();
            if (msg.clock == null) msg.clock = new RosMessageTypes.BuiltinInterfaces.TimeMsg();
            
            Utils.RosTimeHelper.UpdateStamp(msg.clock);
            _clockTopic.Publish(msg);
        }
    }
}
