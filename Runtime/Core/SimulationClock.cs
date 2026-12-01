using System.Collections;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Rosgraph;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Drives <see cref="SimClock"/> from fixed-step physics time and publishes rosgraph_msgs/Clock.
    /// Place exactly one in the scene. Time starts at 0 on every launch and is never persisted.
    ///
    /// Timing: SimClock advances right after each physics step (WaitForFixedUpdate), so
    /// FixedUpdate sensors stamp the state they read (time k*dt) and cameras rendered in
    /// LateUpdate stamp the post-step state ((k+1)*dt), which equals the last /clock sent.
    /// No stamp is ever ahead of /clock.
    /// </summary>
    [DefaultExecutionOrder(-1000)]
    [DisallowMultipleComponent]
    public class SimulationClock : MonoBehaviour
    {
        [Header("ROS")]
        [SerializeField] private bool _publishClock = true;
        [SerializeField] private string _topicName = "/clock";
        [SerializeField, Tooltip("Upper bound on the /clock publish rate (Hz). The clock still advances every physics step.")]
        private float _maxPublishRateHz = 200f;

        [Header("Physics time (optional)")]
        [SerializeField, Tooltip("If set, Awake overwrites Time.fixedDeltaTime and Time.timeScale. Leave off when the host app owns them.")]
        private bool _overridePhysicsTiming = false;
        [SerializeField, Min(1)] private int _physicsRateHz = 100;
        [SerializeField, Min(0.01f)] private float _timeScale = 1.0f;

        private RosTopicState _clockTopic;
        private MessagePool<ClockMsg> _clockPool;
        private long _lastPublishedNanos = long.MinValue;
        private static SimulationClock s_instance;
        private static readonly WaitForFixedUpdate s_waitForFixedUpdate = new WaitForFixedUpdate();

        public static SimulationClock Instance => s_instance;

        public bool PublishClock { get => _publishClock; set => _publishClock = value; }
        public float MaxPublishRateHz { get => _maxPublishRateHz; set => _maxPublishRateHz = Mathf.Max(0.1f, value); }

        public string TopicName
        {
            get => _topicName;
            set
            {
                if (_topicName == value) return;
                _topicName = value;
                if (_clockTopic != null) Register();
            }
        }

        private void Awake()
        {
            if (s_instance != null && s_instance != this)
            {
                Debug.LogWarning("[SimulationClock] A second SimulationClock was found and disabled. Keep one per scene.");
                enabled = false;
                return;
            }
            s_instance = this;
            SimClock.MarkDriven();

            if (_overridePhysicsTiming)
            {
                Time.fixedDeltaTime = 1.0f / Mathf.Max(1, _physicsRateHz);
                Time.timeScale = _timeScale;
            }
        }

        private void OnEnable()
        {
            if (s_instance == this) StartCoroutine(AfterPhysicsLoop());
        }

        private void Start()
        {
            if (s_instance != this) return;
            Register();
            PublishNow(); // t = 0
        }

        private void OnDestroy()
        {
            if (s_instance == this) s_instance = null;
        }

        private void Register()
        {
            var ros = ROSConnection.GetOrCreateInstance();
            _clockTopic = ros.RegisterPublisher<ClockMsg>(_topicName);
            _clockPool ??= new MessagePool<ClockMsg>(8);
            _clockTopic.SetMessagePool(_clockPool);
        }

        private IEnumerator AfterPhysicsLoop()
        {
            while (true)
            {
                yield return s_waitForFixedUpdate;
                if (s_instance != this) yield break;
                SimClock.AdvanceStep(Time.fixedDeltaTime);
                PublishNow();
            }
        }

        private void PublishNow()
        {
            if (!_publishClock || _clockTopic == null || !SensorRuntime.CanPublish) return;

            long now = SimClock.Nanoseconds;
            long minGap = (long)(1e9 / Mathf.Max(0.1f, _maxPublishRateHz)) - 1000; // 1 us tolerance
            if (_lastPublishedNanos != long.MinValue && now - _lastPublishedNanos < minGap) return;
            _lastPublishedNanos = now;

            ClockMsg msg = _clockPool.GetOrCreateMessage();
            if (msg.clock == null) msg.clock = new RosMessageTypes.BuiltinInterfaces.TimeMsg();
            SimClock.ToTimeMsg(now, msg.clock);
            _clockTopic.Publish(msg);
        }
    }
}
