using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Tf2;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Core
{
    [System.Serializable]
    public class TfMapping
    {
        [Tooltip("The parent frame ID. Leave empty to inherit the Base Frame ID.")]
        public string parentFrameId;
        public UnityEngine.Transform sensorTransform;
        public string childFrameId;
    }

    /// <summary>
    /// Publish tf2_msgs/TFMessage for the sensors.
    /// Disable this script if an external package provides the TF.
    /// </summary>
    [DefaultExecutionOrder(15)]
    public class TfBroadcaster : MonoBehaviour
    {
        [Header("TF Configuration")]
        [SerializeField, Tooltip("Disable this if the robot_state_publisher provides the TF.")]
        private bool _publishTf = true;
        
        [SerializeField, Tooltip("Set the parent frame ID.")]
        private string _baseFrameId = "base_link";
        
        [SerializeField, Tooltip("Set the publish rate in Hz.")]
        private float _publishRate = 50f;

        [Header("Sensor Transforms")]
        [SerializeField]
        private TfMapping[] _transforms;

        private RosTopicState _tfTopic;
        private MessagePool<TFMessageMsg> _tfPool;
        private float _timeAccumulator;
        private float _publishInterval;
        private readonly RosMessageTypes.BuiltinInterfaces.TimeMsg _stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg();

        private void Awake()
        {
            _publishInterval = 1f / Mathf.Max(0.1f, _publishRate);
        }

        private void Start()
        {
            if (!_publishTf) return;

            _tfTopic = ROSConnection.GetOrCreateInstance().RegisterPublisher<TFMessageMsg>("/tf");
            _tfPool = new MessagePool<TFMessageMsg>(5);
            _tfTopic.SetMessagePool(_tfPool);
        }

        private void FixedUpdate()
        {
            if (!_publishTf || _tfTopic == null || _transforms == null || _transforms.Length == 0) return;

            _timeAccumulator += Time.fixedDeltaTime;
            if (_timeAccumulator >= _publishInterval)
            {
                // Subtract the period (drift-free); drop the backlog if we fell behind.
                _timeAccumulator -= _publishInterval;
                if (_timeAccumulator >= _publishInterval) _timeAccumulator = 0f;
                if (SensorRuntime.CanPublish) PublishTf();
            }
        }

        private void PublishTf()
        {
            var msg = _tfPool.GetOrCreateMessage();
            SimClock.Stamp(_stamp);
            if (msg.transforms == null || msg.transforms.Length != _transforms.Length)
            {
                msg.transforms = new TransformStampedMsg[_transforms.Length];
                for (int i = 0; i < _transforms.Length; i++)
                {
                    msg.transforms[i] = new TransformStampedMsg
                    {
                        header = new HeaderMsg(),
                        transform = new TransformMsg
                        {
                            translation = new Vector3Msg(),
                            rotation = new QuaternionMsg()
                        }
                    };
                }
            }

            for (int i = 0; i < _transforms.Length; i++)
            {
                var mapping = _transforms[i];
                if (mapping.sensorTransform == null) continue;

                var transformMsg = msg.transforms[i];
                
                // Set the correct frame IDs.
                transformMsg.header.frame_id = string.IsNullOrEmpty(mapping.parentFrameId) ? _baseFrameId : mapping.parentFrameId;
                transformMsg.child_frame_id = mapping.childFrameId;

                // One stamp for the whole message.
                if (transformMsg.header.stamp == null) transformMsg.header.stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg();
                SimClock.CopyTime(_stamp, transformMsg.header.stamp);

                // Convert the local position to the ROS FLU frame.
                Vector3 localPos = mapping.sensorTransform.localPosition;
                transformMsg.transform.translation.x = localPos.z;
                transformMsg.transform.translation.y = -localPos.x;
                transformMsg.transform.translation.z = localPos.y;

                // Convert the local rotation to the ROS FLU frame.
                Quaternion localRot = mapping.sensorTransform.localRotation;
                transformMsg.transform.rotation.x = -localRot.z;
                transformMsg.transform.rotation.y = localRot.x;
                transformMsg.transform.rotation.z = -localRot.y;
                transformMsg.transform.rotation.w = localRot.w;
            }

            _tfTopic.Publish(msg);
        }
    }
}
