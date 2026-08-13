using ROS2;
using UnityEngine;
using tf2_msgs.msg;
using geometry_msgs.msg;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Core
{
    [System.Serializable]
    public class TfMapping
    {
        public UnityEngine.Transform sensorTransform;
        public string childFrameId;
    }

    /// <summary>
    /// Publishes tf2_msgs/TFMessage for sensors attached to a robot.
    /// Can be disabled if a robot description package is providing TF externally.
    /// </summary>
    [DefaultExecutionOrder(15)]
    public class TfBroadcaster : MonoBehaviour
    {
        [Header("TF Configuration")]
        [SerializeField, Tooltip("Disable this if your robot_state_publisher handles TF")]
        private bool _publishTf = true;
        
        [SerializeField, Tooltip("The base frame ID (parent)")]
        private string _baseFrameId = "base_link";
        
        [SerializeField, Tooltip("Rate in Hz to publish dynamic transforms")]
        private float _publishRate = 50f;

        [Header("Sensor Transforms")]
        [SerializeField]
        private TfMapping[] _transforms;

        private ROS2.INode _ros2Node;
        private IPublisher<TFMessage> _tfPublisher;
        private TFMessage _tfMsg;
        private float _timeAccumulator;
        private float _publishInterval;
        private bool _isInitialized = false;

        private void Awake()
        {
            _publishInterval = 1f / Mathf.Max(0.1f, _publishRate);
        }

        private void Start()
        {
            if (!_publishTf) return;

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
                        object ros2NodeWrapper = createNodeMethod.Invoke(ros2Unity, new object[] { "tf_broadcaster_node_" + System.Guid.NewGuid().ToString("N").Substring(0, 8) });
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
                Debug.LogError("[TfBroadcaster] ROS2UnityComponent or ROS2Node not found. /tf will not be published.");
                _publishTf = false;
                return;
            }

            // Safe to instantiate ROS messages now
            _tfMsg = new TFMessage();
            if (_transforms != null && _transforms.Length > 0)
            {
                _tfMsg.Transforms = new TransformStamped[_transforms.Length];
                for (int i = 0; i < _transforms.Length; i++)
                {
                    _tfMsg.Transforms[i] = new TransformStamped();
                    _tfMsg.Transforms[i].Header = new std_msgs.msg.Header();
                    _tfMsg.Transforms[i].Header.Frame_id = _baseFrameId;
                    _tfMsg.Transforms[i].Child_frame_id = _transforms[i].childFrameId;
                    _tfMsg.Transforms[i].Transform = new geometry_msgs.msg.Transform();
                }
            }
        }

        private void FixedUpdate()
        {
            if (!_publishTf || _transforms == null || _transforms.Length == 0 || _ros2Node == null) return;

            if (!_isInitialized)
            {
                _tfPublisher = _ros2Node.CreatePublisher<TFMessage>("tf", QosPresets.GetTfStaticQos());
                _isInitialized = true;
            }

            _timeAccumulator += Time.fixedDeltaTime;
            if (_timeAccumulator >= _publishInterval)
            {
                PublishTf();
                _timeAccumulator = 0; // Simple reset for TF
            }
        }

        private void PublishTf()
        {
            var stamp = RosTimeHelper.CreateStamp();
            RosTimeHelper.UpdateStamp(stamp);

            for (int i = 0; i < _transforms.Length; i++)
            {
                var tfMapping = _transforms[i];
                if (tfMapping.sensorTransform == null) continue;

                var tStamped = _tfMsg.Transforms[i];
                tStamped.Header.Stamp = stamp;

                // We need the local position/rotation relative to this GameObject (base_link)
                // We calculate this by inversing the base transform against the sensor world transform
                UnityEngine.Vector3 localPos = transform.InverseTransformPoint(tfMapping.sensorTransform.position);
                UnityEngine.Quaternion localRot = UnityEngine.Quaternion.Inverse(transform.rotation) * tfMapping.sensorTransform.rotation;

                // Convert to ROS FLU
                tStamped.Transform.Translation = new geometry_msgs.msg.Vector3
                {
                    X = localPos.z,
                    Y = -localPos.x,
                    Z = localPos.y
                };

                tStamped.Transform.Rotation = localRot.ToFluRotation();
            }

            _tfPublisher.Publish(_tfMsg);
        }

        private void OnDestroy()
        {
            if (_ros2Node != null && _tfPublisher != null)
            {
                _ros2Node.RemovePublisher((IPublisherBase)_tfPublisher);
            }
        }
    }
}
