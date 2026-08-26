using UnityEngine;
using RosMessageTypes.Nav;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Publish the ground-truth odometry of a Rigidbody.
    /// Use this for debugging navigation and control stacks.
    /// </summary>
    public class OdometrySensor : Ros2SensorBase<OdometryMsg>
    {
        [Header("Odometry Configuration")]
        [SerializeField, Tooltip("Set the Rigidbody. The script looks on this object or parents if null.")]
        private Rigidbody _targetRigidbody;
        
        [SerializeField, Tooltip("Set the frame ID of the global odom frame.")]
        private string _odomFrameId = "odom";
        
        // Store the initial state.
        private Vector3 _initialPosition;
        private Quaternion _initialRotationInverse;

        public Vector3 LastLinearVelocity { get; private set; }
        public Vector3 LastAngularVelocity { get; private set; }

        protected override void PreInitialize()
        {
            if (_targetRigidbody == null)
            {
                _targetRigidbody = GetComponentInParent<Rigidbody>();
            }

            if (_targetRigidbody != null)
            {
                _initialPosition = _targetRigidbody.position;
                _initialRotationInverse = Quaternion.Inverse(_targetRigidbody.rotation);
            }
        }

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        protected override void FixedUpdate()
        {
            if (_targetRigidbody != null && _targetRigidbody.IsSleeping())
            {
                _targetRigidbody.WakeUp();
            }
            base.FixedUpdate();
        }

        protected override void SampleAndPublish()
        {
            if (_targetRigidbody == null) return;

            // Calculate the relative position and orientation.
            Vector3 relativePos = _initialRotationInverse * (_targetRigidbody.position - _initialPosition);
            Quaternion relativeRot = _initialRotationInverse * _targetRigidbody.rotation;

            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _odomFrameId;
            msg.child_frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            if (msg.pose == null) msg.pose = new PoseWithCovarianceMsg();
            if (msg.pose.pose == null) msg.pose.pose = new PoseMsg();
            if (msg.pose.covariance == null || msg.pose.covariance.Length != 36) msg.pose.covariance = new double[36];

            if (msg.twist == null) msg.twist = new TwistWithCovarianceMsg();
            if (msg.twist.twist == null) msg.twist.twist = new TwistMsg();
            if (msg.twist.covariance == null || msg.twist.covariance.Length != 36) msg.twist.covariance = new double[36];

            if (msg.pose.pose.position == null) msg.pose.pose.position = new PointMsg();
            relativePos.ToFluPoint(msg.pose.pose.position);
            
            if (msg.pose.pose.orientation == null) msg.pose.pose.orientation = new QuaternionMsg();
            relativeRot.ToFluRotation(msg.pose.pose.orientation);

            Vector3 pointVelocity = _targetRigidbody.GetPointVelocity(transform.position);
            Vector3 localLinearVel = transform.InverseTransformDirection(pointVelocity);
            Vector3 localAngularVel = transform.InverseTransformDirection(_targetRigidbody.angularVelocity);

            LastLinearVelocity = localLinearVel;
            LastAngularVelocity = localAngularVel;

            if (msg.twist.twist.linear == null) msg.twist.twist.linear = new Vector3Msg();
            localLinearVel.ToFluPosition(msg.twist.twist.linear); // Apply the position transform to the linear velocity.
            
            if (msg.twist.twist.angular == null) msg.twist.twist.angular = new Vector3Msg();
            localAngularVel.ToFluAngularVelocity(msg.twist.twist.angular);

            _rosTopic.Publish(msg);
        }
    }
}
