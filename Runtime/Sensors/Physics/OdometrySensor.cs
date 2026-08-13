using UnityEngine;
using nav_msgs.msg;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>
    /// Publishes ground-truth Odometry of a Rigidbody.
    /// Invaluable for debugging navigation and control stacks.
    /// </summary>
    public class OdometrySensor : Ros2SensorBase<Odometry>
    {
        [Header("Odometry Configuration")]
        [SerializeField, Tooltip("The Rigidbody to measure. If null, looks for Rigidbody on this object or parents.")]
        private Rigidbody _targetRigidbody;
        
        [SerializeField, Tooltip("The frame ID of the global/odom frame")]
        private string _odomFrameId = "odom";
        
        // Initial state for relative odometry
        private Vector3 _initialPosition;
        private Quaternion _initialRotationInverse;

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
            _msg.Header = new std_msgs.msg.Header { Frame_id = _odomFrameId };
            _msg.Child_frame_id = _frameId;

            // Perfect ground truth odometry, set covariances to 0 or very small
            _msg.Pose = new geometry_msgs.msg.PoseWithCovariance();
            _msg.Twist = new geometry_msgs.msg.TwistWithCovariance();
        }

        protected override void SampleAndPublish()
        {
            if (_targetRigidbody == null) return;

            // 1. Position and Orientation (Relative to start)
            Vector3 relativePos = _initialRotationInverse * (_targetRigidbody.position - _initialPosition);
            Quaternion relativeRot = _initialRotationInverse * _targetRigidbody.rotation;

            _msg.Pose.Pose = new geometry_msgs.msg.Pose
            {
                Position = relativePos.ToFluPoint(),
                Orientation = relativeRot.ToFluRotation()
            };

            Vector3 pointVelocity = _targetRigidbody.GetPointVelocity(transform.position);
            Vector3 localLinearVel = transform.InverseTransformDirection(pointVelocity);
            Vector3 localAngularVel = transform.InverseTransformDirection(_targetRigidbody.angularVelocity);

            _msg.Twist.Twist = new geometry_msgs.msg.Twist
            {
                Linear = localLinearVel.ToFluPosition(), // same transform as position
                Angular = localAngularVel.ToFluAngularVelocity()
            };

            RosTimeHelper.UpdateStamp(_msg.Header.Stamp);
            _publisher.Publish(_msg);
        }
    }
}
