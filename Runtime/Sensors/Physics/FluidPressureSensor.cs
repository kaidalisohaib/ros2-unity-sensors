using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Utils;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace Ros2UnitySensors.Sensors.Physics
{
    public enum FluidEnvironment
    {
        Air,
        Freshwater,
        Saltwater,
        Custom
    }

    /// <summary>
    /// Simulate a hydrostatic or atmospheric pressure sensor.
    /// Calculate the ambient pressure relative to a fluid datum.
    /// Publish the sensor_msgs/FluidPressure message.
    /// </summary>
    public class FluidPressureSensor : Ros2SensorBase<FluidPressureMsg>
    {
        [Header("Fluid Properties")]
        [SerializeField] private FluidEnvironment _environmentFluid = FluidEnvironment.Freshwater;
        
        [SerializeField, Tooltip("Set the custom fluid density in kg/m3.")]
        private float _customFluidDensity = 1000f;
        
        [SerializeField, Tooltip("Set the atmospheric pressure at the datum in Pascals.")]
        private float _atmosphericPressure = 101325f;

        [Header("Datum Settings")]
        [SerializeField, Tooltip("Set the global Y coordinate of the fluid surface datum.")]
        private float _referenceY = 0f;
        
        [SerializeField, Tooltip("Check if the fluid exists below the datum (e.g., ocean). Uncheck if fluid is above (e.g., atmosphere).")]
        private bool _fluidIsBelowDatum = true;

        public float ReferenceY => _referenceY;
        public float LastMeasuredPressure { get; private set; }
        public float LastMeasuredDepth { get; private set; }

        [Header("Metric Output")]
        [SerializeField, Tooltip("Publish a std_msgs/Float64 message with the linear depth/altitude.")]
        private bool _publishLinearDistance = false;
        [SerializeField] private string _linearDistanceTopic = "depth";

        [Header("Noise")]
        [SerializeField, Range(0f, 1000f), Tooltip("Set the pressure noise standard deviation in Pascals.")]
        private float _pressureNoiseStdDev = 50f;

        private RosTopicState _linearDistancePublisher;
        private MessagePool<Float64Msg> _linearDistancePool;

        protected override void PreInitialize()
        {
            base.PreInitialize();
            if (_publishLinearDistance)
            {
                _linearDistancePublisher = ROSConnection.GetOrCreateInstance().RegisterPublisher<Float64Msg>(_linearDistanceTopic);
                _linearDistancePool = new MessagePool<Float64Msg>(10);
            }
        }

        protected override void InitSensor()
        {
            // Do not initialize arrays here. The message pool initializes them.
        }

        private float GetFluidDensity()
        {
            switch (_environmentFluid)
            {
                case FluidEnvironment.Air: return 1.225f;
                case FluidEnvironment.Freshwater: return 1000f;
                case FluidEnvironment.Saltwater: return 1025f;
                default: return _customFluidDensity;
            }
        }

        protected override void SampleAndPublish()
        {
            float currentY = transform.position.y;
            float verticalDisplacement = _referenceY - currentY;
            
            // Clamp the vertical displacement.
            if (_fluidIsBelowDatum && verticalDisplacement < 0)
            {
                verticalDisplacement = 0;
            }
            else if (!_fluidIsBelowDatum && verticalDisplacement > 0)
            {
                verticalDisplacement = 0;
            }

            float fluidDensity = GetFluidDensity();
            // Calculate the pressure.
            float gravity = Mathf.Abs(UnityEngine.Physics.gravity.y);
            float pressurePa = (fluidDensity * gravity * verticalDisplacement) + _atmosphericPressure;

            // Add the Gaussian noise.
            if (_pressureNoiseStdDev > 0)
            {
                pressurePa += (float)Rng.Gaussian() * _pressureNoiseStdDev;
            }

            LastMeasuredPressure = pressurePa;

            // Create the message.
            var msg = _messagePool.GetOrCreateMessage();
            if (msg.header == null) msg.header = new HeaderMsg();
            msg.header.frame_id = _frameId;
            RosTimeHelper.UpdateStamp(msg.header);

            msg.fluid_pressure = pressurePa;
            msg.variance = _pressureNoiseStdDev * _pressureNoiseStdDev;

            Publish(msg);

            // Derive the noisy depth directly from the noisy pressure reading.
            float noisyDepth = (pressurePa - _atmosphericPressure) / (fluidDensity * gravity);
            LastMeasuredDepth = noisyDepth;

            // Publish the linear distance.
            if (_publishLinearDistance)
            {
                var distanceMsg = _linearDistancePool.GetOrCreateMessage();
                distanceMsg.data = noisyDepth;

                _linearDistancePublisher.SetMessagePool(_linearDistancePool);
                TryPublish(_linearDistancePublisher, _linearDistancePool, distanceMsg);
            }
        }
    }
}
