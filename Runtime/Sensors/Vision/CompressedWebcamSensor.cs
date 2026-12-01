namespace Ros2UnitySensors.Sensors.Vision
{
    /// <summary>
    /// USB webcam (Logitech C920-like) publishing only sensor_msgs/CompressedImage (jpeg) on
    /// "/webcam/N/image_raw/compressed" plus "/webcam/N/camera_info".
    /// Defaults: 640x480 at 20 Hz, HFOV 54.4 deg (fx = fy ~ 622 px, the C920's 4:3 mode),
    /// JPEG quality 80, mild exposure noise. Use <see cref="SetWebcamIndex"/> to set topic and frame.
    /// </summary>
    public class CompressedWebcamSensor : RgbCameraSensor
    {
        public CompressedWebcamSensor()
        {
            _topicName = "/webcam/0/image_raw";
            _frameId = "webcam_0_optical_frame";
            _publishRate = 20f;
            _resolution = new UnityEngine.Vector2Int(640, 480);
            _horizontalFovDeg = 54.4f;
            _publishRawImage = false;
            _publishCompressed = true;
            _jpegQuality = 80;
            _enableExposureNoise = true;
            _exposureGainSigma = 0.03f;
            _readNoiseSigma = 1.5f;
            _farClip = 500f;
        }

        /// <summary>Topic "/webcam/{index}/image_raw" (compressed on .../compressed) and frame "webcam_{index}_optical_frame".</summary>
        public void SetWebcamIndex(int index)
        {
            FrameId = $"webcam_{index}_optical_frame";
            TopicName = $"/webcam/{index}/image_raw";
        }
    }
}
