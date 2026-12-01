using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Geometry;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Numerics;

namespace Ros2UnitySensors.Sensors.Physics
{
    /// <summary>Requested GNSS solution type.</summary>
    public enum GnssMode { Standalone = 0, Sbas = 1, RtkFloat = 2, RtkFixed = 3 }

    /// <summary>Solution actually produced this sample (after base link, sky mask and convergence).</summary>
    public enum GnssFixType { NoFix = -1, Standalone = 0, Sbas = 1, RtkFloat = 2, RtkFixed = 3 }

    /// <summary>Source of /gps/heading.</summary>
    public enum HeadingSource { None = 0, DualAntenna = 1, CourseOverGround = 2 }

    /// <summary>What to publish on /gps/fix when there is no fix.</summary>
    public enum GnssNoFixBehavior { PublishNoFixStatus, DropMessage }

    /// <summary>Error profile of one GNSS solution type.</summary>
    [Serializable]
    public struct GnssModeProfile
    {
        [Tooltip("Horizontal CEP (m, 50 %). Per-axis sigma = CEP / 1.1774.")]
        public float horizontalCep;
        [Tooltip("Fraction of the variance that is a slow Gauss-Markov bias (rest is white noise), 0..1.")]
        [Range(0f, 1f)] public float biasVarianceFraction;
        [Tooltip("Correlation time of the position bias (s).")]
        public float biasTimeConstant;
        [Tooltip("Satellites tracked under open sky.")]
        public int openSkySatellites;

        public GnssModeProfile(float cep, float biasFraction, float tau, int sats)
        {
            horizontalCep = cep;
            biasVarianceFraction = biasFraction;
            biasTimeConstant = tau;
            openSkySatellites = sats;
        }
    }

    /// <summary>
    /// GNSS receiver: sensor_msgs/NavSatFix on /gps/fix, ENU velocity on /gps/vel, optional
    /// heading (dual antenna or course over ground) as sensor_msgs/Imu on /gps/heading, and
    /// optionally the team's legacy std_msgs/Float32MultiArray roverGPSData [sats, lat, lon, heading_deg].
    ///
    /// Error model per ENU axis: first-order Gauss-Markov bias + white noise, seeded, with the
    /// total per-axis sigma derived from the mode's CEP (sigma = CEP / 1.1774) and the vertical
    /// scaled by <see cref="VerticalScale"/>. RTK modes need <see cref="BaseStationLinked"/>
    /// (and an optional radio line of sight to <see cref="BaseStation"/>); RTK fixed is reached
    /// after a float convergence time. The optional sky mask raycasts a fixed pseudo-constellation
    /// and degrades mode and sigma, or drops the fix, when too few satellites are visible.
    /// Uses <see cref="GeoReference"/> for the WGS84 conversion (Unity +X east, +Z north, +Y up).
    /// </summary>
    public class GnssSensor : Ros2SensorBase<NavSatFixMsg>
    {
        [Header("Solution")]
        [SerializeField] private GnssMode _mode = GnssMode.Standalone;
        [SerializeField, Tooltip("RTK corrections are being received. The host app toggles this.")]
        private bool _baseStationLinked = true;
        [SerializeField, Tooltip("Optional base-station antenna. If set, RTK also needs a clear ray from the rover antenna to it.")]
        private Transform _baseStation;
        [SerializeField] private LayerMask _baseStationLosMask = ~0;
        [SerializeField, Tooltip("Mode used when RTK is requested but corrections are missing.")]
        private GnssMode _fallbackWithoutCorrections = GnssMode.Standalone;
        [SerializeField, Tooltip("Time in RTK float after corrections (re)appear before RTK fixed (s).")]
        private float _rtkFixAcquisitionTime = 15f;
        [SerializeField, Tooltip("Vertical sigma = horizontal per-axis sigma x this.")]
        private float _verticalScale = 1.7f;
        [SerializeField] private bool _enableNoise = true;
        [SerializeField, Tooltip("NavSatStatus.service bitmask (1 GPS, 2 GLONASS, 4 BeiDou, 8 Galileo).")]
        private ushort _service = (ushort)(NavSatStatusMsg.SERVICE_GPS | NavSatStatusMsg.SERVICE_GLONASS | NavSatStatusMsg.SERVICE_GALILEO);
        [SerializeField] private GnssNoFixBehavior _noFixBehavior = GnssNoFixBehavior.PublishNoFixStatus;

        [Header("Mode profiles (Standalone, SBAS, RTK float, RTK fixed)")]
        [SerializeField] private GnssModeProfile _standalone = new GnssModeProfile(1.5f, 0.85f, 120f, 16);
        [SerializeField] private GnssModeProfile _sbas = new GnssModeProfile(1.0f, 0.8f, 90f, 16);
        [SerializeField] private GnssModeProfile _rtkFloat = new GnssModeProfile(0.3f, 0.7f, 30f, 16);
        [SerializeField] private GnssModeProfile _rtkFixed = new GnssModeProfile(0.012f, 0.5f, 10f, 16);

        [Header("Velocity (/gps/vel)")]
        [SerializeField] private bool _publishVelocity = true;
        [SerializeField] private string _velocityTopic = "/gps/vel";
        [SerializeField, Tooltip("Horizontal velocity noise per axis (m/s, 1 sigma).")] private float _velocitySigma = 0.05f;

        [Header("Heading (/gps/heading)")]
        [SerializeField] private HeadingSource _headingSource = HeadingSource.None;
        [SerializeField] private string _headingTopic = "/gps/heading";
        [SerializeField, Tooltip("Secondary antenna. If empty, a virtual one at +forward x baseline is used.")]
        private Transform _secondaryAntenna;
        [SerializeField] private float _dualAntennaBaselineM = 1.0f;
        [SerializeField, Tooltip("Added to the baseline bearing so heading = vehicle forward (deg). E.g. -90 if the secondary antenna is on the right.")]
        private float _headingOffsetDeg = 0f;
        [SerializeField, Tooltip("Use the current fix's horizontal sigma for the heading sigma (sqrt(2) sigma / baseline). " +
                                 "Off: use the moving-base relative sigma below (an RTK-grade baseline, as on a u-blox F9P moving base).")]
        private bool _headingSigmaFromFix = false;
        [SerializeField, Tooltip("Per-antenna relative position sigma for the dual-antenna heading (m).")]
        private float _headingRelativeSigmaM = 0.01f;
        [SerializeField, Tooltip("Course over ground is only valid above this speed (m/s).")]
        private float _cogMinSpeed = 0.3f;

        [Header("Sky mask")]
        [SerializeField] private bool _enableSkyMask = false;
        [SerializeField] private LayerMask _skyMaskLayers = ~0;
        [SerializeField] private float _skyMaskRayLength = 300f;
        [SerializeField, Tooltip("Elevation bands of the pseudo-constellation (deg).")]
        private float[] _skyElevationsDeg = { 10f, 25f, 40f, 55f, 70f, 85f };
        [SerializeField, Tooltip("Satellites per elevation band (same length as the elevations).")]
        private int[] _skySatsPerBand = { 8, 8, 6, 5, 3, 1 };
        [SerializeField] private int _minSatsForFix = 4;
        [SerializeField] private int _minSatsForRtkFloat = 7;
        [SerializeField] private int _minSatsForRtkFixed = 10;
        [SerializeField, Tooltip("Sigma inflation cap from blocked satellites (DOP-like, sqrt(open/visible)).")]
        private float _maxSigmaInflation = 6f;

        [Header("Legacy roverGPSData")]
        [SerializeField] private bool _publishLegacyRoverGpsData = false;
        [SerializeField] private string _legacyTopic = "roverGPSData";

        [Header("Ground truth (optional)")]
        [SerializeField, Tooltip("If set, also publish a noise-free NavSatFix here (e.g. /sim/ground_truth/fix).")]
        private string _groundTruthTopic = "";

        // Publishers
        private RosTopicState _velTopic, _headingTopicState, _legacyTopicState, _truthTopic;
        private MessagePool<TwistWithCovarianceStampedMsg> _velPool;
        private MessagePool<ImuMsg> _headingPool;
        private MessagePool<Float32MultiArrayMsg> _legacyPool;
        private MessagePool<NavSatFixMsg> _truthPool;

        // State
        private GaussMarkov _biasE, _biasN, _biasU;
        private double _currentBiasSigmaH = -1, _currentBiasSigmaV = -1;
        private double _rtkCorrectionsSince = -1;
        private Rigidbody _rb;
        private ArticulationBody _ab;
        private Vector3 _prevPos;
        private bool _hasPrevPos;
        private Vector3[] _skyDirections;
        private bool _warnedNoDatum;

        // ---- Runtime API --------------------------------------------------------------
        public GnssMode Mode { get => _mode; set => _mode = value; }
        public bool BaseStationLinked { get => _baseStationLinked; set => _baseStationLinked = value; }
        public Transform BaseStation { get => _baseStation; set => _baseStation = value; }
        public GnssMode FallbackWithoutCorrections { get => _fallbackWithoutCorrections; set => _fallbackWithoutCorrections = value; }
        public float RtkFixAcquisitionTime { get => _rtkFixAcquisitionTime; set => _rtkFixAcquisitionTime = Mathf.Max(0, value); }
        public float VerticalScale { get => _verticalScale; set => _verticalScale = Mathf.Max(0, value); }
        public bool EnableNoise { get => _enableNoise; set => _enableNoise = value; }
        public GnssNoFixBehavior NoFixBehavior { get => _noFixBehavior; set => _noFixBehavior = value; }
        public GnssModeProfile StandaloneProfile { get => _standalone; set => _standalone = value; }
        public GnssModeProfile SbasProfile { get => _sbas; set => _sbas = value; }
        public GnssModeProfile RtkFloatProfile { get => _rtkFloat; set => _rtkFloat = value; }
        public GnssModeProfile RtkFixedProfile { get => _rtkFixed; set => _rtkFixed = value; }
        public bool PublishVelocity { get => _publishVelocity; set => _publishVelocity = value; }
        public string VelocityTopic { get => _velocityTopic; set { _velocityTopic = value; if (_isInitialized) RegisterPublishers(); } }
        public float VelocitySigma { get => _velocitySigma; set => _velocitySigma = Mathf.Max(0, value); }
        public HeadingSource HeadingSource { get => _headingSource; set { _headingSource = value; if (_isInitialized) RegisterPublishers(); } }
        public string HeadingTopic { get => _headingTopic; set { _headingTopic = value; if (_isInitialized) RegisterPublishers(); } }
        public Transform SecondaryAntenna { get => _secondaryAntenna; set => _secondaryAntenna = value; }
        /// <summary>Baseline used for a virtual secondary antenna; with a real one, returns the actual distance.</summary>
        public float DualAntennaBaselineM
        {
            get => _secondaryAntenna != null ? Vector3.Distance(transform.position, _secondaryAntenna.position) : _dualAntennaBaselineM;
            set => _dualAntennaBaselineM = Mathf.Max(0.01f, value);
        }
        public float HeadingOffsetDeg { get => _headingOffsetDeg; set => _headingOffsetDeg = value; }
        public bool HeadingSigmaFromFix { get => _headingSigmaFromFix; set => _headingSigmaFromFix = value; }
        public float HeadingRelativeSigmaM { get => _headingRelativeSigmaM; set => _headingRelativeSigmaM = Mathf.Max(0, value); }
        public float CogMinSpeed { get => _cogMinSpeed; set => _cogMinSpeed = Mathf.Max(0, value); }
        public bool EnableSkyMask { get => _enableSkyMask; set => _enableSkyMask = value; }
        public LayerMask SkyMaskLayers { get => _skyMaskLayers; set => _skyMaskLayers = value; }
        public int MinSatsForFix { get => _minSatsForFix; set => _minSatsForFix = value; }
        public int MinSatsForRtkFloat { get => _minSatsForRtkFloat; set => _minSatsForRtkFloat = value; }
        public int MinSatsForRtkFixed { get => _minSatsForRtkFixed; set => _minSatsForRtkFixed = value; }
        public bool PublishLegacyRoverGpsData { get => _publishLegacyRoverGpsData; set { _publishLegacyRoverGpsData = value; if (_isInitialized) RegisterPublishers(); } }
        public string LegacyTopic { get => _legacyTopic; set { _legacyTopic = value; if (_isInitialized) RegisterPublishers(); } }
        public string GroundTruthTopic { get => _groundTruthTopic; set { _groundTruthTopic = value; if (_isInitialized) RegisterPublishers(); } }

        /// <summary>Set the sky-mask pseudo-constellation (elevations in deg and satellites per band).</summary>
        public void SetSkyConstellation(float[] elevationsDeg, int[] satsPerBand)
        {
            _skyElevationsDeg = elevationsDeg;
            _skySatsPerBand = satsPerBand;
            _skyDirections = null;
        }

        // Outputs (for HUD / referee / visualizer)
        public GnssFixType EffectiveFix { get; private set; } = GnssFixType.NoFix;
        public int SatellitesVisible { get; private set; }
        public int SatellitesOpenSky { get; private set; }
        /// <summary>Current per-axis horizontal 1-sigma (m), sky-mask inflation included.</summary>
        public double CurrentHorizontalSigma { get; private set; }
        public double CurrentVerticalSigma { get; private set; }
        public double LastLatitude { get; private set; } = double.NaN;
        public double LastLongitude { get; private set; } = double.NaN;
        public double LastAltitude { get; private set; } = double.NaN;
        /// <summary>Last heading published (deg, true bearing), NaN if none.</summary>
        public double LastHeadingDeg { get; private set; } = double.NaN;
        /// <summary>Unity world position of the last noisy fix (for visualisers).</summary>
        public Vector3 LastSampledPosition { get; private set; }
        /// <summary>Legacy visualiser hook: CEP of the current solution (m).</summary>
        public float PositionNoiseCEP => (float)GnssMath.SigmaToCep(CurrentHorizontalSigma);

        public GnssSensor()
        {
            _topicName = "/gps/fix";
            _frameId = "gps_link";
            _publishRate = 10f;
        }

        protected override void PreInitialize()
        {
            _rb = GetComponentInParent<Rigidbody>();
            _ab = _rb == null ? GetComponentInParent<ArticulationBody>() : null;
            _velPool = new MessagePool<TwistWithCovarianceStampedMsg>(10);
            _headingPool = new MessagePool<ImuMsg>(10);
            _legacyPool = new MessagePool<Float32MultiArrayMsg>(10);
            _truthPool = new MessagePool<NavSatFixMsg>(10);
            InitBias();
        }

        protected override void RegisterPublishers()
        {
            base.RegisterPublishers();
            _velTopic = _publishVelocity ? Advertise(_velocityTopic, _velPool) : null;
            _headingTopicState = _headingSource != HeadingSource.None ? Advertise(_headingTopic, _headingPool) : null;
            _legacyTopicState = _publishLegacyRoverGpsData ? Advertise(_legacyTopic, _legacyPool) : null;
            _truthTopic = string.IsNullOrEmpty(_groundTruthTopic) ? null : Advertise(_groundTruthTopic, _truthPool);
        }

        protected override void OnReseeded() => InitBias();

        private void InitBias()
        {
            var p = Profile(_mode);
            double sigmaH = GnssMath.CepToSigma(p.horizontalCep);
            double bh = sigmaH * Math.Sqrt(Mathf.Clamp01(p.biasVarianceFraction));
            double bv = bh * _verticalScale;
            var rng = Rng;
            _biasE = default; _biasE.InitStationary(rng, bh);
            _biasN = default; _biasN.InitStationary(rng, bh);
            _biasU = default; _biasU.InitStationary(rng, bv);
            _currentBiasSigmaH = bh;
            _currentBiasSigmaV = bv;
        }

        public GnssModeProfile Profile(GnssMode mode)
        {
            switch (mode)
            {
                case GnssMode.Sbas: return _sbas;
                case GnssMode.RtkFloat: return _rtkFloat;
                case GnssMode.RtkFixed: return _rtkFixed;
                default: return _standalone;
            }
        }

        protected override void SampleAndPublish()
        {
            if (!GeoReference.HasDatum && !_warnedNoDatum)
            {
                _warnedNoDatum = true;
                Debug.LogWarning("[GnssSensor] GeoReference.SetDatum has not been called; using datum (0, 0, 0).");
            }

            double now = SimClock.Seconds;
            double dt = _publishInterval;
            Vector3 antenna = transform.position;
            var rng = Rng;

            // 1) Satellites and solution type.
            GnssMode requested = _mode;
            int openSky = Profile(requested).openSkySatellites;
            int visible = openSky;
            if (_enableSkyMask)
            {
                int total = CountSkyDirections();
                int clear = CountVisibleSatellites(antenna);
                visible = total > 0 ? Mathf.RoundToInt(openSky * clear / (float)total) : openSky;
            }
            SatellitesOpenSky = openSky;
            SatellitesVisible = visible;

            bool corrections = _baseStationLinked && BaseStationInSight(antenna);
            GnssFixType fix = ResolveFix(requested, corrections, visible, now);
            EffectiveFix = fix;

            // 2) Error state for the effective solution.
            var prof = Profile(fix == GnssFixType.NoFix ? GnssMode.Standalone : (GnssMode)(int)fix);
            double sigmaH = GnssMath.CepToSigma(prof.horizontalCep);
            double frac = Mathf.Clamp01(prof.biasVarianceFraction);
            double bh = sigmaH * Math.Sqrt(frac), wh = sigmaH * Math.Sqrt(1.0 - frac);
            double bv = bh * _verticalScale, wv = wh * _verticalScale;
            if (Math.Abs(bh - _currentBiasSigmaH) > 1e-12)
            {
                // Solution type changed: rescale the bias so it stays stationary for the new sigma.
                _biasE.Rescale(_currentBiasSigmaH, bh);
                _biasN.Rescale(_currentBiasSigmaH, bh);
                _biasU.Rescale(_currentBiasSigmaV, bv);
                _currentBiasSigmaH = bh;
                _currentBiasSigmaV = bv;
            }
            double inflation = 1.0;
            if (_enableSkyMask && visible > 0 && visible < openSky)
                inflation = Math.Min(_maxSigmaInflation, Math.Sqrt(openSky / (double)visible));

            double eErr = 0, nErr = 0, uErr = 0;
            if (_enableNoise)
            {
                eErr = (_biasE.Step(rng, bh, prof.biasTimeConstant, dt) + rng.Gaussian(wh)) * inflation;
                nErr = (_biasN.Step(rng, bh, prof.biasTimeConstant, dt) + rng.Gaussian(wh)) * inflation;
                uErr = (_biasU.Step(rng, bv, prof.biasTimeConstant, dt) + rng.Gaussian(wv)) * inflation;
            }
            CurrentHorizontalSigma = sigmaH * inflation;
            CurrentVerticalSigma = sigmaH * _verticalScale * inflation;

            // 3) Positions.
            GeoReference.UnityToEnu(antenna, out double e, out double n, out double u);
            GeoReference.EnuToGeodetic(e + eErr, n + nErr, u + uErr, out double lat, out double lon, out double alt);
            LastSampledPosition = GeoReference.EnuToUnity(e + eErr, n + nErr, u + uErr);

            // 4) Velocity (ENU) of the antenna.
            Vector3 vel;
            if (_rb != null) vel = _rb.GetPointVelocity(antenna);
            else if (_ab != null) vel = _ab.GetPointVelocity(antenna);
            else vel = _hasPrevPos ? (antenna - _prevPos) / (float)dt : Vector3.zero;
            _prevPos = antenna;
            _hasPrevPos = true;
            double vs = _enableNoise ? _velocitySigma * inflation : 0.0;
            double ve = vel.x + rng.Gaussian(vs), vn = vel.z + rng.Gaussian(vs), vu = vel.y + rng.Gaussian(vs * _verticalScale);

            bool hasFix = fix != GnssFixType.NoFix;
            if (hasFix)
            {
                LastLatitude = lat; LastLongitude = lon; LastAltitude = alt;
            }

            // 5) /gps/fix
            if (hasFix || _noFixBehavior == GnssNoFixBehavior.PublishNoFixStatus)
            {
                var msg = _messagePool.GetOrCreateMessage();
                FillHeader(ref msg.header);
                if (msg.status == null) msg.status = new NavSatStatusMsg();
                msg.status.service = _service;
                if (msg.position_covariance == null || msg.position_covariance.Length != 9) msg.position_covariance = new double[9];
                Array.Clear(msg.position_covariance, 0, 9);
                if (hasFix)
                {
                    msg.status.status = StatusFor(fix);
                    msg.latitude = lat; msg.longitude = lon; msg.altitude = alt;
                    msg.position_covariance[0] = CurrentHorizontalSigma * CurrentHorizontalSigma;
                    msg.position_covariance[4] = CurrentHorizontalSigma * CurrentHorizontalSigma;
                    msg.position_covariance[8] = CurrentVerticalSigma * CurrentVerticalSigma;
                    msg.position_covariance_type = NavSatFixMsg.COVARIANCE_TYPE_DIAGONAL_KNOWN;
                }
                else
                {
                    msg.status.status = NavSatStatusMsg.STATUS_NO_FIX;
                    msg.latitude = double.NaN; msg.longitude = double.NaN; msg.altitude = double.NaN;
                    msg.position_covariance_type = NavSatFixMsg.COVARIANCE_TYPE_UNKNOWN;
                }
                Publish(msg);
            }

            // 6) /gps/vel
            if (_velTopic != null && hasFix)
            {
                var v = _velPool.GetOrCreateMessage();
                FillHeader(ref v.header);
                if (v.twist == null) v.twist = new TwistWithCovarianceMsg();
                if (v.twist.twist == null) v.twist.twist = new TwistMsg();
                if (v.twist.twist.linear == null) v.twist.twist.linear = new Vector3Msg();
                if (v.twist.twist.angular == null) v.twist.twist.angular = new Vector3Msg();
                if (v.twist.covariance == null || v.twist.covariance.Length != 36) v.twist.covariance = new double[36];
                v.twist.twist.linear.x = ve; v.twist.twist.linear.y = vn; v.twist.twist.linear.z = vu;
                v.twist.twist.angular.x = 0; v.twist.twist.angular.y = 0; v.twist.twist.angular.z = 0;
                Array.Clear(v.twist.covariance, 0, 36);
                double vvar = Math.Max(vs * vs, 1e-8);
                v.twist.covariance[0] = vvar;
                v.twist.covariance[7] = vvar;
                v.twist.covariance[14] = vvar * _verticalScale * _verticalScale;
                v.twist.covariance[21] = 1e6; v.twist.covariance[28] = 1e6; v.twist.covariance[35] = 1e6; // angular unknown
                TryPublish(_velTopic, _velPool, v);
            }

            // 7) Heading
            double headingBearingDeg = double.NaN;
            if (_headingSource != HeadingSource.None && hasFix)
            {
                if (ComputeHeading(antenna, ve, vn, fix, visible, rng, out double yawEnu, out double yawSigma))
                {
                    headingBearingDeg = HeadingMath.EnuYawToBearingDeg(yawEnu);
                    if (_headingTopicState != null) PublishHeading(yawEnu, yawSigma);
                }
            }
            LastHeadingDeg = headingBearingDeg;

            // 8) Legacy roverGPSData [sats, lat, lon, heading_deg]; float32 on purpose.
            if (_legacyTopicState != null)
            {
                var l = _legacyPool.GetOrCreateMessage();
                if (l.layout == null) l.layout = new MultiArrayLayoutMsg();
                if (l.data == null || l.data.Length != 4) l.data = new float[4];
                l.data[0] = hasFix ? visible : 0;
                l.data[1] = hasFix ? (float)lat : 0f;
                l.data[2] = hasFix ? (float)lon : 0f;
                l.data[3] = (float)headingBearingDeg;
                TryPublish(_legacyTopicState, _legacyPool, l);
            }

            // 9) Ground truth fix
            if (_truthTopic != null)
            {
                GeoReference.EnuToGeodetic(e, n, u, out double tLat, out double tLon, out double tAlt);
                var t = _truthPool.GetOrCreateMessage();
                FillHeader(ref t.header);
                if (t.status == null) t.status = new NavSatStatusMsg();
                t.status.status = NavSatStatusMsg.STATUS_GBAS_FIX;
                t.status.service = _service;
                t.latitude = tLat; t.longitude = tLon; t.altitude = tAlt;
                if (t.position_covariance == null || t.position_covariance.Length != 9) t.position_covariance = new double[9];
                Array.Clear(t.position_covariance, 0, 9);
                t.position_covariance_type = NavSatFixMsg.COVARIANCE_TYPE_DIAGONAL_KNOWN;
                TryPublish(_truthTopic, _truthPool, t);
            }
        }

        private GnssFixType ResolveFix(GnssMode requested, bool corrections, int visible, double now)
        {
            if (visible < _minSatsForFix) { _rtkCorrectionsSince = -1; return GnssFixType.NoFix; }

            bool wantsRtk = requested == GnssMode.RtkFloat || requested == GnssMode.RtkFixed;
            if (wantsRtk && corrections && visible >= _minSatsForRtkFloat)
            {
                if (_rtkCorrectionsSince < 0) _rtkCorrectionsSince = now;
                if (requested == GnssMode.RtkFixed && visible >= _minSatsForRtkFixed &&
                    now - _rtkCorrectionsSince >= _rtkFixAcquisitionTime)
                    return GnssFixType.RtkFixed;
                return GnssFixType.RtkFloat;
            }

            _rtkCorrectionsSince = -1;
            GnssMode fallback = wantsRtk ? _fallbackWithoutCorrections : requested;
            if (fallback == GnssMode.RtkFloat || fallback == GnssMode.RtkFixed) fallback = GnssMode.Sbas;
            return (GnssFixType)(int)fallback;
        }

        private static sbyte StatusFor(GnssFixType fix)
        {
            switch (fix)
            {
                case GnssFixType.Sbas: return NavSatStatusMsg.STATUS_SBAS_FIX;
                case GnssFixType.RtkFloat:
                case GnssFixType.RtkFixed: return NavSatStatusMsg.STATUS_GBAS_FIX;
                case GnssFixType.NoFix: return NavSatStatusMsg.STATUS_NO_FIX;
                default: return NavSatStatusMsg.STATUS_FIX;
            }
        }

        private bool ComputeHeading(Vector3 antenna, double ve, double vn, GnssFixType fix, int visible,
                                    SensorRng rng, out double yawEnu, out double yawSigma)
        {
            yawEnu = 0; yawSigma = Math.PI;
            double beta = GeoReference.NorthBearingAtRad(antenna); // datum -> true north

            if (_headingSource == HeadingSource.DualAntenna)
            {
                if (visible < _minSatsForRtkFloat) return false;
                Vector3 secondary = _secondaryAntenna != null
                    ? _secondaryAntenna.position
                    : antenna + transform.forward * _dualAntennaBaselineM;
                Vector3 b = secondary - antenna;
                double baseline = Math.Sqrt(b.x * b.x + b.z * b.z);
                if (baseline < 0.05) return false;
                double posSigma = _headingSigmaFromFix ? CurrentHorizontalSigma : _headingRelativeSigmaM;
                yawSigma = GnssMath.DualAntennaHeadingSigma(posSigma, baseline);
                double yawDatum = Math.Atan2(b.z, b.x) + _headingOffsetDeg * Wgs84.Deg2Rad;
                yawEnu = HeadingMath.WrapPi(yawDatum + beta + (_enableNoise ? rng.Gaussian(yawSigma) : 0.0));
                return true;
            }

            // Course over ground from the (noisy) ENU velocity.
            double speed = Math.Sqrt(ve * ve + vn * vn);
            if (speed < Math.Max(1e-3, _cogMinSpeed)) return false;
            yawSigma = Math.Min(Math.PI, Math.Max(_velocitySigma, 1e-4) / speed);
            yawEnu = HeadingMath.WrapPi(Math.Atan2(vn, ve) + beta);
            return true;
        }

        private void PublishHeading(double yawEnu, double yawSigma)
        {
            var h = _headingPool.GetOrCreateMessage();
            FillHeader(ref h.header);
            if (h.orientation == null) h.orientation = new QuaternionMsg();
            if (h.angular_velocity == null) h.angular_velocity = new Vector3Msg();
            if (h.linear_acceleration == null) h.linear_acceleration = new Vector3Msg();
            if (h.orientation_covariance == null || h.orientation_covariance.Length != 9) h.orientation_covariance = new double[9];
            if (h.angular_velocity_covariance == null || h.angular_velocity_covariance.Length != 9) h.angular_velocity_covariance = new double[9];
            if (h.linear_acceleration_covariance == null || h.linear_acceleration_covariance.Length != 9) h.linear_acceleration_covariance = new double[9];

            DQuat q = DQuat.RotZ(yawEnu);
            h.orientation.x = q.X; h.orientation.y = q.Y; h.orientation.z = q.Z; h.orientation.w = q.W;
            Array.Clear(h.orientation_covariance, 0, 9);
            h.orientation_covariance[0] = 1e6;  // roll unknown
            h.orientation_covariance[4] = 1e6;  // pitch unknown
            h.orientation_covariance[8] = yawSigma * yawSigma;
            h.angular_velocity.x = 0; h.angular_velocity.y = 0; h.angular_velocity.z = 0;
            h.linear_acceleration.x = 0; h.linear_acceleration.y = 0; h.linear_acceleration.z = 0;
            Array.Clear(h.angular_velocity_covariance, 0, 9);
            Array.Clear(h.linear_acceleration_covariance, 0, 9);
            h.angular_velocity_covariance[0] = -1;
            h.linear_acceleration_covariance[0] = -1;
            TryPublish(_headingTopicState, _headingPool, h);
        }

        private void FillHeader(ref HeaderMsg header)
        {
            if (header == null) header = new HeaderMsg();
            header.frame_id = _frameId;
            SimClock.Stamp(header);
        }

        private bool BaseStationInSight(Vector3 antenna)
        {
            if (_baseStation == null) return true;
            Vector3 d = _baseStation.position - antenna;
            float dist = d.magnitude;
            if (dist < 0.1f) return true;
            Vector3 dir = d / dist;
            return !UnityEngine.Physics.Raycast(antenna + dir * 0.05f, dir, dist - 0.1f, _baseStationLosMask, QueryTriggerInteraction.Ignore);
        }

        // ---- Sky mask -----------------------------------------------------------------

        private int CountSkyDirections()
        {
            BuildSkyDirections();
            return _skyDirections.Length;
        }

        private void BuildSkyDirections()
        {
            if (_skyDirections != null) return;
            int bands = Mathf.Min(_skyElevationsDeg?.Length ?? 0, _skySatsPerBand?.Length ?? 0);
            int count = 0;
            for (int i = 0; i < bands; i++) count += Mathf.Max(0, _skySatsPerBand[i]);
            _skyDirections = new Vector3[count];
            int k = 0;
            for (int i = 0; i < bands; i++)
            {
                int m = Mathf.Max(0, _skySatsPerBand[i]);
                double el = _skyElevationsDeg[i] * Wgs84.Deg2Rad;
                double offset = i * 0.5 * (2 * Math.PI / Math.Max(1, m)); // stagger bands
                for (int j = 0; j < m; j++)
                {
                    double az = offset + j * 2 * Math.PI / m; // bearing from north
                    double ce = Math.Cos(el);
                    // Unity: x = east, y = up, z = north.
                    _skyDirections[k++] = new Vector3((float)(ce * Math.Sin(az)), (float)Math.Sin(el), (float)(ce * Math.Cos(az)));
                }
            }
        }

        private int CountVisibleSatellites(Vector3 antenna)
        {
            BuildSkyDirections();
            int clear = 0;
            for (int i = 0; i < _skyDirections.Length; i++)
            {
                Vector3 dir = _skyDirections[i];
                if (!UnityEngine.Physics.Raycast(antenna + dir * 0.05f, dir, _skyMaskRayLength, _skyMaskLayers, QueryTriggerInteraction.Ignore))
                    clear++;
            }
            return clear;
        }

        /// <summary>Unity world directions of the pseudo-constellation (for gizmos/visualisers).</summary>
        public Vector3[] SkyDirections
        {
            get { BuildSkyDirections(); return _skyDirections; }
        }
    }
}
