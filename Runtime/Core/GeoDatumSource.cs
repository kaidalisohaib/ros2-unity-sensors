using UnityEngine;

namespace Ros2UnitySensors.Core
{
    /// <summary>
    /// Optional scene component that sets <see cref="GeoReference"/> from inspector values in Awake.
    /// A host app that loads the datum from a scenario can call GeoReference.SetDatum directly instead.
    /// </summary>
    [DefaultExecutionOrder(-900)]
    public class GeoDatumSource : MonoBehaviour
    {
        [SerializeField, Tooltip("Datum latitude (deg, WGS84).")] private double _latitude = 51.47;
        [SerializeField, Tooltip("Datum longitude (deg, WGS84, east positive).")] private double _longitude = -112.7;
        [SerializeField, Tooltip("Datum ellipsoidal height (m, WGS84). Not orthometric: add the geoid undulation.")] private double _ellipsoidalAltitude = 680.0;
        [SerializeField] private bool _applyOnAwake = true;

        public double Latitude { get => _latitude; set => _latitude = value; }
        public double Longitude { get => _longitude; set => _longitude = value; }
        public double EllipsoidalAltitude { get => _ellipsoidalAltitude; set => _ellipsoidalAltitude = value; }

        private void Awake()
        {
            if (_applyOnAwake) Apply();
        }

        public void Apply() => GeoReference.SetDatum(_latitude, _longitude, _ellipsoidalAltitude);
    }
}
