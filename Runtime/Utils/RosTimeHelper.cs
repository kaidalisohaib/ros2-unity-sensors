using RosMessageTypes.BuiltinInterfaces;
using Ros2UnitySensors.Core;

namespace Ros2UnitySensors.Utils
{
    /// <summary>
    /// Legacy helper kept for compatibility. Stamps now come from <see cref="SimClock"/>
    /// (fixed-step sim time), never from Time.time.
    /// </summary>
    public static class RosTimeHelper
    {
        public static void UpdateStamp(TimeMsg stamp) => SimClock.Stamp(stamp);

        public static void UpdateStamp(RosMessageTypes.Std.HeaderMsg header) => SimClock.Stamp(header);
    }
}
