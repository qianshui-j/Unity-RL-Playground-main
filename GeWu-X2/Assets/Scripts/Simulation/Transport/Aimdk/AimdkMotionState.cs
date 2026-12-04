using System;

namespace NavigationSimulation
{
    /// <summary>AimDK mode admission, independent of ROS and scene physics.</summary>
    public sealed class AimdkMotionState
    {
        public const string Passive = "PASSIVE_DEFAULT";
        public const string Damping = "DAMPING_DEFAULT";
        public const string Joint = "JOINT_DEFAULT";
        public const string Stand = "STAND_DEFAULT";
        public const string Locomotion = "LOCOMOTION_DEFAULT";
        public const string Head = "HEAD_ONLY";
        public const string Upper = "UPPERBODY_REMOTE_SPLIT";

        public string Action { get; private set; } = Stand;
        public bool Secure { get; private set; }
        public bool SupportsWalking => Action == Stand || Action == Locomotion || Action == Upper;
        public bool UsesGait => SupportsWalking || Action == Head;
        public bool PassiveDrive => Action == Passive || Action == Damping;

        public void Reset()
        {
            Action = Stand;
            Secure = false;
        }

        public void Protect()
        {
            Secure = true;
            Action = Damping;
        }

        public int SetAction(string source, string requested, bool hardwareReady, bool upright, bool moving)
        {
            if (string.IsNullOrWhiteSpace(source) || AimdkControlState.IsReserved(source)) return 2;
            if (!Known(requested)) return 3;
            if (requested == Passive || requested == Damping)
            {
                Action = requested;
                Secure = false;
                return 0;
            }
            if (Secure && requested != Joint) return 6;
            if (!hardwareReady) return 7;
            if (!upright) return 4;
            if (moving && requested != Stand && requested != Locomotion) return 8;
            if ((requested == Head || requested == Upper) &&
                Action != Stand && Action != Locomotion && Action != requested)
                return 10;
            Action = requested;
            return 0;
        }

        public void ObserveWalking(bool moving)
        {
            if (Action == Stand || Action == Locomotion) Action = moving ? Locomotion : Stand;
        }

        public static bool Known(string action) =>
            action == Passive || action == Damping || action == Joint || action == Stand ||
            action == Locomotion || action == Head || action == Upper;

        public static bool Fresh(uint nanoseconds, int seconds, double now)
        {
            if (nanoseconds >= 1000000000 || seconds < 0 || !double.IsFinite(now)) return false;
            return seconds == 0 && nanoseconds == 0 ||
                Math.Abs(now - (seconds + nanoseconds * 1e-9)) <= 0.2;
        }

        public static string Rejection(int code)
        {
            switch (code)
            {
                case 0: return "success";
                case 2: return "InvalidRequest: source must be a nonempty custom source";
                case 3: return "UnknownAction";
                case 4: return "InvalidPosture";
                case 6: return "SecureLevelForbid";
                case 7: return "Starting: hardware is not ready";
                case 8: return "MovingBusy";
                case 10: return "NoTransitionPath: enter STAND_DEFAULT first";
                default: return "rejected";
            }
        }
    }
}
