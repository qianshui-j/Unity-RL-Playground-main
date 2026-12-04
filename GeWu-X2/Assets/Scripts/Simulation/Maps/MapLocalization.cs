using System;
using RosMessageTypes.Geometry;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Initial-estimate admission for a map registered to simulation truth.</summary>
    public sealed class MapLocalization
    {
        public string State { get; private set; } = "idle";
        public string Error { get; private set; } = "";
        public StoredMap Map { get; private set; }
        public long Generation { get; private set; }
        public bool IsLocated => State == "located";
        double startedAt;
        public const double TimeoutSeconds = 15;

        public void Begin(StoredMap map, double now)
        {
            Generation++;
            Map = map;
            startedAt = now;
            State = map == null ? "failed" : "waiting_for_pose";
            Error = map == null ? "unknown or unavailable map ID" : "";
        }

        public void Invalidate(string error)
        {
            Generation++;
            Map = null;
            State = "failed";
            Error = error;
        }

        public bool Advance(double now)
        {
            if (State != "waiting_for_pose" || now <= startedAt + TimeoutSeconds) return false;
            Fail("initial estimate timed out");
            return true;
        }

        public bool Accept(PoseMsg estimate, PoseMsg truth, double now)
        {
            Advance(now);
            if (State != "waiting_for_pose") return false;
            if (now - startedAt < 1)
            {
                Error = "initial estimate ignored before the one-second admission window";
                return false;
            }
            if (!ValidPose(estimate) || Math.Abs(estimate.position.z) > 1e-6)
                return Fail("initial estimate requires finite pixels, z=0 and a nonzero quaternion");
            if (!ValidPose(truth)) return Fail("simulated torso pose is invalid");
            if (!Map.IsFreePixel(estimate.position.x, estimate.position.y))
                return Fail("initial estimate is outside free map space");
            Vector3 position = Map.PixelToMap(estimate.position.x, estimate.position.y);
            double dx = position.x - truth.position.x, dy = position.y - truth.position.y;
            if (dx * dx + dy * dy > 0.75 * 0.75)
                return Fail("initial estimate is more than 0.75 m from the simulated torso");
            double yawError = Yaw(estimate.orientation) - Yaw(truth.orientation);
            yawError = Math.Atan2(Math.Sin(yawError), Math.Cos(yawError));
            if (Math.Abs(yawError) > Math.PI / 4)
                return Fail("initial yaw differs from the simulated torso by more than 45 degrees");
            State = "located";
            Error = "";
            return true;
        }

        public void Reset()
        {
            Generation++;
            State = "idle";
            Error = "";
            Map = null;
        }

        bool Fail(string error)
        {
            State = "failed";
            Error = error;
            return false;
        }

        public static bool ValidPose(PoseMsg pose)
        {
            if (pose?.position == null || pose.orientation == null) return false;
            PointMsg p = pose.position;
            QuaternionMsg q = pose.orientation;
            double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            return StoredMap.Finite(p.x) && StoredMap.Finite(p.y) && StoredMap.Finite(p.z) &&
                StoredMap.Finite(norm) && norm > 1e-12;
        }

        public static double Yaw(QuaternionMsg q)
        {
            double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            return Math.Atan2(2 * (q.w * q.z + q.x * q.y), norm - 2 * (q.y * q.y + q.z * q.z));
        }
    }
}
