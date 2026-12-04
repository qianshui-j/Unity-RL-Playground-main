using System;
using RosMessageTypes.BuiltinInterfaces;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Creates ROS 2 wall-clock or synchronized simulation timestamps.</summary>
    internal static class RosTime
    {
        private static DateTimeOffset unityEpochUtc;
        private static double unityEpochSeconds;
        private static bool unityEpochInitialized;
        private static bool simulationTimeEnabled;
        private const double MaximumClockDriftSeconds = 0.25;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void ResetUnityEpoch()
        {
            // BeforeSceneLoad can precede the first sensor sample by seconds in
            // a large scene. Anchor lazily on first use so that loading time is
            // not reported as permanent sensor latency to ROS.
            unityEpochInitialized = false;
            simulationTimeEnabled = false;
        }

        internal static void SetSimulationTimeEnabled(bool enabled)
        {
            simulationTimeEnabled = enabled;
            if (!enabled)
            {
                unityEpochInitialized = false;
            }
        }

        internal static TimeMsg Now()
        {
            return FromUnityTime(Time.timeAsDouble);
        }

        internal static TimeMsg FixedNow()
        {
            return FromUnityTime(Time.fixedTimeAsDouble);
        }

        internal static TimeMsg FromUnityTime(double unitySeconds)
        {
            if (simulationTimeEnabled)
            {
                return FromSimulationTime(unitySeconds);
            }

            // The portable robot graph consumes hardware wall-clock stamps.
            // Anchoring these to scaled Unity time can create future stamps
            // when a physics catch-up batch is followed by an Update sample.
            if (PortableGraspSimulation.Requested)
                return FromDateTimeOffset(DateTimeOffset.UtcNow);

            EnsureUnityEpoch();
            CorrectClockDrift();
            long elapsedTicks = (long)Math.Round(
                (unitySeconds - unityEpochSeconds) * TimeSpan.TicksPerSecond);
            return FromDateTimeOffset(unityEpochUtc.AddTicks(elapsedTicks));
        }

        internal static TimeMsg FromSimulationTime(double simulationSeconds)
        {
            double safeSeconds = Math.Max(0.0, simulationSeconds);
            long totalNanoseconds = (long)Math.Round(safeSeconds * 1e9);
            long wholeSeconds = totalNanoseconds / 1000000000L;
            uint nanoseconds = (uint)(totalNanoseconds % 1000000000L);
            return new TimeMsg
            {
                sec = (int)wholeSeconds,
                nanosec = nanoseconds
            };
        }

        private static void CorrectClockDrift()
        {
            DateTimeOffset wallNow = DateTimeOffset.UtcNow;
            double currentUnitySeconds = Time.timeAsDouble;
            long elapsedTicks = (long)Math.Round(
                (currentUnitySeconds - unityEpochSeconds) *
                TimeSpan.TicksPerSecond);
            DateTimeOffset projectedNow = unityEpochUtc.AddTicks(elapsedTicks);
            double lagSeconds = (wallNow - projectedNow).TotalSeconds;
            if (lagSeconds <= MaximumClockDriftSeconds)
            {
                return;
            }

            // Unity game time does not advance while the editor is paused or
            // blocked by a long frame. Catch up to wall time after such a
            // discontinuity. Never move the epoch backwards when Unity time is
            // temporarily ahead: ROS TF and odometry consumers require
            // monotonically increasing stamps, while a small future lead
            // naturally disappears as wall time catches up.
            unityEpochUtc = wallNow;
            unityEpochSeconds = currentUnitySeconds;
        }

        private static void EnsureUnityEpoch()
        {
            if (unityEpochInitialized)
            {
                return;
            }

            unityEpochUtc = DateTimeOffset.UtcNow;
            unityEpochSeconds = Time.timeAsDouble;
            unityEpochInitialized = true;
        }

        internal static TimeMsg FromDateTimeOffset(DateTimeOffset timestamp)
        {
            long seconds = timestamp.ToUnixTimeSeconds();
            long ticksIntoSecond = timestamp.Ticks % TimeSpan.TicksPerSecond;
            return new TimeMsg
            {
                sec = (int)seconds,
                nanosec = (uint)(ticksIntoSecond * 100)
            };
        }
    }
}
