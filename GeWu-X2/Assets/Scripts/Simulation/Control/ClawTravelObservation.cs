using System;

namespace NavigationSimulation
{
    /// <summary>Logical aperture speed from consecutive actual physical opening samples.</summary>
    internal sealed class ClawTravelObservation
    {
        double sampledAt = -1;
        float previousOpening;
        double speed;

        public double Sample(float opening, double physicsTime)
        {
            if (physicsTime == sampledAt) return speed;
            speed = sampledAt >= 0 && physicsTime > sampledAt
                ? Math.Abs(opening - previousOpening) / (physicsTime - sampledAt) : 0;
            previousOpening = opening;
            sampledAt = physicsTime;
            return speed;
        }

        public void Reset()
        {
            sampledAt = -1;
            speed = 0;
        }
    }
}
