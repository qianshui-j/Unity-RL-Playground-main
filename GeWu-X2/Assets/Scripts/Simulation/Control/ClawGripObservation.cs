using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Per-hand loss evidence, independent of the competition's selected target.</summary>
    internal sealed class ClawGripObservation
    {
        public Rigidbody Body { get; private set; }
        public bool HasGrip { get; private set; }
        public bool Dropped { get; private set; }
        double lostSince = -1;

        public void Command(bool opening)
        {
            Dropped = false;
            if (opening) ClearGrip();
        }

        public void Observe(Rigidbody measured, double now, double graceSeconds, bool opening)
        {
            if (opening) { ClearGrip(); return; }
            if (!HasGrip)
            {
                if (measured != null) { Body = measured; HasGrip = true; }
                return;
            }
            if (measured != null && measured == Body)
            {
                lostSince = -1;
                return;
            }
            if (lostSince < 0) lostSince = now;
            if (now - lostSince < graceSeconds) return;
            Dropped = true;
            ClearGrip();
        }

        public void Reset()
        {
            Dropped = false;
            ClearGrip();
        }

        void ClearGrip()
        {
            Body = null;
            HasGrip = false;
            lostSince = -1;
        }
    }
}
