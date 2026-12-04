using System;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Commanded finite preload, anchored to each jaw's own physical contact.</summary>
    internal sealed class ClawContactHold
    {
        public bool Requested { get; private set; }
        public bool Holding { get; private set; }
        public bool Ready { get; private set; }
        public bool Fault { get; private set; }
        public object Body { get; private set; }
        public string Mode => Fault ? "fault" : Holding ? (lostSince >= 0 ? "contact_lost" : "holding")
            : Body != null ? "contact" : "following";
        public float Opening { get; private set; }
        public float NarrowTarget { get; private set; }
        public float WideTarget { get; private set; }
        public float NarrowSpeed { get; private set; }
        public float WideSpeed { get; private set; }
        float narrowGoal, wideGoal, previousNarrow, previousWide, commandAnchor;
        double contactSince = -1, lostSince = -1, stableSince = -1, lastTime = -1;

        public void Command(float opening)
        {
            // Repeated UpperBody packets renew the request; they do not relatch
            // a slipping contact or interrupt an already established hold.
            if (!Requested || Math.Abs(opening - commandAnchor) > .002f)
            {
                Reset();
                commandAnchor = opening;
            }
            Requested = true;
            Opening = opening;
        }

        public void Reset()
        {
            Requested = Holding = Ready = Fault = false;
            Body = null;
            contactSince = lostSince = stableSince = lastTime = -1;
            NarrowSpeed = WideSpeed = 0;
        }

        public void Observe(object contactBody, bool available, float narrow, float wide,
            float effort, double time, float openDegrees, float preloadDegrees, float targetSpeed)
        {
            if (!Requested) return;
            if (double.IsNaN(time) || double.IsInfinity(time) || !Finite(narrow) || !Finite(wide) ||
                !Finite(effort) || !available)
            {
                Ready = false;
                Fault = true;
                return;
            }
            if (lastTime >= 0 && time < lastTime) { Reset(); return; }
            double dt = lastTime < 0 ? 0 : time - lastTime;
            if (lastTime >= 0 && dt == 0) return;
            if (dt > 0)
            {
                float alpha = 1f - Mathf.Exp(-(float)dt / .03f);
                NarrowSpeed = Mathf.Lerp(NarrowSpeed, (narrow - previousNarrow) / (float)dt, alpha);
                WideSpeed = Mathf.Lerp(WideSpeed, (wide - previousWide) / (float)dt, alpha);
            }
            previousNarrow = narrow;
            previousWide = wide;
            lastTime = time;
            if (Fault) return;
            if (!Holding)
            {
                bool blockedClosing = Opening < .8f &&
                    (-narrow + wide) * .5f > Opening * openDegrees + .9f && effort >= .05f;
                if (!blockedClosing || contactBody == null)
                {
                    Body = null;
                    contactSince = -1;
                    return;
                }
                if (!ReferenceEquals(Body, contactBody))
                {
                    Body = contactBody;
                    contactSince = time;
                }
                if (time - contactSince < .08) return;
                Holding = true;
                // Reduce preload to respect the requested opening; never open
                // an already more-closed jaw just to impose a symmetric aperture.
                narrowGoal = -PreloadedOpening(-narrow, Opening * openDegrees, preloadDegrees);
                wideGoal = PreloadedOpening(wide, Opening * openDegrees, preloadDegrees);
                NarrowTarget = narrow;
                WideTarget = wide;
            }
            if (!ReferenceEquals(Body, contactBody))
            {
                Ready = false;
                stableSince = -1;
                if (lostSince < 0) lostSince = time;
                if (time - lostSince >= .10) Fault = true;
                return; // No chasing the object or returning to the scalar close goal.
            }
            lostSince = -1;
            float step = Mathf.Max(0f, targetSpeed) * Mathf.Min((float)dt, .02f);
            NarrowTarget = Mathf.MoveTowards(NarrowTarget, narrowGoal, step);
            WideTarget = Mathf.MoveTowards(WideTarget, wideGoal, step);
            bool stable = effort >= .05f && Mathf.Abs(NarrowSpeed) <= 15f &&
                Mathf.Abs(WideSpeed) <= 15f && Mathf.Abs(NarrowTarget - narrowGoal) < .1f &&
                Mathf.Abs(WideTarget - wideGoal) < .1f;
            if (!stable) stableSince = -1;
            else if (stableSince < 0) stableSince = time;
            Ready = stableSince >= 0 && time - stableSince >= .20;
        }

        static float PreloadedOpening(float measured, float requested, float preload) =>
            Mathf.Max(0f, measured - Mathf.Clamp(preload, 0f, Mathf.Max(0f, measured - requested)));

        static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
