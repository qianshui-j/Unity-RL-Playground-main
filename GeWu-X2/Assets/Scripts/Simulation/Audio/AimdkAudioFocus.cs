using System;

namespace NavigationSimulation
{
    /// <summary>One focus owner; equal or higher priority can replace it.</summary>
    public sealed class AimdkAudioFocus
    {
        public string Owner { get; private set; } = "";
        uint priority;
        uint weight;

        public bool Request(string package, uint requestedPriority, uint requestedWeight)
        {
            if (string.IsNullOrWhiteSpace(package) || requestedPriority < 1 ||
                requestedPriority > 10 || requestedWeight > 100)
                throw new ArgumentException("Audio focus requires a package, priority 1–10 and weight 0–100.");
            // The deployed SDK uses weight=100; the latest guide recommends 0–99.
            if (Owner != "" && Owner != package &&
                requestedPriority * 100 + requestedWeight < priority * 100 + weight)
                return false;
            Owner = package;
            priority = requestedPriority;
            weight = requestedWeight;
            return true;
        }

        public bool Abandon(string package, uint requestedPriority, uint requestedWeight)
        {
            if (Owner != package || priority != requestedPriority || weight != requestedWeight)
                return false;
            Owner = "";
            return true;
        }
    }
}
