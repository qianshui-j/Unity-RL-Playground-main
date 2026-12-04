using System;

namespace X02.Robotics.ROS2ZenohConnector.Zenoh
{
    internal static class ZenohRosDiscovery
    {
        internal static string Key(string topic)
        {
            if (string.IsNullOrWhiteSpace(topic) || topic.IndexOfAny(new[] { '*', '?', '#', '$', '§' }) >= 0)
                throw new ArgumentException("A concrete ROS topic or service name is required.", nameof(topic));
            return topic.TrimStart('/');
        }

        internal static string Type(string message, bool service)
        {
            string[] parts = message.Split('/');
            if (parts.Length == 3) return message;
            if (parts.Length != 2)
                throw new ArgumentException("Expected package/Type or package/msg/Type.", nameof(message));
            return parts[0] + (service ? "/srv/" : "/msg/") + parts[1];
        }

        internal static string Token(string id, string kind, string topic, string type, int depth = 10, bool latch = false, bool reliable = true)
        {
            bool service = kind == "SS" || kind == "SC";
            string token = $"@/{id}/@ros2_lv/{kind}/{Key(topic).Replace('/', '§')}/{Type(type, service).Replace('/', '§')}";
            // CycloneDDS ReliabilityKind: BEST_EFFORT=0, RELIABLE=1;
            // DurabilityKind: VOLATILE=0, TRANSIENT_LOCAL=1; KEEP_LAST=0.
            return service ? token : token + $"/:{(reliable ? 1 : 0)}:{(latch ? 1 : 0)}:0,{Math.Max(1, depth)}";
        }
    }
}
