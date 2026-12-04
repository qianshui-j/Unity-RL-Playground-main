using System;
using System.Collections.Generic;
using RosMessageTypes.Aimdk;

namespace NavigationSimulation
{
    /// <summary>Simulation input-source arbitration; times are monotonic wall seconds.</summary>
    public sealed class AimdkControlState
    {
        private sealed class Source
        {
            public int Priority;
            public double Timeout;
            public bool Enabled = true;
            public double Received = double.NegativeInfinity;
            public double Stamp = double.NegativeInfinity;
            public double Forward, Lateral, Angular;
        }

        private readonly Dictionary<string, Source> sources = new Dictionary<string, Source>();
        private string selectedName = "";

        public static bool IsReserved(string name) =>
            name == "linkswarm" || name == "rc" || name == "app_proxy" ||
            name == "vr" || name == "interaction" || name == "pnc";

        public McInputSourceMsg CurrentInputSource =>
            sources.TryGetValue(selectedName, out Source selected)
                ? new McInputSourceMsg(selectedName, selected.Priority, (int)Math.Round(selected.Timeout * 1000))
                : new McInputSourceMsg();

        public bool Configure(int action, string name, int priority, int timeoutMs)
        {
            if (string.IsNullOrWhiteSpace(name) || IsReserved(name)) return false;
            if (action == McInputActionMsg.INPUTACTION_ADD || action == McInputActionMsg.INPUTACTION_MODIFY)
            {
                if (priority < 0 || priority > 100 || timeoutMs <= 0) return false;
                bool exists = sources.TryGetValue(name, out Source configured);
                if (action == McInputActionMsg.INPUTACTION_ADD && exists ||
                    action == McInputActionMsg.INPUTACTION_MODIFY && !exists) return false;
                if (!exists) sources[name] = configured = new Source();
                configured.Priority = priority;
                configured.Timeout = timeoutMs / 1000.0;
                return true;
            }
            if (!sources.TryGetValue(name, out Source source)) return false;
            if (action == McInputActionMsg.INPUTACTION_DELETE)
            {
                if (selectedName == name) selectedName = "";
                return sources.Remove(name);
            }
            if (action != McInputActionMsg.INPUTACTION_ENABLE && action != McInputActionMsg.INPUTACTION_DISABLE)
                return false;
            source.Enabled = action == McInputActionMsg.INPUTACTION_ENABLE;
            source.Received = double.NegativeInfinity;
            source.Stamp = double.NegativeInfinity;
            if (!source.Enabled && selectedName == name) selectedName = "";
            return true;
        }

        public bool Receive(McLocomotionVelocityMsg message, double wallNow, double rosNow, double maxAge)
        {
            if (message == null || message.source == null || message.header == null ||
                !sources.TryGetValue(message.source, out Source source) || !source.Enabled) return false;
            double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
            double clockDelta = rosNow - stamp;
            bool comparableClockDomains = Math.Abs(clockDelta) < 60.0;
            if (!Finite(message.forward_velocity) || !Finite(message.lateral_velocity) ||
                !Finite(message.angular_velocity) || message.header.stamp.nanosec >= 1000000000 ||
                (comparableClockDomains && Math.Abs(clockDelta) > maxAge) || stamp < source.Stamp)
            {
                source.Received = double.NegativeInfinity;
                return false;
            }
            source.Stamp = stamp;
            bool zero = message.forward_velocity == 0 && message.lateral_velocity == 0 &&
                message.angular_velocity == 0;
            if (zero)
            {
                // Any registered source can stop motion; a stop never claims
                // ownership or refreshes the last nonzero command's deadline.
                if (sources.TryGetValue(selectedName, out Source stopped))
                    stopped.Forward = stopped.Lateral = stopped.Angular = 0;
                return true;
            }
            if (sources.TryGetValue(selectedName, out Source current) && selectedName != message.source &&
                current.Enabled && wallNow - current.Received < current.Timeout &&
                source.Priority <= current.Priority)
                return false;
            selectedName = message.source;
            source.Received = wallNow;
            source.Forward = message.forward_velocity;
            source.Lateral = message.lateral_velocity;
            source.Angular = message.angular_velocity;
            return true;
        }

        public (double forward, double lateral, double angular) Sample(double now, double watchdog)
        {
            if (!HasActiveCommand(now, watchdog)) return (0.0, 0.0, 0.0);
            Source selected = sources[selectedName];
            return (selected.Forward, selected.Lateral, selected.Angular);
        }

        public bool HasActiveCommand(double now, double watchdog)
        {
            if (!sources.TryGetValue(selectedName, out Source source)) return false;
            double age = now - source.Received;
            return source.Enabled && age >= 0 && age < Math.Min(watchdog, source.Timeout);
        }

        public void ClearCommands()
        {
            foreach (Source source in sources.Values)
            {
                source.Received = double.NegativeInfinity;
                source.Stamp = double.NegativeInfinity;
                source.Forward = source.Lateral = source.Angular = 0;
            }
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
