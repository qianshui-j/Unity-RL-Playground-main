using System;
using System.Diagnostics;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace X02.Robotics.ROS2ZenohConnector.Zenoh
{
    internal sealed class ZenohBridgeProcess : IDisposable
    {
        readonly Process process;
        readonly WindowsBridgeJob windowsJob;
        readonly int nativePort;
        readonly CancellationTokenSource stopped = new CancellationTokenSource();
        int disposed;
        readonly StringBuilder diagnostics = new StringBuilder();
        readonly TaskCompletionSource<bool> ready = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);

        ZenohBridgeProcess(ProcessStartInfo start, int nativePort = 0)
        {
            this.nativePort = nativePort;
            process = new Process { StartInfo = start, EnableRaisingEvents = true };
            process.OutputDataReceived += (_, message) =>
            {
                if (message.Data == "X02_ZENOH_READY") ready.TrySetResult(true);
                else AppendDiagnostic(message.Data);
            };
            process.ErrorDataReceived += (_, message) => AppendDiagnostic(message.Data);
            process.Exited += (_, __) => ready.TrySetResult(false);
            bool started = false;
            try
            {
                if (nativePort != 0) windowsJob = new WindowsBridgeJob();
                started = process.Start();
                if (!started) throw new IOException("Could not start the ROS 2 bridge host.");
                windowsJob?.Assign(process);
                process.BeginOutputReadLine();
                process.BeginErrorReadLine();
            }
            catch
            {
                try
                {
                    windowsJob?.Dispose();
                    if (started && !process.HasExited) KillExitedRaceSafe();
                }
                finally { process.Dispose(); }
                throw;
            }
        }

        internal static ZenohBridgeProcess Start(string streamingAssets, string address, int port)
        {
            string[] arguments = Environment.GetCommandLineArgs();
            if (Array.IndexOf(arguments, "--zenoh-no-bridge") >= 0) return null;
            if (address != "127.0.0.1" && address != "localhost")
                throw new ArgumentException("Use --zenoh-no-bridge when connecting to an external bridge.");
            string domain = Argument(arguments, "--ros-domain", Environment.GetEnvironmentVariable("X02_SIM_DOMAIN_ID") ?? "70");
            if (!int.TryParse(domain, out int value) || value < 0 || value > 232)
                throw new ArgumentException("ROS domain must be in 0..232.");
            if (port < 1 || port > 65535)
                throw new ArgumentException("Zenoh port must be in 1..65535.");
            string directory = Path.GetFullPath(Path.Combine(streamingAssets, "ZenohBridge"));
            var start = new ProcessStartInfo
            {
                UseShellExecute = false,
                CreateNoWindow = true,
                RedirectStandardInput = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true
            };
            if (Environment.OSVersion.Platform == PlatformID.Win32NT)
            {
                start.FileName = Path.Combine(directory, "windows-x86_64", "zenoh-bridge-ros2dds.exe");
                start.Arguments = $"-l tcp/127.0.0.1:{port} --no-multicast-scouting --domain {value}";
                start.EnvironmentVariables["ROS_DISTRO"] = "humble";
                start.EnvironmentVariables["ROS_DOMAIN_ID"] = value.ToString();
                start.EnvironmentVariables["ROS_LOCALHOST_ONLY"] = "0";
                start.EnvironmentVariables["CYCLONEDDS_URI"] =
                    Environment.GetEnvironmentVariable("X02_DDS_CONFIG")
                    ?? Path.Combine(directory, "cyclonedds-windows.xml");
                start.EnvironmentVariables["RUST_LOG"] = Environment.GetEnvironmentVariable("RUST_LOG") ?? "warn";
                // Fail before spawning rather than connecting to somebody else's listener.
                var listener = new TcpListener(IPAddress.Loopback, port);
                listener.ExclusiveAddressUse = true;
                try { listener.Start(); }
                finally { listener.Stop(); }
                return new ZenohBridgeProcess(start, port);
            }
            start.FileName = "python3";
            start.Arguments = Quote(Path.Combine(directory, "bridge_host.py"));
            start.Arguments += " --port " + port + " --domain " + value;
            return new ZenohBridgeProcess(start);
        }

        internal async Task WaitUntilReady()
        {
            if (nativePort != 0)
            {
                await WaitForNativeListener();
                return;
            }
            const int timeout = 60000;
            if (await Task.WhenAny(ready.Task, Task.Delay(timeout)) != ready.Task)
                throw new TimeoutException("ROS 2 bridge startup timed out. " + ReadDiagnostics());
            if (!await ready.Task)
            {
                // Drain redirected output so startup diagnostics include the final error.
                process.WaitForExit();
                throw new IOException($"Zenoh bridge exited before readiness ({process.ExitCode}). {ReadDiagnostics()}");
            }
        }

        async Task WaitForNativeListener()
        {
            var clock = Stopwatch.StartNew();
            while (clock.ElapsedMilliseconds < 60000)
            {
                stopped.Token.ThrowIfCancellationRequested();
                CheckAlive();
                using (var client = new TcpClient())
                {
                    try
                    {
                        Task connection = client.ConnectAsync(IPAddress.Loopback, nativePort);
                        if (await Task.WhenAny(connection, Task.Delay(200, stopped.Token)) == connection)
                        {
                            await connection;
                            CheckAlive();
                            return;
                        }
                    }
                    catch (SocketException) { /* The bridge has not bound its listener yet. */ }
                }
                await Task.Delay(100, stopped.Token);
            }
            throw new TimeoutException("ROS 2 bridge startup timed out. " + ReadDiagnostics());
        }

        internal void CheckAlive()
        {
            if (process.HasExited)
            {
                process.WaitForExit();
                throw new IOException($"ROS 2 bridge exited ({process.ExitCode}). {ReadDiagnostics()}");
            }
        }

        internal string ReadDiagnostics() { lock (diagnostics) return diagnostics.ToString(); }

        void AppendDiagnostic(string message)
        {
            if (message == null) return;
            lock (diagnostics)
            {
                if (diagnostics.Length > 16000) diagnostics.Remove(0, 8000);
                diagnostics.AppendLine(message);
            }
        }

        static string Argument(string[] args, string name, string fallback)
        {
            int index = Array.IndexOf(args, name);
            return index >= 0 && index + 1 < args.Length ? args[index + 1] : fallback;
        }

        static string Quote(string value)
        {
            if (value.IndexOfAny(new[] { '"', '\r', '\n' }) >= 0)
                throw new ArgumentException("Invalid bridge argument.");
            return "\"" + value + "\"";
        }

        public void Dispose()
        {
            if (Interlocked.Exchange(ref disposed, 1) != 0) return;
            stopped.Cancel();
            try
            {
                // Once assigned, the kernel also reaps the bridge on Player crash.
                windowsJob?.Dispose();
                if (!process.HasExited)
                {
                    // On Linux, EOF instructs the supervisor to reap its own bridge.
                    if (windowsJob == null) process.StandardInput.Close();
                    if (!process.WaitForExit(7000)) KillExitedRaceSafe();
                }
            }
            finally { process.Dispose(); }
        }

        void KillExitedRaceSafe()
        {
            try { process.Kill(); }
            catch (InvalidOperationException) when (process.HasExited) { }
            catch (System.ComponentModel.Win32Exception) when (process.HasExited) { }
        }
    }
}
