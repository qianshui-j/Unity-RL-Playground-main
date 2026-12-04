using System;
using System.Collections.Generic;
using Unity.Profiling;
using Unity.Profiling.LowLevel.Unsafe;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Opt-in, bounded local performance samples; never changes simulation timing.</summary>
    [DefaultExecutionOrder(-31000)]
    internal sealed class SimulationPerformanceRecorder : MonoBehaviour
    {
        private static readonly string[] MetricNames =
        {
            "Main Thread", "Render Thread", "Physics.Simulate", "Physics.Processing",
            "ModelRunner.DecideAction", "GenerateTensors", "PrepareSentisInputs", "ExecuteGraph", "FetchSentisOutputs",
            "ApplyTensors", "RGBD.Capture", "RGBD.ReadbackRGB", "RGBD.ReadbackDepth",
            "RGBD.CompleteEncoding", "RGBD.Publish", "Zenoh.Serialize", "Zenoh.Publish",
            "Zenoh.Pump", "GC.Alloc", "GC Allocated In Frame", "Total Used Memory"
        };

        [Serializable]
        private sealed class Metric
        {
            public string name;
            public string unit;
            public int samples;
            public long calls;
            public double sum;
            public double p50;
            public double p95;
            public double p99;
            public double max;
        }

        private sealed class Window
        {
            private readonly double[] values = new double[4096];
            private int count;
            private long calls;
            private double sum;
            private double maximum;
            private int retained;

            public void Add(double value, long sampleCalls = 1)
            {
                values[count % values.Length] = value;
                count++;
                retained = Math.Min(count, values.Length);
                sum += value;
                calls += sampleCalls;
                maximum = Math.Max(maximum, value);
            }

            public Metric Read(string name, string unit)
            {
                Array.Sort(values, 0, retained);
                var result = new Metric
                {
                    name = name, unit = unit, samples = count, calls = calls,
                    sum = sum, max = maximum,
                    p50 = Percentile(.50), p95 = Percentile(.95), p99 = Percentile(.99)
                };
                count = retained = 0;
                calls = 0;
                sum = maximum = 0;
                return result;
            }

            private double Percentile(double percentile) =>
                retained == 0 ? 0 : values[Math.Max(0, (int)Math.Ceiling(retained * percentile) - 1)];
        }

        private sealed class Channel
        {
            public string Name;
            public string Unit;
            public double Scale;
            public ProfilerRecorder Recorder;
            public readonly Window Samples = new Window();
        }

        [Serializable]
        private sealed class Report
        {
            public double wall_seconds;
            public double wall_elapsed;
            public double realtime_factor;
            public float physics_step;
            public float maximum_catchup;
            public int physics_steps;
            public int gc_collections;
            public string state;
            public uint episode;
            public int rgbd_pending;
            public long rgbd_skipped_total;
            public Metric[] metrics;
            public string[] unavailable;
        }

        private readonly List<Channel> channels = new List<Channel>();
        private readonly Window frames = new Window();
        private readonly Window stepsPerFrame = new Window();
        private readonly List<string> unavailable = new List<string>();
        private CompetitionRuntimeController runtime;
        private AimdkRgbdCameraPublisher cameraPublisher;
        private double previousFrame;
        private double windowStart;
        private double simulationStart;
        private int frameSteps;
        private int totalSteps;
        private int gcStart;
        private double stopAfter;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        internal static void Install()
        {
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--simulation-profile") < 0) return;
            var runtime = FindObjectOfType<CompetitionRuntimeController>();
            if (runtime == null || runtime.GetComponent<SimulationPerformanceRecorder>() != null) return;
            runtime.gameObject.AddComponent<SimulationPerformanceRecorder>();
        }

        private void Start()
        {
            runtime = GetComponent<CompetitionRuntimeController>();
            cameraPublisher = GetComponent<AimdkRgbdCameraPublisher>();
            previousFrame = windowStart = Time.realtimeSinceStartupAsDouble;
            simulationStart = Time.fixedTimeAsDouble;
            gcStart = GC.CollectionCount(0);
            string[] arguments = Environment.GetCommandLineArgs();
            int durationIndex = Array.IndexOf(arguments, "--simulation-profile-seconds");
            if (durationIndex >= 0)
            {
                if (durationIndex + 1 >= arguments.Length ||
                    !double.TryParse(arguments[durationIndex + 1],
                        System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture,
                        out stopAfter) || double.IsNaN(stopAfter) || double.IsInfinity(stopAfter) || stopAfter < 5)
                    throw new ArgumentException("--simulation-profile-seconds requires at least 5 finite seconds.");
                stopAfter += windowStart;
            }
            BindAvailableMetrics();
            Debug.Log($"Simulation performance configuration: unity={Application.unityVersion}, " +
                $"cpu={SystemInfo.processorType}, cores={SystemInfo.processorCount}, " +
                $"ramMb={SystemInfo.systemMemorySize}, gpu={SystemInfo.graphicsDeviceName}, " +
                $"resolution={Screen.width}x{Screen.height}, targetHz={Application.targetFrameRate}, " +
                $"vsync={QualitySettings.vSyncCount}. Metric percentiles use at most the last 4096 frames; " +
                "marker values sum invocations per frame and may overlap. Unavailable markers are not zero cost.");
        }

        private void BindAvailableMetrics()
        {
            var handles = new List<ProfilerRecorderHandle>();
            ProfilerRecorderHandle.GetAvailable(handles);
            unavailable.Clear();
            foreach (string name in MetricNames)
            {
                if (channels.Exists(channel => channel.Name == name)) continue;
                bool found = false;
                foreach (ProfilerRecorderHandle handle in handles)
                {
                    ProfilerRecorderDescription description = ProfilerRecorderHandle.GetDescription(handle);
                    if (description.Name != name) continue;
                    bool nanoseconds = description.UnitType == ProfilerMarkerDataUnit.TimeNanoseconds;
                    channels.Add(new Channel
                    {
                        Name = name,
                        Unit = nanoseconds ? "ms" : description.UnitType.ToString(),
                        Scale = nanoseconds ? .000001 : 1,
                        Recorder = new ProfilerRecorder(handle, 1, ProfilerRecorderOptions.StartImmediately |
                            ProfilerRecorderOptions.WrapAroundWhenCapacityReached |
                            ProfilerRecorderOptions.SumAllSamplesInFrame)
                    });
                    found = true;
                    break;
                }
                if (!found) unavailable.Add(name);
            }
        }

        private void FixedUpdate()
        {
            frameSteps++;
            totalSteps++;
        }

        private void Update()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            frames.Add((now - previousFrame) * 1000);
            previousFrame = now;
            stepsPerFrame.Add(frameSteps);
            frameSteps = 0;
            foreach (Channel channel in channels)
            {
                if (channel.Recorder.Count == 0) continue;
                ProfilerRecorderSample sample = channel.Recorder.GetSample(channel.Recorder.Count - 1);
                channel.Samples.Add(sample.Value * channel.Scale, sample.Count);
            }
            if (now - windowStart < 5) return;
            var metrics = new List<Metric>
            {
                frames.Read("Frame.Wall", "ms"), stepsPerFrame.Read("Frame.PhysicsSteps", "count")
            };
            foreach (Channel channel in channels)
                metrics.Add(channel.Samples.Read(channel.Name, channel.Unit));
            Debug.Log("Simulation performance: " + JsonUtility.ToJson(new Report
            {
                wall_seconds = now - windowStart,
                wall_elapsed = now,
                realtime_factor = (Time.fixedTimeAsDouble - simulationStart) / (now - windowStart),
                physics_step = Time.fixedDeltaTime,
                maximum_catchup = Time.maximumDeltaTime,
                physics_steps = totalSteps,
                gc_collections = GC.CollectionCount(0) - gcStart,
                state = runtime.State.ToString(),
                episode = runtime.EpisodeId,
                rgbd_pending = cameraPublisher != null ? cameraPublisher.PendingCaptureCount : 0,
                rgbd_skipped_total = cameraPublisher != null ? cameraPublisher.SkippedCaptureCount : 0,
                metrics = metrics.ToArray(),
                unavailable = unavailable.ToArray()
            }));
            windowStart = now;
            simulationStart = Time.fixedTimeAsDouble;
            totalSteps = 0;
            gcStart = GC.CollectionCount(0);
            if (unavailable.Count > 0) BindAvailableMetrics();
            if (stopAfter > 0 && now >= stopAfter)
                Application.Quit();
        }

        private void OnDestroy()
        {
            foreach (Channel channel in channels)
                channel.Recorder.Dispose();
        }
    }
}
