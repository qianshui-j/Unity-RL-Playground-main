using System;
using System.Globalization;
using RosMessageTypes.Rosgraph;
using RosMessageTypes.Std;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;
using UnityEngine.Scripting.APIUpdating;

namespace NavigationSimulation
{
    /// <summary>
    /// Drives Unity faster than wall time and publishes the same simulation
    /// time to ROS 2. Physics fidelity is retained by keeping fixedDeltaTime
    /// expressed in simulation seconds rather than scaling it with timeScale.
    /// </summary>
    [DefaultExecutionOrder(-10000)]
    [MovedFrom(true, "NavigationSimulation", "Assembly-CSharp", "ROS2SimulationClockPublisher")]
    public class SimulationClockPublisher : MonoBehaviour
    {
        [Header("Synchronized Simulation Speed")]
        [Range(0.1f, 8f)] public float simulationSpeed = 2f;
        [Min(20f)] public float clockPublishFrequency = 100f;
        public bool enableNumericHotkeys = true;

        [Header("ROS Configuration")]
        public string clockTopic = "/clock";

        private ROSConnection ros;
        private double nextClockPublishTime;
        private double nextPortableClockPublishTime;
        private float appliedSpeed = -1f;
        private float graspSimulationSpeed;
        private double nextStatePublishTime;
        private double previousStateWallTime;
        private double previousStateSimulationTime;
        private float previousMaximumDeltaTime = -1f;
        public const string StateTopic = "/eldercare/simulation/state";

        [Serializable]
        private class SimulationState
        {
            public float requested_speed;
            public float applied_speed;
            public float precision_speed;
            public float grasp_speed_override;
            public float physics_step_s;
            public float clock_publish_hz;
            public float maximum_physics_catchup_s;
            public int render_target_hz;
            public double simulation_time_s;
            public double actual_realtime_factor;
        }

        public static float BoundedSimulationSpeed(float requestedSpeed, float precisionOverride)
        {
            // Keep the validated control-rate bound without depending on ROS task stages.
            float speed = Mathf.Min(requestedSpeed, 2f);
            return precisionOverride > 0f ? Mathf.Min(speed, precisionOverride) : speed;
        }

        public static float ParseSimulationSpeed(string[] arguments, float fallback)
        {
            return ParseSpeedOption(arguments, fallback, "--sim-speed");
        }

        private static float ParseSpeedOption(string[] arguments, float fallback, string option)
        {
            for (int index = 0; index < arguments.Length; index++)
            {
                if (arguments[index] != option)
                    continue;
                if (++index >= arguments.Length || !float.TryParse(
                    arguments[index], NumberStyles.Float, CultureInfo.InvariantCulture,
                    out float speed) || float.IsNaN(speed) || float.IsInfinity(speed) ||
                    speed < 0.1f || speed > 8f)
                    throw new ArgumentException(option + " requires a finite value from 0.1 to 8");
                fallback = speed;
            }
            return fallback;
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        internal static void EnsurePublisherExists()
        {
            if (UnityEngine.Object.FindObjectOfType<SimulationClockPublisher>() != null)
            {
                return;
            }

            // Do not accelerate menus, training scenes, or unrelated scenes.
            // Auto-bootstrap only when the odometry-only Nav2 bridge is present.
            if (UnityEngine.Object.FindObjectOfType<AimdkLocalizationPublisher>() == null)
            {
                return;
            }

            GameObject clockObject = new GameObject("ROS2 Simulation Clock");
            UnityEngine.Object.DontDestroyOnLoad(clockObject);
            clockObject.AddComponent<SimulationClockPublisher>();
        }

        private void Awake()
        {
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--simulation-speed-hotkeys") >= 0)
            {
                enableNumericHotkeys = true;
            }
            try
            {
                simulationSpeed = ParseSimulationSpeed(Environment.GetCommandLineArgs(), simulationSpeed);
                graspSimulationSpeed = ParseSpeedOption(
                    Environment.GetCommandLineArgs(), 0f, "--grasp-sim-speed");
            }
            catch (ArgumentException error)
            {
                Debug.LogError(error.Message, this);
                enabled = false;
                if (!Application.isEditor)
                    Application.Quit(2);
                return;
            }
            RosTime.SetSimulationTimeEnabled(!PortableGraspSimulation.Requested);
            if (PortableGraspSimulation.Requested)
            {
                simulationSpeed = graspSimulationSpeed = 1f;
                enableNumericHotkeys = false;
            }
            // The migrated executor samples at 50 Hz of simulation time. A
            // clock sample every physics tick leaves room for transport jitter.
            // Existing scenes may serialize 50 Hz, overriding the field default.
            if (SimulationCommandAuthority.Requested)
            {
                clockPublishFrequency = Mathf.Max(clockPublishFrequency, 1f / Time.fixedDeltaTime);
                previousMaximumDeltaTime = Time.maximumDeltaTime;
                // Each rendered frame may advance at most one 50 Hz command
                // interval. Under a slow GPU frame, slow simulation wall-time
                // progress instead of running a long burst of uncommanded
                // physics. The 0.01 s physics step and watchdog are unchanged.
                // The unmodified robot executor uses wall time. Allow bounded
                // catch-up after a sensor/render frame instead of silently
                // slowing physics while hardware commands continue at 50 Hz.
                Time.maximumDeltaTime = PortableGraspSimulation.Requested ? .1f : 2f * Time.fixedDeltaTime;
            }
            bool renderAt60Hz = Array.IndexOf(Environment.GetCommandLineArgs(), "--control-render-60hz") >= 0;
            if (renderAt60Hz || Array.IndexOf(Environment.GetCommandLineArgs(), "--control-render-120hz") >= 0)
            {
                // Shorter render frames reduce bursts of physics ticks and ROS
                // delivery. Physics step size and control deadlines stay fixed.
                QualitySettings.vSyncCount = 0;
                Application.targetFrameRate = renderAt60Hz ? 60 : 120;
            }
            ApplySimulationSpeed();
        }

        private void Start()
        {
            ros = ROSConnection.GetOrCreateInstance();
            // Preserve physics ticks when several steps run before one rendered frame.
            ros.RegisterPublisher<ClockMsg>(clockTopic, 16);
            ros.RegisterPublisher<StringMsg>(StateTopic, 1);
            previousStateWallTime = Time.realtimeSinceStartupAsDouble;
            previousStateSimulationTime = Time.fixedTimeAsDouble;
            PublishClock(Time.fixedTimeAsDouble);
            nextClockPublishTime = Time.fixedTimeAsDouble
                + 1.0 / Mathf.Max(20f, clockPublishFrequency);
        }

        private void Update()
        {
            if (enableNumericHotkeys)
            {
                if (Input.GetKeyDown(KeyCode.Alpha1))
                {
                    simulationSpeed = 1f;
                }
                else if (Input.GetKeyDown(KeyCode.Alpha2))
                {
                    simulationSpeed = 2f;
                }
                else if (Input.GetKeyDown(KeyCode.Alpha3))
                {
                    simulationSpeed = 4f;
                }
                else if (Input.GetKeyDown(KeyCode.Alpha4))
                {
                    simulationSpeed = 8f;
                }
            }

            float effectiveSpeed = EffectiveSimulationSpeed();
            if (!Mathf.Approximately(appliedSpeed, effectiveSpeed) ||
                (Time.timeScale > 0f && !Mathf.Approximately(Time.timeScale, effectiveSpeed)))
            {
                ApplySimulationSpeed();
            }
            double wallTime = Time.realtimeSinceStartupAsDouble;
            if (PortableGraspSimulation.Requested) PublishPortableClockIfDue(wallTime);
            if (ros != null && wallTime >= nextStatePublishTime)
            {
                double simulationTime = Time.fixedTimeAsDouble;
                double wallElapsed = wallTime - previousStateWallTime;
                ros.Publish(StateTopic, new StringMsg(JsonUtility.ToJson(new SimulationState
                {
                    requested_speed = simulationSpeed,
                    applied_speed = Time.timeScale,
                    precision_speed = Mathf.Min(simulationSpeed, 2f),
                    grasp_speed_override = graspSimulationSpeed,
                    physics_step_s = Time.fixedDeltaTime,
                    clock_publish_hz = clockPublishFrequency,
                    maximum_physics_catchup_s = Time.maximumDeltaTime,
                    render_target_hz = Application.targetFrameRate,
                    simulation_time_s = simulationTime,
                    actual_realtime_factor = wallElapsed > 0
                        ? (simulationTime - previousStateSimulationTime) / wallElapsed : 0
                })));
                previousStateWallTime = wallTime;
                previousStateSimulationTime = simulationTime;
                nextStatePublishTime = wallTime + 1.0;
            }
        }

        private void FixedUpdate()
        {
            if (PortableGraspSimulation.Requested)
            {
                PublishPortableClockIfDue(Time.realtimeSinceStartupAsDouble);
                return;
            }
            double simulationTime = Time.fixedTimeAsDouble;
            if (simulationTime + 1e-7 < nextClockPublishTime)
            {
                return;
            }

            PublishClock(simulationTime);
            double period = 1.0 / Mathf.Max(20f, clockPublishFrequency);
            nextClockPublishTime = simulationTime + period;
        }

        private float EffectiveSimulationSpeed()
        {
            return BoundedSimulationSpeed(simulationSpeed, graspSimulationSpeed);
        }

        private void ApplySimulationSpeed()
        {
            simulationSpeed = Mathf.Clamp(simulationSpeed, 0.1f, 8f);
            float effectiveSpeed = EffectiveSimulationSpeed();
            // Updating the phase must never resume an explicitly paused run.
            if (Time.timeScale > 0f)
                Time.timeScale = effectiveSpeed;
            appliedSpeed = effectiveSpeed;
            Debug.Log(
                $"Unity/ROS synchronized simulation speed: {effectiveSpeed:0.##}x "
                + $"(requested {simulationSpeed:0.##}x, "
                + $"physics step {Time.fixedDeltaTime:0.####} simulation seconds)",
                this);
        }

        private void PublishClock(double simulationTime)
        {
            if (ros == null)
            {
                return;
            }

            ros.Publish(clockTopic, new ClockMsg(ClockStampForMode(
                simulationTime, PortableGraspSimulation.Requested, RosTime.Now())));
        }

        void PublishPortableClockIfDue(double wallTime)
        {
            if (ros == null || wallTime < nextPortableClockPublishTime) return;
            PublishClock(Time.timeAsDouble);
            nextPortableClockPublishTime = wallTime + 1d / Mathf.Max(20f, clockPublishFrequency);
        }

        static RosMessageTypes.BuiltinInterfaces.TimeMsg ClockStampForMode(double simulationTime,
            bool portable, RosMessageTypes.BuiltinInterfaces.TimeMsg hardwareStamp) =>
            portable ? hardwareStamp : RosTime.FromSimulationTime(simulationTime);

        private void OnValidate()
        {
            simulationSpeed = Mathf.Clamp(simulationSpeed, 0.1f, 8f);
            clockPublishFrequency = Mathf.Max(20f, clockPublishFrequency);
        }

        private void OnDestroy()
        {
            if (!Application.isPlaying)
            {
                return;
            }

            Time.timeScale = 1f;
            if (previousMaximumDeltaTime > 0f)
                Time.maximumDeltaTime = previousMaximumDeltaTime;
            RosTime.SetSimulationTimeEnabled(false);
        }
    }
}
