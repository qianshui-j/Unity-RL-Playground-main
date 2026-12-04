using System;
using System.Collections.Generic;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Explicit diagnostic fixture; placement is only allowed before a task.</summary>
    public sealed class GraspBenchController : MonoBehaviour
    {
        [Serializable]
        public sealed class LegState
        {
            public string name, drive_type;
            public float position_rad, velocity_radps, target_deg, measured_drive_torque_nm;
        }
        [Serializable]
        public sealed class BenchState
        {
            public int schema_version = 1;
            public string mode = "grasp_bench_diagnostic";
            public uint episode_id;
            public string state;
            public int pose_revision;
            public double[] requested_pose;
            public bool root_immovable;
            public bool root_torque_assist_enabled;
            public bool kinematic_base_enabled;
            public double[] center_of_mass_unity;
            public double[] support_center_unity;
            public double[] ankle_torque_nm;
            public float robot_mass_kg;
            public LegState[] legs;
            public bool bootstrap_enabled;
            public bool apriltag_fixtures;
            public bool camera_async_readback;
            public double camera_capture_main_thread_ms;
            public double sim_time;
            public string error = "";
        }

        public static bool EnabledByCommandLine =>
            Array.IndexOf(Environment.GetCommandLineArgs(), "--grasp-bench") >= 0;

        ROSConnection ros;
        CompetitionRuntimeController runtime;
        ArticulationBody root;
        AimdkRgbdCameraPublisher cameraSensor;
        X02LocomotionAgent agent;
        Ros2VelocityCommandSubscriber velocityController;
        readonly BenchState state = new BenchState();
        float nextPublish;

        public static bool CanConfigure(bool diagnosticEnabled,
            CompetitionRuntimeController.RuntimeState runtimeState, double x, double y, double yaw)
        {
            return diagnosticEnabled && runtimeState == CompetitionRuntimeController.RuntimeState.Ready &&
                Finite(x) && Finite(y) && Finite(yaw) &&
                Math.Abs(x) <= 100.0 && Math.Abs(y) <= 100.0 && Math.Abs(yaw) <= Math.PI;
        }

        static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        void Start()
        {
            if (!EnabledByCommandLine)
            {
                enabled = false;
                return;
            }
            runtime = GetComponent<CompetitionRuntimeController>();
            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>())
                if (body.isRoot) root = body;
            cameraSensor = GetComponent<AimdkRgbdCameraPublisher>();
            agent = GetComponentInChildren<X02LocomotionAgent>();
            velocityController = GetComponent<Ros2VelocityCommandSubscriber>();
            AprilTagBenchFixtures.Install();
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>("/x2_sim/bench/state", 1);
            ros.Subscribe<Pose2DMsg>("/x2_sim/bench/initial_pose", Configure);
            ros.ImplementService<TriggerRequest, TriggerResponse>("/x2_sim/bench/reset", Reset);
        }

        void Configure(Pose2DMsg pose)
        {
            if (!CanConfigure(EnabledByCommandLine, runtime.State, pose.x, pose.y, pose.theta))
            {
                state.error = "initial pose requires a ready diagnostic episode and finite map pose";
                return;
            }
            state.requested_pose = new[] { pose.x, pose.y, pose.theta };
            state.pose_revision++;
            state.error = "";
        }

        TriggerResponse Reset(TriggerRequest request)
        {
            if (state.requested_pose == null)
                return new TriggerResponse(false, "configure the initial map pose first");
            double[] pose = state.requested_pose;
            return runtime.ResetForGraspBench(pose[0], pose[1], pose[2]);
        }

        void Update()
        {
            if (ros == null || Time.realtimeSinceStartup < nextPublish)
                return;
            nextPublish = Time.realtimeSinceStartup + 0.1f;
            state.episode_id = runtime.EpisodeId;
            state.state = runtime.State.ToString().ToLowerInvariant();
            state.root_immovable = root != null && root.immovable;
            state.root_torque_assist_enabled = agent == null || agent.enableNavigationUprightAssist;
            state.kinematic_base_enabled = velocityController == null || velocityController.kinematicBaseExecution;
            if (agent != null)
            {
                Vector3 center = agent.StandingCenterOfMass;
                Vector3 support = agent.StandingSupportCenter;
                state.center_of_mass_unity = new[] { (double)center.x, center.y, center.z };
                state.support_center_unity = new[] { (double)support.x, support.y, support.z };
                state.ankle_torque_nm = new[] { (double)agent.StandingAnkleTorque.x, agent.StandingAnkleTorque.y };
                state.robot_mass_kg = agent.StandingMass;
                var legs = new List<LegState>();
                foreach (ArticulationBody part in agent.GetComponentsInChildren<ArticulationBody>())
                    if (part.dofCount > 0 && (part.name.Contains("ankle") || part.name.Contains("hip") || part.name.Contains("knee")))
                        legs.Add(new LegState { name = part.name, drive_type = part.xDrive.driveType.ToString(),
                            position_rad = part.jointPosition[0], velocity_radps = part.jointVelocity[0],
                            target_deg = part.xDrive.target, measured_drive_torque_nm = part.driveForce[0] });
                state.legs = legs.ToArray();
            }
            state.bootstrap_enabled = cameraSensor != null && cameraSensor.publishBootstrapObservations;
            state.apriltag_fixtures = AprilTagBenchFixtures.Requested;
            state.camera_async_readback = cameraSensor != null && cameraSensor.UsesAsyncReadback;
            state.camera_capture_main_thread_ms = cameraSensor != null ? cameraSensor.LastCaptureMainThreadMilliseconds : -1;
            state.sim_time = Time.timeAsDouble;
            ros.Publish("/x2_sim/bench/state", new StringMsg(JsonUtility.ToJson(state)));
        }
    }
}
