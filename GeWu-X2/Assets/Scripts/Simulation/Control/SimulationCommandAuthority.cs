using System;
using System.Text.RegularExpressions;
using RosMessageTypes.Aimdk;
using RosMessageTypes.Std;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Episode-scoped exclusive HAL ownership for the migrated executor.</summary>
    public sealed class SimulationCommandAuthority : MonoBehaviour
    {
        [Serializable]
        public sealed class Request
        {
            public int schema_version;
            public string owner;
            public string session_id;
            public uint episode_id;
            public string operation;
            public string request_id;
        }

        [Serializable]
        public sealed class ControlState
        {
            public int schema_version = 1;
            public string owner = "";
            public string session_id = Guid.NewGuid().ToString("N");
            public uint episode_id;
            public uint generation;
            public string command_frame = "";
            public string state;
            public bool standing;
            public bool hardware_ready;
            public bool can_hold_stopped_posture;
            public string upstream_grasp_commit = "";
            public string upstream_scene_sha256 = "";
            public bool root_immovable;
            public float root_speed_mps;
            public float root_angular_speed_radps;
            public float root_tilt_deg;
            public int gait_phase;
            public int gait_cycle_steps;
            public float gait_amplitude;
            public double sim_time;
            public string response_id = "";
            public string error = "";
            public uint accepted_arm;
            public uint accepted_hand;
            public uint rejected_commands;
        }

        public static bool Requested => PortableGraspSimulation.Requested || GraspBenchController.EnabledByCommandLine ||
            Array.IndexOf(Environment.GetCommandLineArgs(), "--x2-control") >= 0;
        readonly ControlState state = new ControlState();
        ROSConnection ros;
        CompetitionRuntimeController runtime;
        AimdkArmHandController controller;
        ArticulationBody root;
        Vector3 initialLocalUp;
        double renewedAt;
        double nextState;
        double previousSimulationTime;
        uint armSequence;
        uint handSequence;
        bool hadArmSequence;
        bool hadHandSequence;

        public bool OwnsRunningControl => state.owner.Length > 0 && runtime != null &&
            runtime.State == CompetitionRuntimeController.RuntimeState.Running &&
            state.episode_id == runtime.EpisodeId &&
            Time.realtimeSinceStartupAsDouble - renewedAt <= 1.5;

        void Start()
        {
            runtime = GetComponent<CompetitionRuntimeController>();
            controller = GetComponent<AimdkArmHandController>();
            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>(true))
                if (body.isRoot) root = body;
            if (root != null) initialLocalUp = root.transform.InverseTransformDirection(Vector3.up);
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>("/x2_sim/control/state", 1);
            ros.Subscribe<StringMsg>("/x2_sim/control/request", Receive);
            Refresh();
        }

        void Refresh()
        {
            if (state.state == "running" && runtime.State == CompetitionRuntimeController.RuntimeState.Paused)
                controller?.StopIndependentMotion();
            bool reset = state.episode_id != runtime.EpisodeId ||
                Time.timeAsDouble < previousSimulationTime;
            bool terminal = runtime.State != CompetitionRuntimeController.RuntimeState.Running &&
                runtime.State != CompetitionRuntimeController.RuntimeState.Paused;
            if (state.owner.Length > 0 && (reset || terminal ||
                Time.realtimeSinceStartupAsDouble - renewedAt > 1.5))
                Revoke("control lease expired or episode ended");
            previousSimulationTime = Time.timeAsDouble;
            state.episode_id = runtime.EpisodeId;
            state.state = runtime.State.ToString().ToLowerInvariant();
            state.sim_time = Time.timeAsDouble;
            state.root_immovable = root != null && root.immovable;
            state.root_speed_mps = root != null ? root.velocity.magnitude : float.PositiveInfinity;
            X02LocomotionAgent gait = GetComponent<X02LocomotionAgent>();
            state.gait_phase = gait != null ? gait.CurrentGaitPhase : -1;
            state.gait_cycle_steps = gait != null ? gait.CurrentGaitCycleSteps : 0;
            state.gait_amplitude = gait != null ? gait.CurrentGaitAmplitude : 0f;
            state.root_angular_speed_radps = root != null ? root.angularVelocity.magnitude : float.PositiveInfinity;
            state.root_tilt_deg = root != null
                ? Vector3.Angle(root.transform.TransformDirection(initialLocalUp), Vector3.up)
                : float.PositiveInfinity;
            state.hardware_ready = controller != null && controller.HardwareReady;
            AimdkMotionController motion = GetComponent<AimdkMotionController>();
            state.can_hold_stopped_posture = motion != null && motion.CanHoldStoppedPosture;
            state.upstream_grasp_commit = UpstreamTestScene.Requested ? UpstreamTestScene.Settings.upstream_commit : "";
            state.upstream_scene_sha256 = UpstreamTestScene.Requested ? UpstreamTestScene.Fingerprint : "";
            state.standing = root != null && root.velocity.magnitude < 0.02f &&
                root.angularVelocity.magnitude < 0.05f &&
                Vector3.Angle(root.transform.TransformDirection(initialLocalUp), Vector3.up) < 5f;
        }

        void Revoke(string reason)
        {
            controller?.StopIndependentMotion();
            state.owner = "";
            state.command_frame = "";
            state.generation++;
            state.error = reason;
            hadArmSequence = hadHandSequence = false;
        }

        public void StopForMotionMode()
        {
            Revoke("motion mode changed");
            if (ros != null) Publish();
        }

        void Receive(StringMsg message)
        {
            Refresh();
            Request request;
            try { request = JsonUtility.FromJson<Request>(message.data); }
            catch (ArgumentException) { return; }
            if (request == null || request.schema_version != 1 ||
                request.owner == null || !Regex.IsMatch(request.owner, "^[a-zA-Z0-9_-]{1,64}$"))
                return;
            state.response_id = request.request_id ?? "";
            state.error = "";
            if (request.session_id != state.session_id || request.episode_id != state.episode_id)
                state.error = "request belongs to a different Player session or episode";
            else if (request.operation == "acquire")
            {
                if (state.state != "running" || !state.standing || !state.hardware_ready)
                    state.error = "control requires running, stationary hardware";
                else if (state.owner.Length > 0 && state.owner != request.owner)
                    state.error = "upper-body control is already owned";
                else
                {
                    if (state.owner.Length == 0)
                    {
                        controller.StopIndependentMotion();
                        state.owner = request.owner;
                        state.generation++;
                        state.command_frame = $"x2_sim/{state.session_id}/{state.owner}/{state.episode_id}/{state.generation}";
                    }
                    renewedAt = Time.realtimeSinceStartupAsDouble;
                }
            }
            else if (state.owner != request.owner || state.owner.Length == 0)
                state.error = "request does not own upper-body control";
            else if (request.operation == "renew") renewedAt = Time.realtimeSinceStartupAsDouble;
            else if (request.operation == "release") Revoke("");
            else if (request.operation == "stop")
            {
                // Revoke the command generation, so queued pre-cancel commands cannot resume.
                Revoke("command stopped");
            }
            else state.error = "unknown control operation";
            Publish();
        }

        public static bool ValidCommand(string frame, string ownedFrame, double age,
            bool running, bool leaseLive, uint sequence, uint previousSequence, bool hadSequence)
        {
            return running && leaseLive && !string.IsNullOrEmpty(ownedFrame) &&
                frame == ownedFrame && double.IsFinite(age) && age >= -0.05 && age <= 0.75 &&
                (!hadSequence || sequence > previousSequence);
        }

        public bool Accept(MessageHeaderMsg header, bool hand)
        {
            Refresh();
            bool accepted = header != null && header.stamp != null && ValidCommand(
                header.frame_id, state.command_frame,
                Time.timeAsDouble - header.stamp.sec - header.stamp.nanosec * 1e-9,
                state.state == "running", state.owner.Length > 0,
                header.sequence, hand ? handSequence : armSequence,
                hand ? hadHandSequence : hadArmSequence);
            if (!accepted) { state.rejected_commands++; return false; }
            if (hand) { handSequence = header.sequence; hadHandSequence = true; state.accepted_hand++; }
            else { armSequence = header.sequence; hadArmSequence = true; state.accepted_arm++; }
            return true;
        }

        void Publish() => ros.Publish("/x2_sim/control/state", new StringMsg(JsonUtility.ToJson(state)));

        void Update()
        {
            if (ros == null) return;
            Refresh();
            if (Time.realtimeSinceStartupAsDouble < nextState) return;
            nextState = Time.realtimeSinceStartupAsDouble + 0.05;
            Publish();
        }
    }
}
