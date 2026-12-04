using System;
using System.Collections.Generic;
using RosMessageTypes.Aimdk;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Native simulated MC services, upper-body commands and measured status.</summary>
    [DefaultExecutionOrder(100)]
    public sealed class AimdkMotionController : MonoBehaviour
    {
        public const string StateTopic = "/aima/mc/common/state";
        readonly AimdkMotionState state = new AimdkMotionState();
        readonly Dictionary<ArticulationBody, ArticulationDrive> drives =
            new Dictionary<ArticulationBody, ArticulationDrive>();
        ROSConnection ros;
        AimdkArmHandController limbs;
        Ros2VelocityCommandSubscriber velocity;
        SimulationCommandAuthority authority;
        CompetitionRuntimeController runtime;
        X02LocomotionAgent gait;
        ArticulationBody root;
        Vector3 initialUp;
        float initialHeight;
        float unsafeSince = -1f;
        float nextStatus;
        double lastUpper = double.NegativeInfinity;
        uint episode;
        uint sequence;
        bool wasAllowed;
        bool headStopped = true;
        string appliedMode;
        uint upperReceived, upperAccepted, upperReported;
        double upperArrivalAge, nextUpperDiagnostic;
        string upperAdmission;
        UpperBodyCommandArrayMsg lastUpperMessage;

        public string Action => state.Action;
        public bool UpperBodyMode => state.Action == AimdkMotionState.Upper && !state.Secure;
        public bool UpperBodyStreaming => UpperBodyMode &&
            Time.realtimeSinceStartupAsDouble - lastUpper <= .25;
        public bool AllowsActuation => runtime == null ||
            runtime.State == CompetitionRuntimeController.RuntimeState.Ready ||
            runtime.State == CompetitionRuntimeController.RuntimeState.Running;
        public bool BaseCommandsEnabled => AllowsActuation && !state.Secure && state.SupportsWalking;
        public bool DirectHandCommandsEnabled => AllowsActuation;
        bool Moving => root != null &&
            (root.velocity.magnitude > .04f || root.angularVelocity.magnitude > .10f);
        float Tilt => root == null ? 180f :
            Vector3.Angle(root.transform.TransformDirection(initialUp), Vector3.up);
        bool Upright => root != null && Tilt < 30f &&
            root.transform.position.y > initialHeight - .3f;

        // This only admits a stop. Runtime admission still blocks every external
        // velocity, arm and hand command in these states.
        bool InStoppedLifecycle => runtime != null &&
            (runtime.State == CompetitionRuntimeController.RuntimeState.Paused ||
             runtime.State == CompetitionRuntimeController.RuntimeState.Stopped ||
             runtime.State == CompetitionRuntimeController.RuntimeState.Failed);

        public bool CanHoldStoppedPosture => InStoppedLifecycle &&
            !runtime.RequiresPassiveStop && !state.Secure && !state.PassiveDrive &&
            gait != null && !gait.CompetitionFaultLatched &&
            limbs != null && limbs.HardwareReady && Upright;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        internal static void Install()
        {
            AimdkArmHandController limbs = FindFirstObjectByType<AimdkArmHandController>();
            if (limbs != null && limbs.GetComponent<AimdkMotionController>() == null)
                limbs.gameObject.AddComponent<AimdkMotionController>();
        }

        void Start()
        {
            limbs = GetComponent<AimdkArmHandController>();
            velocity = GetComponent<Ros2VelocityCommandSubscriber>();
            authority = GetComponent<SimulationCommandAuthority>();
            runtime = GetComponent<CompetitionRuntimeController>();
            gait = GetComponentInChildren<X02LocomotionAgent>();
            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>(true))
                if (body.isRoot) root = body;
            if (root != null)
            {
                initialUp = root.transform.InverseTransformDirection(Vector3.up);
                initialHeight = root.transform.position.y;
            }
            if (limbs != null)
                foreach (ArticulationBody body in limbs.ControlledBodyJoints)
                    if (body != null && body.dofCount > 0) drives[body] = body.xDrive;
            episode = runtime != null ? runtime.EpisodeId : 0;
            wasAllowed = AllowsActuation;
            ros = ROSConnection.GetOrCreateInstance();
            ros.ImplementService<GetMcActionRequest, GetMcActionResponse>(
                "/aimdk_5Fmsgs/srv/GetMcAction", _ => new GetMcActionResponse
                {
                    header = new ResponseHeaderMsg(RosTime.Now(), 0),
                    info = ActionInfo()
                });
            ros.ImplementService<SetMcActionRequest, SetMcActionResponse>(
                "/aimdk_5Fmsgs/srv/SetMcAction", SetAction);
            ros.ImplementService<GetAllJointStateRequest, GetAllJointStateResponse>(
                "/aimdk_5Fmsgs/srv/GetAllJointState", _ => limbs.ReadAllJointStates());
            ros.ImplementService<GetHandTypeRequest, GetHandTypeResponse>(
                "/aimdk_5Fmsgs/srv/GetHandType", _ => limbs.ReadHandTypes());
            ros.Subscribe<UpperBodyCommandArrayMsg>("/mc/upper_body_command", ReceiveUpper);
            ros.RegisterPublisher<McCommonStateMsg>(StateTopic, queue_size: 1, latch: true, reliable: false);
            ApplyMode();
        }

        SetMcActionResponse SetAction(SetMcActionRequest request)
        {
            string action = request?.command?.action_desc;
            bool safeStop = action == AimdkMotionState.Passive || action == AimdkMotionState.Damping;
            bool standingStop = action == AimdkMotionState.Stand && CanHoldStoppedPosture;
            int code = !AllowsActuation && !safeStop && !standingStop ? 6 :
                state.SetAction(request?.source, action,
                    limbs != null && limbs.HardwareReady && root != null, Upright, Moving);
            if (code == 0)
            {
                lastUpper = double.NegativeInfinity;
                headStopped = true;
                velocity?.ClearMotionCommands();
                authority?.StopForMotionMode();
                limbs?.StopIndependentMotion();
                ApplyMode();
                Debug.Log($"[AimdkMotion] t={Time.realtimeSinceStartupAsDouble:F3}s; requested={action}; " +
                    $"mode={state.Action}; tilt={Tilt:F2}; height={root?.transform.position.y:F3}.");
            }
            var response = new SetMcActionResponse();
            response.response.header.stamp = RosTime.Now();
            response.response.header.code = code;
            response.response.status.value = code == 0 ? CommonStateMsg.SUCCESS : CommonStateMsg.FAILURE;
            response.response.message = AimdkMotionState.Rejection(code);
            return response;
        }

        McActionInfoMsg ActionInfo() => new McActionInfoMsg
        {
            action_desc = state.Action,
            status = new McActionStatusMsg(
                limbs != null && limbs.HardwareReady ? McActionStatusMsg.RUNNING : McActionStatusMsg.IDLE)
        };

        void ReceiveUpper(UpperBodyCommandArrayMsg message)
        {
            upperReceived++;
            lastUpperMessage = message;
            upperArrivalAge = double.NaN;
            upperAdmission = "actuation/source rejected";
            // The SDK upper_body_control example publishes an unregistered,
            // arbitrary source. MC input-source arbitration governs velocity/
            // body-pose inputs, not this separate joint-position endpoint.
            if (!AllowsActuation || state.Secure || message?.header?.stamp == null ||
                string.IsNullOrWhiteSpace(message.source) || AimdkControlState.IsReserved(message.source))
                return;
            var now = RosTime.Now();
            upperArrivalAge = now.sec + now.nanosec * 1e-9 -
                (message.header.stamp.sec + message.header.stamp.nanosec * 1e-9);
            upperAdmission = "timestamp rejected";
            if (!AimdkMotionState.Fresh(message.header.stamp.nanosec, message.header.stamp.sec,
                now.sec + now.nanosec * 1e-9))
                return;
            upperAdmission = "exclusive owner";
            if (authority != null && authority.OwnsRunningControl) return;
            upperAdmission = "motion mode";
            if (state.Action != AimdkMotionState.Head && state.Action != AimdkMotionState.Upper) return;
            upperAdmission = "arm/hand values rejected";
            if (limbs.ApplyUpperBody(message, state.Action == AimdkMotionState.Head))
            {
                upperAccepted++;
                upperAdmission = "accepted";
                lastUpper = Time.realtimeSinceStartupAsDouble;
                if (state.Action == AimdkMotionState.Head) headStopped = false;
            }
        }

        void Update()
        {
            if (ros == null) return;
            if (upperReceived != upperReported && Time.realtimeSinceStartupAsDouble >= nextUpperDiagnostic)
            {
                upperReported = upperReceived;
                nextUpperDiagnostic = Time.realtimeSinceStartupAsDouble + 1;
                double shoulder = lastUpperMessage?.arm_pos != null && lastUpperMessage.arm_pos.Length > 7
                    ? lastUpperMessage.arm_pos[7] : double.NaN;
                Debug.Log($"[AimdkUpper] received={upperReceived}; accepted={upperAccepted}; " +
                    $"admission={upperAdmission}; age={upperArrivalAge:F6}; mode={state.Action}; " +
                    $"secure={state.Secure}; arm_n={lastUpperMessage?.arm_pos?.Length}; " +
                    $"hand_mode={lastUpperMessage?.hand_sub_mode}; hand_n={lastUpperMessage?.hand_pos?.Length}; " +
                    $"right_shoulder={shoulder:F6}");
            }
            if (runtime != null && episode != runtime.EpisodeId)
                ResetForEpisode();
            bool allowed = AllowsActuation;
            if (wasAllowed && !allowed)
            {
                lastUpper = double.NegativeInfinity;
                headStopped = true;
                velocity?.ClearMotionCommands();
                limbs?.StopIndependentMotion();
            }
            wasAllowed = allowed;
            if (!allowed && runtime != null && runtime.RequiresPassiveStop && !state.PassiveDrive)
            {
                state.Protect();
                ApplyMode();
            }
            if (velocity != null && allowed && !velocity.enabled) velocity.enabled = true;
            bool holdingStoppedPosture = InStoppedLifecycle && state.UsesGait;
            if (!state.PassiveDrive && (allowed || holdingStoppedPosture) && root != null && !Upright)
            {
                if (unsafeSince < 0) unsafeSince = Time.realtimeSinceStartup;
                if (Time.realtimeSinceStartup - unsafeSince >= .25f && !state.Secure)
                {
                    Debug.LogWarning($"[AimdkMotion] t={Time.realtimeSinceStartupAsDouble:F3}s; " +
                        $"posture protection; mode={state.Action}; tilt={Tilt:F2}; " +
                        $"height={root.transform.position.y:F3}; initialHeight={initialHeight:F3}.");
                    state.Protect();
                    lastUpper = double.NegativeInfinity;
                    authority?.StopForMotionMode();
                    velocity?.ClearMotionCommands();
                    limbs?.StopIndependentMotion();
                    ApplyMode();
                }
            }
            else unsafeSince = -1;
            state.ObserveWalking(velocity != null && velocity.RequestedMotion.sqrMagnitude > .0001f);
            if (!headStopped && state.Action == AimdkMotionState.Head &&
                Time.realtimeSinceStartupAsDouble - lastUpper > .25)
            {
                limbs?.HoldMeasuredHeadPose();
                headStopped = true;
            }
            if (Time.realtimeSinceStartup < nextStatus) return;
            nextStatus = Time.realtimeSinceStartup + .1f;
            PublishStatus();
        }

        public void ResetForEpisode()
        {
            episode = runtime != null ? runtime.EpisodeId : 0;
            state.Reset();
            lastUpper = double.NegativeInfinity;
            headStopped = true;
            unsafeSince = -1f;
            initialHeight = gait != null ? gait.StandingResetPosition.y :
                root != null ? root.transform.position.y : initialHeight;
            appliedMode = null;
            wasAllowed = AllowsActuation;
            ApplyMode();
        }

        void ApplyMode()
        {
            if (gait != null) gait.MotionPolicyEnabled = state.UsesGait;
            bool restoreDrives = appliedMode == null || state.PassiveDrive ||
                state.Action == AimdkMotionState.Joint || appliedMode == AimdkMotionState.Passive ||
                appliedMode == AimdkMotionState.Damping || appliedMode == AimdkMotionState.Joint;
            appliedMode = state.Action;
            // Active-mode handovers retain held drive targets. Repeatedly
            // rebasing to gravity-deflected measurements accumulates sag.
            if (!restoreDrives) return;
            foreach (var item in drives)
            {
                ArticulationBody body = item.Key;
                if (body == null || body.dofCount == 0) continue;
                ArticulationDrive drive = item.Value;
                drive.target = body.jointPosition[0] * Mathf.Rad2Deg;
                drive.targetVelocity = 0;
                if (state.Action == AimdkMotionState.Passive)
                {
                    drive.stiffness = drive.damping = drive.forceLimit = 0;
                }
                else if (state.Action == AimdkMotionState.Damping)
                {
                    drive.stiffness = 0;
                    drive.damping = Mathf.Max(drive.damping, 10f);
                }
                body.xDrive = drive;
            }
        }

        void PublishStatus()
        {
            GetHandTypeResponse hands = limbs.ReadHandTypes();
            var message = new McCommonStateMsg
            {
                header = new MessageHeaderMsg(RosTime.Now(), "base_link", sequence++, RosTime.Now()),
                input_source = velocity != null ? velocity.CurrentInputSource : new McInputSourceMsg(),
                action_info = ActionInfo(),
                servo_status = limbs.ReadServoStatus()
            };
            message.runtime_model.waist_status = limbs.WaistBound;
            message.runtime_model.left_hand_status.value = RuntimeHand(hands.left_hands_type.value);
            message.runtime_model.right_hand_status.value = RuntimeHand(hands.right_hands_type.value);
            message.motion_status.player_state.value = (state.Action == AimdkMotionState.Upper ||
                state.Action == AimdkMotionState.Head) && Time.realtimeSinceStartupAsDouble - lastUpper <= .25
                ? McPlayerStateMsg.PLAYING : McPlayerStateMsg.IDLE;
            message.motion_status.control_area.value = state.Action == AimdkMotionState.Head
                ? McControlAreaMsg.HEAD : state.Action == AimdkMotionState.Upper
                ? McControlAreaMsg.LEFT_HAND | McControlAreaMsg.RIGHT_HAND : McControlAreaMsg.NONE;
            message.fsm_state.current_state = state.Secure || state.PassiveDrive
                ? McFsmStateMsg.SAFE : state.Action == AimdkMotionState.Locomotion || Moving
                ? McFsmStateMsg.MOVING : McFsmStateMsg.STABLE;
            message.body_status.value = Upright ? McBodyPoseStatusMsg.MC_BODY_POSE_STAND :
                McBodyPoseStatusMsg.MC_BODY_POSE_UNKOWN;
            message.speed_status.speed_mode.value = BaseCommandsEnabled
                ? McLocomotionSpeedModeMsg.MC_LOCOMOTION_LOW_SPEED : McLocomotionSpeedModeMsg.MC_LOCOMOTION_NONE_SPEED;
            message.speed_status.forward_bounds = Bounds(
                velocity != null ? -velocity.maxReverseSpeed : 0,
                velocity != null ? velocity.maxForwardSpeed : 0);
            message.speed_status.lateral_bounds = Bounds(
                velocity != null ? -velocity.maxLateralSpeed : 0,
                velocity != null ? velocity.maxLateralSpeed : 0);
            message.speed_status.angular_bounds = Bounds(
                velocity != null ? -velocity.maxAngularSpeed : 0,
                velocity != null ? velocity.maxAngularSpeed : 0);
            ros.Publish(StateTopic, message);
        }

        McLocomotionSpeedBoundsMsg Bounds(float minimum, float maximum) =>
            new McLocomotionSpeedBoundsMsg(BaseCommandsEnabled ? minimum : 0, BaseCommandsEnabled ? maximum : 0);

        static int RuntimeHand(byte type) => type == HandTypeMsg.CLAW ? McHandStatusMsg.OMNI_PICKER :
            type == HandTypeMsg.NIMBLE_HANDS ? McHandStatusMsg.OMNI_HAND : 0;

        void OnDestroy()
        {
            if (ros == null) return;
            ros.Unsubscribe("/mc/upper_body_command");
            ros.RemoveUnityService("/aimdk_5Fmsgs/srv/GetMcAction");
            ros.RemoveUnityService("/aimdk_5Fmsgs/srv/SetMcAction");
            ros.RemoveUnityService("/aimdk_5Fmsgs/srv/GetAllJointState");
            ros.RemoveUnityService("/aimdk_5Fmsgs/srv/GetHandType");
        }
    }
}
