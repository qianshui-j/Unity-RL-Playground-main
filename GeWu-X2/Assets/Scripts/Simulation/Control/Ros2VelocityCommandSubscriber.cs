using System;
using UnityEngine;
using UnityEngine.Scripting.APIUpdating;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Aimdk;

namespace NavigationSimulation
{
    /// <summary>
    /// Accepts registered AimDK locomotion commands and drives the configured base executor.
    /// </summary>
    [MovedFrom(true, "NavigationSimulation", "Assembly-CSharp", "ROS2CmdVelSubscriber")]
    public class Ros2VelocityCommandSubscriber : MonoBehaviour
    {
        [Header("ROS Topic Configuration")]
        public string topicName = "/aima/mc/locomotion/velocity";
        public string inputSourceService = "/aimdk_5Fmsgs/srv/SetMcInputSource";
        public bool emulateInputSourceService = true;
        [Tooltip("Optional pre-registered source for isolated transport tests only.")]
        [HideInInspector]
        public string preRegisteredInputSource = "";
        public float maxForwardSpeed = 1.2f;
        public float maxReverseSpeed = 1.0f;
        public float maxLateralSpeed = 1.0f;
        public float maxAngularSpeed = 1.0f;

        [Header("Command acceleration and safety")]
        public float maxForwardAcceleration = 0.45f;
        public float maxLateralAcceleration = 0.45f;
        public float maxAngularAcceleration = 0.50f;
        [Min(0.05f)] public float persistentUnsafeSeconds = 0.20f;
        [Min(1f)] public float hardEnvelopeMultiplier = 1.5f;
        [Min(0f)] public float unsafePenaltySecondsPerSecond = 5f;
        [Min(0.1f)] public float baseCollisionRadius = 0.18f;
        [Min(0.05f)] public float persistentCollisionSeconds = 0.10f;

        [Header("Robot Motion Control")]
        public Rigidbody robotRigidbody;
        [Tooltip("Move the articulation root deterministically from velocity commands.")]
        public bool kinematicBaseExecution;
        [Tooltip("X2 learned locomotion controller. When assigned, ROS commands drive vr/vd/wr instead of teleporting the root Transform.")]
        public X02LocomotionAgent locomotionAgent;
        public float linearSpeedMultiplier = 1.0f;
        public float lateralSpeedMultiplier = 1.0f;
        public float angularSpeedMultiplier = 1.0f;
        [Min(0.05f)] public float commandTimeoutSeconds = 0.5f;
        [Tooltip("Keep the robot still briefly while the physics and gait state settle.")]
        [Min(0f)] public float sensorInitializationHoldSeconds = 2.0f;
        [Tooltip("Settle an explicit navigation stop at the full gait-cycle support boundary.")]
        public bool fullCycleNavigationStop = true;
        [Tooltip("Use the right-lateral support phase for a rightward navigation stop.")]
        public bool directionalLateralSupportStop = true;

        private float rosLinearVelocity = 0.0f;
        private float rosLateralVelocity = 0.0f;
        private float rosAngularVelocity = 0.0f;
        private float startupTime;
        private readonly AimdkControlState control = new AimdkControlState();
        private double previousRosTime = double.NegativeInfinity;
        private ArticulationBody articulationRoot;
        private Vector3 kinematicPosition;
        private Quaternion kinematicYaw = Quaternion.identity;
        private bool unsafeLastStep;
        private float continuousHardUnsafeSeconds;
        private float continuousCollisionSeconds;
        private bool receivedAccelerationUnsafe;
        private bool receivedHardAccelerationUnsafe;
        private bool hasPreviousReceivedCommand;
        private double previousCommandRosTime;
        private Vector3 previousReceivedCommand;
        private readonly RaycastHit[] collisionHits = new RaycastHit[32];
        private Vector3 previousPhysicalPosition;
        private bool hasPreviousPhysicalPosition;
        private bool gaitStopPending;
        private bool gaitStopExplicit;
        private bool gaitStopUseRightLateralSupport;
        private bool explicitStopReceived;

        public float UnsafeCommandSeconds { get; private set; }
        public float SafetyPenaltySeconds { get; private set; }
        public int SafetyViolationCount { get; private set; }
        public bool PersistentUnsafeCommand =>
            continuousHardUnsafeSeconds >= persistentUnsafeSeconds;
        public float PathLengthMeters { get; private set; }
        public Vector3 RequestedMotion => new Vector3(rosLinearVelocity, rosLateralVelocity, rosAngularVelocity);
        public float CollisionBlockedSeconds { get; private set; }
        public int CollisionCount { get; private set; }
        public bool PersistentBaseCollision =>
            continuousCollisionSeconds >= persistentCollisionSeconds;

        private ROSConnection ros;
        private CompetitionPracticeScorer practiceScorer;
        private AimdkMotionController motion;

        public McInputSourceMsg CurrentInputSource => control.CurrentInputSource;

        void Start()
        {
            startupTime = Time.realtimeSinceStartup;
            practiceScorer = GetComponent<CompetitionPracticeScorer>();
            motion = GetComponent<AimdkMotionController>();
            if (robotRigidbody == null)
            {
                robotRigidbody = GetComponent<Rigidbody>();
            }
            articulationRoot = GetComponentInChildren<ArticulationBody>(true);
            while (articulationRoot != null && !articulationRoot.isRoot)
                articulationRoot = articulationRoot.transform.parent != null
                    ? articulationRoot.transform.parent.GetComponent<ArticulationBody>() : null;
            if (articulationRoot != null)
            {
                articulationRoot.immovable = kinematicBaseExecution;
                if (kinematicBaseExecution)
                    SynchronizeKinematicPose();
                else
                {
                    previousPhysicalPosition = articulationRoot.transform.position;
                    hasPreviousPhysicalPosition = true;
                }
            }
            if (!kinematicBaseExecution && locomotionAgent == null)
            {
                locomotionAgent = GetComponentInChildren<X02LocomotionAgent>(true);
            }
            if (locomotionAgent != null)
            {
                // ROS/Nav2 owns velocity selection. The gait network still owns joints.
                locomotionAgent.keyboard = false;
            }
            EnsureTransportRegistered();
        }

        public void EnsureTransportRegistered()
        {
            if (ros != null)
                return;
            ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<McLocomotionVelocityMsg>(topicName, ReceiveVelocity);
            if (emulateInputSourceService)
            {
                ros.ImplementService<SetMcInputSourceRequest, SetMcInputSourceResponse>(
                    inputSourceService, ConfigureSource);
                ros.ImplementService<GetCurrentInputSourceRequest, GetCurrentInputSourceResponse>(
                    "/aimdk_5Fmsgs/srv/GetCurrentInputSource", request =>
                    {
                        var response = new GetCurrentInputSourceResponse();
                        response.response.header.stamp = RosTime.Now();
                        response.response.state.value = CommonStateMsg.SUCCESS;
                        response.input_source = control.CurrentInputSource;
                        return response;
                    });
            }
            else if (!string.IsNullOrWhiteSpace(preRegisteredInputSource))
            {
                ConfigureSimulationSource(preRegisteredInputSource, 40, 1000);
            }
        }

        public bool ConfigureSimulationSource(string source, int priority, int timeoutMs)
        {
            return control.Configure(McInputActionMsg.INPUTACTION_ADD, source, priority, timeoutMs);
        }

        private SetMcInputSourceResponse ConfigureSource(SetMcInputSourceRequest request)
        {
            bool ok = request != null && request.action != null && request.input_source != null &&
                control.Configure(request.action.value,
                request.input_source.name, request.input_source.priority, request.input_source.timeout);
            var response = new SetMcInputSourceResponse();
            response.response.header.stamp = RosTime.Now();
            response.response.header.code = ok ? 0 : 1;
            response.response.state.value = ok ? CommonStateMsg.SUCCESS : CommonStateMsg.FAILURE;
            return response;
        }

        private void ReceiveVelocity(McLocomotionVelocityMsg message)
        {
            if (!isActiveAndEnabled || (motion != null && !motion.BaseCommandsEnabled)) return;
            var stamp = RosTime.Now();
            double now = stamp.sec + stamp.nanosec * 1e-9;
            if (now < previousRosTime)
            {
                control.ClearCommands();
                explicitStopReceived = false;
            }
            previousRosTime = now;
            double wallNow = Time.realtimeSinceStartupAsDouble;
            if (!control.Receive(message, wallNow, now, commandTimeoutSeconds))
                return;
            explicitStopReceived =
                message.forward_velocity == 0 &&
                message.lateral_velocity == 0 &&
                message.angular_velocity == 0;
            // Transport callbacks can deliver several smoothed commands in one Unity
            // frame. Measure acceleration between their validated source stamps,
            // not the identical reception time of that frame.
            double commandTime = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
            Vector3 command = new Vector3(
                (float)message.forward_velocity,
                (float)message.lateral_velocity,
                (float)message.angular_velocity);
            if (command.sqrMagnitude > 1e-6f)
                practiceScorer?.ObserveActivity();
            receivedAccelerationUnsafe = false;
            receivedHardAccelerationUnsafe = false;
            bool commandChanged = !hasPreviousReceivedCommand ||
                (command - previousReceivedCommand).sqrMagnitude > 1e-10f;
            if (hasPreviousReceivedCommand && commandChanged)
            {
                float dt = Mathf.Max(0.001f, (float)(commandTime - previousCommandRosTime));
                Vector3 acceleration = (command - previousReceivedCommand) / dt;
                receivedAccelerationUnsafe =
                    Mathf.Abs(acceleration.x) > maxForwardAcceleration + 0.01f ||
                    Mathf.Abs(acceleration.y) > maxLateralAcceleration + 0.01f ||
                    Mathf.Abs(acceleration.z) > maxAngularAcceleration + 0.01f;
                receivedHardAccelerationUnsafe =
                    Mathf.Abs(acceleration.x) > maxForwardAcceleration * hardEnvelopeMultiplier ||
                    Mathf.Abs(acceleration.y) > maxLateralAcceleration * hardEnvelopeMultiplier ||
                    Mathf.Abs(acceleration.z) > maxAngularAcceleration * hardEnvelopeMultiplier;
            }
            if (commandChanged)
            {
                previousReceivedCommand = command;
                previousCommandRosTime = commandTime;
                hasPreviousReceivedCommand = true;
            }
        }

        void FixedUpdate()
        {
            ObservePhysicalPathLength();
            if (motion != null && !motion.BaseCommandsEnabled)
            {
                StopLocomotion();
                return;
            }
            if (Time.realtimeSinceStartup - startupTime <
                sensorInitializationHoldSeconds)
            {
                StopLocomotion();
                return;
            }

            double sampleTime = Time.realtimeSinceStartupAsDouble;
            var velocity = control.Sample(sampleTime, double.PositiveInfinity);
            bool commandActive = control.HasActiveCommand(sampleTime, double.PositiveInfinity);
            float rawLinear = (float)velocity.forward;
            float rawLateral = (float)velocity.lateral;
            float rawAngular = (float)velocity.angular;
            float requestedLinear = Mathf.Clamp(rawLinear,
                -maxReverseSpeed, maxForwardSpeed);
            float requestedLateral = Mathf.Clamp(rawLateral,
                -maxLateralSpeed, maxLateralSpeed);
            float requestedAngular = Mathf.Clamp(rawAngular,
                -maxAngularSpeed, maxAngularSpeed);

            float dt = Time.fixedDeltaTime;
            if (commandActive)
                UpdateSafetyMetrics(rawLinear, rawLateral, rawAngular, dt);
            else
            {
                unsafeLastStep = false;
                continuousHardUnsafeSeconds = 0f;
            }
            bool rawZero =
                Mathf.Approximately(rawLinear, 0f) &&
                Mathf.Approximately(rawLateral, 0f) &&
                Mathf.Approximately(rawAngular, 0f);
            bool explicitStop = rawZero && (commandActive || explicitStopReceived);
            explicitStopReceived = false;
            if (explicitStop)
            {
                requestedLinear = 0f;
                requestedLateral = 0f;
                requestedAngular = 0f;
            }
            else
            {
                requestedLinear = Mathf.MoveTowards(
                    rosLinearVelocity, requestedLinear, maxForwardAcceleration * dt);
                requestedLateral = Mathf.MoveTowards(
                    rosLateralVelocity, requestedLateral, maxLateralAcceleration * dt);
                requestedAngular = Mathf.MoveTowards(
                    rosAngularVelocity, requestedAngular, maxAngularAcceleration * dt);
            }

            // Stop feeding the previous stride while waiting for the nearest
            // support phase. Otherwise one final half-cycle can overshoot a
            // precise docking pose before the root is locked.
            bool zeroVelocityRequested =
                Mathf.Approximately(requestedLinear, 0f) &&
                Mathf.Approximately(requestedLateral, 0f) &&
                Mathf.Approximately(requestedAngular, 0f);
            if (!kinematicBaseExecution && locomotionAgent != null &&
                zeroVelocityRequested)
            {
                bool locomotionActive =
                    !Mathf.Approximately(locomotionAgent.vr, 0f) ||
                    !Mathf.Approximately(locomotionAgent.vd, 0f) ||
                    !Mathf.Approximately(locomotionAgent.wr, 0f);
                if (!gaitStopPending && locomotionActive)
                {
                    gaitStopPending = true;
                    gaitStopExplicit = explicitStop;
                    // Capture the support side before zeroing the ramp caches
                    // so a rightward stop keeps waiting for the half-cycle
                    // boundary across subsequent ticks and source expiry.
                    gaitStopUseRightLateralSupport =
                        directionalLateralSupportStop &&
                        rosLateralVelocity < -0.01f &&
                        Mathf.Abs(rosLateralVelocity) > Mathf.Abs(rosLinearVelocity);
                }
                else if (gaitStopPending && explicitStop)
                {
                    gaitStopExplicit = true;
                }

                if (gaitStopPending)
                {
                    rosLinearVelocity = 0f;
                    rosLateralVelocity = 0f;
                    rosAngularVelocity = 0f;
                    locomotionAgent.SetLocomotionCommand(0f, 0f, 0f);
                    // Match the support side of the lateral approach instead
                    // of undoing a rightward step by always settling at phase 0.
                    // Other commands retain the full-cycle support boundary.
                    int supportPhase = directionalLateralSupportStop &&
                        gaitStopUseRightLateralSupport
                        ? locomotionAgent.CurrentGaitCycleSteps / 2 : 0;
                    if (gaitStopExplicit && fullCycleNavigationStop &&
                        locomotionAgent.CurrentGaitPhase != supportPhase)
                        return;
                    if (!locomotionAgent.SettleGaitAtSupportPhase(2))
                        return;
                    ClearGaitStopState();
                }
            }
            else if (!zeroVelocityRequested)
                ClearGaitStopState();

            rosLinearVelocity = requestedLinear;
            rosLateralVelocity = requestedLateral;
            rosAngularVelocity = requestedAngular;

            if (locomotionAgent != null)
            {
                if (!kinematicBaseExecution && locomotionAgent.IsRecovering)
                {
                    StopLocomotion();
                    return;
                }
                locomotionAgent.SetLocomotionCommand(
                    rosLinearVelocity * linearSpeedMultiplier,
                    // X2 vd is positive to its local right; ROS linear.y is left.
                    -rosLateralVelocity * lateralSpeedMultiplier,
                    // Unity local yaw has the opposite sign to ROS FLU angular.z.
                    -rosAngularVelocity * angularSpeedMultiplier);
                if (!kinematicBaseExecution)
                    return;
            }

            // ROS FLU +Y points left; Unity transform.right points right.
            Transform motionFrame = kinematicBaseExecution && articulationRoot != null
                ? articulationRoot.transform : transform;
            Vector3 forward = kinematicBaseExecution
                ? kinematicYaw * Vector3.forward : motionFrame.forward;
            Vector3 right = kinematicBaseExecution
                ? kinematicYaw * Vector3.right : motionFrame.right;
            Vector3 linearMove = forward * rosLinearVelocity * linearSpeedMultiplier * dt
                - right * rosLateralVelocity * lateralSpeedMultiplier * dt;
            float turnAmount = -rosAngularVelocity * Mathf.Rad2Deg * angularSpeedMultiplier * dt;
            Quaternion turnRotation = Quaternion.Euler(0f, turnAmount, 0f);

            if (kinematicBaseExecution && articulationRoot != null)
            {
                bool blocked = IsBaseMotionBlocked(linearMove);
                if (blocked)
                {
                    if (continuousCollisionSeconds <= 0f)
                        CollisionCount++;
                    continuousCollisionSeconds += dt;
                    CollisionBlockedSeconds += dt;
                    linearMove = Vector3.zero;
                }
                else
                {
                    continuousCollisionSeconds = 0f;
                }
                kinematicPosition += linearMove;
                kinematicYaw *= turnRotation;
                PathLengthMeters += new Vector2(linearMove.x, linearMove.z).magnitude;
                float gaitBlend = locomotionAgent != null
                    ? Mathf.Clamp01(locomotionAgent.CurrentGaitAmplitude / 40f) : 0f;
                float phase = locomotionAgent != null
                    ? Mathf.PI * locomotionAgent.CurrentGaitPhase / 30f : 0f;
                float motion = Mathf.Clamp01(
                    Mathf.Abs(rosLinearVelocity) / Mathf.Max(0.01f,
                        rosLinearVelocity >= 0f ? maxForwardSpeed : maxReverseSpeed) +
                    Mathf.Abs(rosLateralVelocity) / Mathf.Max(0.01f, maxLateralSpeed) +
                    Mathf.Abs(rosAngularVelocity) / Mathf.Max(0.01f, maxAngularSpeed));
                float bob = Mathf.Abs(Mathf.Sin(phase)) * 0.006f * gaitBlend * motion;
                float roll = Mathf.Sin(phase) * 1.2f * gaitBlend * motion;
                float pitch = Mathf.Sin(phase * 2f) * 0.5f * gaitBlend * motion;
                articulationRoot.TeleportRoot(
                    kinematicPosition + Vector3.up * bob,
                    kinematicYaw * Quaternion.Euler(pitch, 0f, roll));
                articulationRoot.velocity = Vector3.zero;
                articulationRoot.angularVelocity = Vector3.zero;
            }
            else if (robotRigidbody != null && !robotRigidbody.isKinematic)
            {
                robotRigidbody.MovePosition(robotRigidbody.position + linearMove);
                robotRigidbody.MoveRotation(robotRigidbody.rotation * turnRotation);
            }
            else
            {
                transform.position += linearMove;
                transform.rotation *= turnRotation;
            }
        }

        void ObservePhysicalPathLength()
        {
            if (kinematicBaseExecution || articulationRoot == null)
                return;

            Vector3 current = articulationRoot.transform.position;
            if (hasPreviousPhysicalPosition)
            {
                Vector3 delta = current - previousPhysicalPosition;
                delta.y = 0f;
                // A reset can teleport the root; a physical step cannot move 20 cm in 10 ms.
                if (delta.sqrMagnitude < 0.04f)
                    PathLengthMeters += delta.magnitude;
            }
            previousPhysicalPosition = current;
            hasPreviousPhysicalPosition = true;
        }

        void OnDisable()
        {
            ClearMotionCommands();
        }

        public void ClearMotionCommands()
        {
            control.ClearCommands();
            rosLinearVelocity = 0.0f;
            rosLateralVelocity = 0.0f;
            rosAngularVelocity = 0.0f;
            StopLocomotion();
        }

        public void ResetSafetyMetrics()
        {
            UnsafeCommandSeconds = 0f;
            SafetyPenaltySeconds = 0f;
            SafetyViolationCount = 0;
            PathLengthMeters = 0f;
            hasPreviousPhysicalPosition = articulationRoot != null;
            if (hasPreviousPhysicalPosition)
                previousPhysicalPosition = articulationRoot.transform.position;
            CollisionBlockedSeconds = 0f;
            CollisionCount = 0;
            unsafeLastStep = false;
            continuousHardUnsafeSeconds = 0f;
            continuousCollisionSeconds = 0f;
            receivedAccelerationUnsafe = false;
            receivedHardAccelerationUnsafe = false;
            hasPreviousReceivedCommand = false;
            rosLinearVelocity = 0f;
            rosLateralVelocity = 0f;
            rosAngularVelocity = 0f;
        }

        public void SynchronizeKinematicPose()
        {
            if (articulationRoot == null)
                return;
            kinematicPosition = articulationRoot.transform.position;
            Vector3 forward = Vector3.ProjectOnPlane(
                articulationRoot.transform.forward, Vector3.up);
            kinematicYaw = forward.sqrMagnitude > 1e-6f
                ? Quaternion.LookRotation(forward.normalized, Vector3.up)
                : Quaternion.identity;
        }

        private void UpdateSafetyMetrics(
            float rawLinear, float rawLateral, float rawAngular, float dt)
        {
            bool speedLimited =
                rawLinear > maxForwardSpeed + 1e-4f ||
                rawLinear < -maxReverseSpeed - 1e-4f ||
                Mathf.Abs(rawLateral) > maxLateralSpeed + 1e-4f ||
                Mathf.Abs(rawAngular) > maxAngularSpeed + 1e-4f;
            bool unsafeNow = speedLimited || receivedAccelerationUnsafe;
            if (unsafeNow)
            {
                UnsafeCommandSeconds += dt;
                SafetyPenaltySeconds += dt * unsafePenaltySecondsPerSecond;
                if (!unsafeLastStep)
                    SafetyViolationCount++;
            }
            unsafeLastStep = unsafeNow;

            bool hardUnsafe = speedLimited || receivedHardAccelerationUnsafe;
            if (hardUnsafe && continuousHardUnsafeSeconds <= 0f)
            {
                Debug.LogWarning(
                    $"[BaseSafety] Hard command: velocity=({rawLinear:F3}, " +
                    $"{rawLateral:F3}, {rawAngular:F3}), " +
                    $"hardAcceleration={receivedHardAccelerationUnsafe}.", this);
            }
            continuousHardUnsafeSeconds = hardUnsafe
                ? continuousHardUnsafeSeconds + dt : 0f;
        }

        private bool IsBaseMotionBlocked(Vector3 linearMove)
        {
            float distance = linearMove.magnitude;
            if (distance <= 1e-6f || articulationRoot == null)
                return false;

            Vector3 rootPosition = kinematicPosition;
            Vector3 lower = rootPosition + Vector3.up * -0.45f;
            Vector3 upper = rootPosition + Vector3.up * -0.15f;
            int hitCount = Physics.CapsuleCastNonAlloc(
                lower, upper, baseCollisionRadius, linearMove / distance,
                collisionHits, distance + 0.01f, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < hitCount; i++)
            {
                Collider collider = collisionHits[i].collider;
                if (collider == null || collider.transform.IsChildOf(transform))
                    continue;
                if (Vector3.Dot(collisionHits[i].normal, Vector3.up) > 0.7f)
                    continue;
                if (collider.GetComponentInParent<ElderCareTargetItem>() != null)
                    continue;
                if (continuousCollisionSeconds <= 0f)
                    Debug.LogWarning($"[BaseSafety] Motion blocked by {collider.name}.", this);
                return true;
            }
            return false;
        }

        private void ClearGaitStopState()
        {
            gaitStopPending = false;
            gaitStopExplicit = false;
            gaitStopUseRightLateralSupport = false;
        }

        private void StopLocomotion()
        {
            ClearGaitStopState();
            explicitStopReceived = false;
            rosLinearVelocity = 0f;
            rosLateralVelocity = 0f;
            rosAngularVelocity = 0f;
            if (locomotionAgent != null)
                locomotionAgent.RequestStationaryStop();
        }
    }
}
