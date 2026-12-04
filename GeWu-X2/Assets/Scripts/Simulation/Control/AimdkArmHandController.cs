using System;
using System.Collections.Generic;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using Unity.Robotics.UrdfImporter;
using RosMessageTypes.Aimdk;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Emulates the AimDK arm and claw HAL on the live articulation.</summary>
    public sealed class AimdkArmHandController : MonoBehaviour
    {
        public string armCommandTopic = "/aima/hal/joint/arm/command";
        public string armStateTopic = "/aima/hal/joint/arm/state";
        public string headStateTopic = "/aima/hal/joint/head/state";
        public string waistStateTopic = "/aima/hal/joint/waist/state";
        public string legStateTopic = "/aima/hal/joint/leg/state";
        public string handCommandTopic = "/aima/hal/joint/hand/command";
        public string handStateTopic = "/aima/hal/joint/hand/state";
        [Min(1f)] public float publishFrequency = 50f;
        [Min(1f)] public float headPublishFrequency = 50f;
        [Min(0.05f)] public float commandTimeoutSeconds = 0.25f;
        [Min(0f)] public float defaultStiffness = 20f;
        [Min(0f)] public float defaultDamping = 2f;
        [Min(0f)] public float maximumForce = 200f;
        [Range(0.0005f, 0.003f)] public float graspContactTolerance = 0.001f;
        [Range(0f, 1f)] public float captureClosureThreshold = 0.25f;
        [Range(0f, 1f)] public float releaseClosureThreshold = 0.25f;
        [Min(0f)] public float contactLossGraceSeconds = 0.50f;
        [Min(0f)] public float clawMaximumSpeed = 3f;
        [Min(0f)] public float clawMaximumAcceleration = 12f;
        [Min(0f)] public float clawMaximumTorque = 1.4f;
        [Min(1f)] public float handPublishFrequency = 200f;

        static readonly string[] JointNames =
        {
            "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
            "left_shoulder_yaw_joint", "left_elbow_joint",
            "left_wrist_yaw_joint", "left_wrist_pitch_joint",
            "left_wrist_roll_joint", "right_shoulder_pitch_joint",
            "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
            "right_elbow_joint", "right_wrist_yaw_joint",
            "right_wrist_pitch_joint", "right_wrist_roll_joint"
        };

        static readonly Vector2[] JointLimits =
        {
            new Vector2(-3.08f, 2.04f), new Vector2(-0.061f, 2.993f),
            new Vector2(-2.556f, 2.556f), new Vector2(-2.3556f, 0f),
            new Vector2(-2.556f, 2.556f), new Vector2(-0.558f, 0.558f),
            new Vector2(-1.571f, 0.724f), new Vector2(-3.08f, 2.04f),
            new Vector2(-2.993f, 0.061f), new Vector2(-2.556f, 2.556f),
            new Vector2(-2.3556f, 0f), new Vector2(-2.556f, 2.556f),
            new Vector2(-0.558f, 0.558f), new Vector2(-0.724f, 1.571f)
        };

        static readonly string[] BodyJointNames =
        {
            "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
            "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
            "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
            "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
            "waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint",
            "head_yaw_joint", "head_pitch_joint"
        };
        readonly ArticulationBody[] bodyJoints = new ArticulationBody[BodyJointNames.Length];

        readonly Dictionary<string, int> jointIndex = new Dictionary<string, int>();
        readonly ArticulationBody[] joints = new ArticulationBody[JointNames.Length];
        readonly ArticulationDrive[] initialArmDrives = new ArticulationDrive[JointNames.Length];
        readonly bool[] initialArmPoseCaptured = new bool[JointNames.Length];
        readonly float[] requestedArmPositions = new float[JointNames.Length];
        readonly float[] armTrackingBias = new float[JointNames.Length];
        readonly bool[] armTargetReceived = new bool[JointNames.Length];
        readonly double[] armTargetChangedAt = new double[JointNames.Length];
        const double ArmTargetSettlingSeconds = .05;
        ROSConnection ros;
        OmniHandGripperController grippers;
        double lastArmCommandTime = double.NegativeInfinity;
        double lastHandCommandTime = double.NegativeInfinity;
        double nextArmPublish, nextHeadPublish, nextWaistPublish, nextLegPublish;
        double nextJointCapture;
        JointStateArrayMsg armSample, headSample, waistSample, legSample;
        JointStateArrayMsg publishedArmSample, publishedHeadSample, publishedWaistSample, publishedLegSample;
        uint sequence;
        bool armTimedOut = true;
        bool handTimedOut = true;
        bool headTimedOut = true;
        AimdkMotionController motion;
        double nextHandPublish;
        double nextServoPublish;
        HandStateArrayMsg handSample;
        readonly ClawGripObservation[] handGrips = { new ClawGripObservation(), new ClawGripObservation() };
        readonly ClawTravelObservation[] handTravel = { new ClawTravelObservation(), new ClawTravelObservation() };
        readonly GripperJawContactSensor[] handContactSensors = new GripperJawContactSensor[4];
        double nextHandContactBind;
        HandStateMsg[] lastLeftHandState = Array.Empty<HandStateMsg>();
        HandStateMsg[] lastRightHandState = Array.Empty<HandStateMsg>();
        ArticulationBody articulationRoot;
        readonly List<float> driveForces = new List<float>();
        readonly List<int> dofStarts = new List<int>();
        readonly float[] handProgressAt = { -1f, -1f };
        readonly float[] previousMeasuredOpening = { 0f, 0f };
        CompetitionRuntimeController competitionRuntime;
        CompetitionPracticeScorer practiceScorer;
        Transform rightGripperBase;
        Transform leftGripperBase;
        ElderCareTargetItem heldTarget;
        bool heldByRight;
        bool rightGripContactLatched;
        bool leftGripContactLatched;
        bool releaseRequested;
        bool rightCaptureRequested;
        bool leftCaptureRequested;
        float lostContactSince = -1f;
        float bestContactDistance = float.PositiveInfinity;
        float nextGripDiagnosticTime;

        public float LastNarrowContactDistance { get; private set; } = -1f;
        public float LastWideContactDistance { get; private set; } = -1f;
        public Vector3 LastNarrowContactOffset { get; private set; }
        public Vector3 LastWideContactOffset { get; private set; }

        void Awake()
        {
            if (SimulationCommandAuthority.Requested)
            {
                // Retain the same physical position hold before ownership as
                // during native execution. The old weak idle drive let the
                // passive hand sag into the thigh before planning began.
                defaultStiffness = 500f;
                defaultDamping = 40f;
            }
            // Distances are diagnostics only. Holding requires current physical
            // contacts with both jaws; no attachment or force acts on the object.
            graspContactTolerance = Mathf.Clamp(graspContactTolerance, 0.0005f, 0.003f);
            for (int i = 0; i < JointNames.Length; i++)
                jointIndex[JointNames[i]] = i;
            BindAndPrepareArms();
            // Resolve the large arm/object mass ratio with enough iterations
            // for opposed finger contacts to converge in the same step.
            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>(true))
            {
                body.solverIterations = Mathf.Max(body.solverIterations, PortableGraspSimulation.Requested ? 128 : 32);
                body.solverVelocityIterations = Mathf.Max(body.solverVelocityIterations, PortableGraspSimulation.Requested ? 32 : 16);
            }
            grippers = FindFirstObjectByType<OmniHandGripperController>();
            competitionRuntime = GetComponent<CompetitionRuntimeController>();
            practiceScorer = GetComponent<CompetitionPracticeScorer>();
            rightGripperBase = FindChild(transform, "R_omnipicker_base_link");
            leftGripperBase = FindChild(transform, "L_omnipicker_base_link");
            if (rightGripperBase == null && joints[13] != null)
                rightGripperBase = joints[13].transform;
            InstallContactMonitors(rightGripperBase);
            InstallContactMonitors(leftGripperBase);
            BindHandContactSensors();
            if (grippers != null)
                grippers.enableManualTest = false;
        }

        void InstallContactMonitors(Transform gripper)
        {
            if (gripper == null)
                return;
            foreach (Collider collider in gripper.GetComponentsInChildren<Collider>(true))
            {
                ArticulationBody body = collider.GetComponentInParent<ArticulationBody>();
                GameObject receiver = body != null ? body.gameObject : collider.gameObject;
                var monitor = receiver.GetComponent<CompetitionGripperContactMonitor>();
                if (monitor == null)
                    monitor = receiver.AddComponent<CompetitionGripperContactMonitor>();
                monitor.runtime = competitionRuntime;
                monitor.robotRoot = transform;
            }
        }

        void BindHandContactSensors()
        {
            for (int index = 0; index < handContactSensors.Length; index++)
            {
                var sensor = handContactSensors[index];
                if (sensor != null && (sensor.contactFrame == null ||
                    !sensor.contactFrame.IsChildOf(transform)))
                    handContactSensors[index] = null;
                if (handContactSensors[index] == null || !handContactSensors[index].Available)
                    handContactSensors[index] = GripperJawContactSensor.Bind(
                        FindChild(transform, GripperJawContactSensor.PadName(index >= 2, index % 2 == 0)),
                        transform);
            }
        }

        bool HandContactAvailable(bool right)
        {
            int side = right ? 1 : 0, offset = side * 2;
            if (HandSensorsAvailable(offset)) return true;
            handGrips[side].Reset();
            double now = Time.realtimeSinceStartupAsDouble;
            if (now >= nextHandContactBind)
            {
                nextHandContactBind = now + .5;
                BindHandContactSensors();
            }
            return HandSensorsAvailable(offset);
        }

        bool HandSensorsAvailable(int offset)
        {
            return handContactSensors[offset] != null && handContactSensors[offset + 1] != null &&
                handContactSensors[offset].Available && handContactSensors[offset + 1].Available &&
                handContactSensors[offset].contactFrame != null &&
                handContactSensors[offset].contactFrame.IsChildOf(transform) &&
                handContactSensors[offset + 1].contactFrame != null &&
                handContactSensors[offset + 1].contactFrame.IsChildOf(transform);
        }

        void Start()
        {
            if (!AllArmsBound())
                BindAndPrepareArms();
            if (grippers == null)
                grippers = FindFirstObjectByType<OmniHandGripperController>();
            if (competitionRuntime == null)
                competitionRuntime = GetComponent<CompetitionRuntimeController>();
            if (practiceScorer == null)
                practiceScorer = GetComponent<CompetitionPracticeScorer>();
            motion = GetComponent<AimdkMotionController>();
            BindHandContactSensors();
            ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<JointCommandArrayMsg>(armCommandTopic, ReceiveArmCommand);
            ros.Subscribe<HandCommandArrayMsg>(handCommandTopic, ReceiveHandCommand);
            ros.RegisterPublisher<JointStateArrayMsg>(armStateTopic, 1, latch: true, reliable: false);
            ros.RegisterPublisher<JointStateArrayMsg>(headStateTopic, 1, latch: true, reliable: false);
            ros.RegisterPublisher<JointStateArrayMsg>(waistStateTopic, 1, latch: true, reliable: false);
            ros.RegisterPublisher<JointStateArrayMsg>(legStateTopic, 1, latch: true, reliable: false);
            ros.RegisterPublisher<HandStateArrayMsg>(handStateTopic, 16, latch: true, reliable: false);
            ros.RegisterPublisher<StringMsg>("/x2_sim/gripper/servo_state", 2);
        }

        void FixedUpdate()
        {
            // Migration execution uses only commanded finite-force joint
            // drives. Target lookup below is independent judge observation;
            // it must never alter a migrated gripper's servo or setpoint.
            SimulationCommandAuthority authority = GetComponent<SimulationCommandAuthority>();
            bool independentControl = authority != null || motion != null;
            if (independentControl && CommandsEnabled() && grippers != null)
            {
                UpdateClawContactHold(false);
                UpdateClawContactHold(true);
            }
            if (releaseRequested && heldTarget != null && grippers != null)
            {
                float closure = heldByRight ? grippers.rightClosure : grippers.leftClosure;
                if (closure <= releaseClosureThreshold)
                    ReleaseHeldTarget();
            }
            if (heldTarget != null)
            {
                bool hasContact = HasGripperContact(
                    heldTarget, heldByRight ? rightGripperBase : leftGripperBase);
                if (hasContact)
                    lostContactSince = -1f;
                else if (lostContactSince < 0f)
                    lostContactSince = Time.realtimeSinceStartup;
                else if (Time.realtimeSinceStartup - lostContactSince >= contactLossGraceSeconds)
                    ReleaseAfterContactLoss();
            }
            if (heldTarget == null)
            {
                bestContactDistance = float.PositiveInfinity;
                LastNarrowContactDistance = LastWideContactDistance = -1f;
                LastNarrowContactOffset = LastWideContactOffset = Vector3.zero;
                if (rightCaptureRequested || independentControl)
                    TryCaptureTarget(true);
                if ((leftCaptureRequested || independentControl) && heldTarget == null)
                    TryCaptureTarget(false);
            }
            if (!independentControl)
            {
                ApplyGripForceHold(true);
                ApplyGripForceHold(false);
            }
            if (heldTarget != null && Time.time >= nextGripDiagnosticTime)
            {
                nextGripDiagnosticTime = Time.time + 0.5f;
                LogGraspGeometry("hold", heldTarget,
                    heldByRight ? rightGripperBase : leftGripperBase, heldByRight);
            }
            double now = Time.realtimeSinceStartupAsDouble;
            // Finite SDK trajectories stop streaming when complete. In upper-body
            // position mode the last admitted goal remains the servo reference.
            // Explicit stop, mode changes, pause, reset and lease expiry still
            // clear targets and hold measured joints.
            if (!armTimedOut && now - lastArmCommandTime > commandTimeoutSeconds &&
                !(authority != null && authority.OwnsRunningControl) &&
                !(motion != null && motion.UpperBodyMode))
            {
                armTimedOut = true;
                HoldMeasuredArmPose();
            }
            if (!handTimedOut && now - lastHandCommandTime > commandTimeoutSeconds)
                handTimedOut = true;
            UpdateArmPositionTracking(authority);
            if (ros != null)
            {
                CaptureJointStates();
                PublishJointStates();
                CaptureHandState();
                PublishHandState();
                PublishClawServoState();
            }
        }

        void UpdateClawContactHold(bool right)
        {
            if (!grippers.ContactHold(right).Requested) return;
            int offset = right ? 2 : 0;
            bool available = HandContactAvailable(right);
            var hand = right ? grippers.rightHand : grippers.leftHand;
            float effort = (float)((Math.Abs(MeasuredEffort(hand.pickerNarrowJaw)) +
                Math.Abs(MeasuredEffort(hand.pickerWideJaw))) * .5 / Math.Max(.001, clawMaximumTorque));
            Rigidbody body = available ? handContactSensors[offset].OpposingBody(
                handContactSensors[offset + 1], grippers.ContactHold(right).Body as Rigidbody) : null;
            grippers.ObserveClawContact(right, body, available, effort);
        }

        [Serializable]
        sealed class ClawServoSample
        {
            public bool enabled, requested, holding, ready, fault;
            public string mode;
            public float requested_opening, narrow_deg, wide_deg, narrow_speed_degps, wide_speed_degps;
            public float narrow_target_deg, wide_target_deg, narrow_effort_nm, wide_effort_nm;
            public float narrow_limit_nm, wide_limit_nm, preload_deg, stiffness, damping;
        }

        [Serializable]
        sealed class ClawServoState
        {
            public int schema_version = 1;
            public uint episode_id;
            public int stamp_sec;
            public uint stamp_nanosec;
            public double physics_time;
            public ClawServoSample left, right;
        }

        ClawServoSample ClawServo(bool right)
        {
            var hand = right ? grippers.rightHand : grippers.leftHand;
            var hold = grippers.ContactHold(right);
            return new ClawServoSample
            {
                enabled = grippers.enableClawContactHold, requested = hold.Requested,
                holding = hold.Holding, ready = hold.Ready, fault = hold.Fault, mode = hold.Mode,
                requested_opening = hold.Opening,
                narrow_deg = (float)JointValue(hand.pickerNarrowJaw, true) * Mathf.Rad2Deg,
                wide_deg = (float)JointValue(hand.pickerWideJaw, true) * Mathf.Rad2Deg,
                narrow_speed_degps = hold.NarrowSpeed, wide_speed_degps = hold.WideSpeed,
                narrow_target_deg = hand.pickerNarrowJaw != null ? hand.pickerNarrowJaw.xDrive.target : 0,
                wide_target_deg = hand.pickerWideJaw != null ? hand.pickerWideJaw.xDrive.target : 0,
                narrow_effort_nm = (float)MeasuredEffort(hand.pickerNarrowJaw),
                wide_effort_nm = (float)MeasuredEffort(hand.pickerWideJaw),
                narrow_limit_nm = hand.pickerNarrowJaw != null ? hand.pickerNarrowJaw.xDrive.forceLimit : 0,
                wide_limit_nm = hand.pickerWideJaw != null ? hand.pickerWideJaw.xDrive.forceLimit : 0,
                preload_deg = grippers.contactPreloadDegrees,
                stiffness = hand.pickerNarrowJaw != null ? hand.pickerNarrowJaw.xDrive.stiffness : 0,
                damping = hand.pickerNarrowJaw != null ? hand.pickerNarrowJaw.xDrive.damping : 0
            };
        }

        void PublishClawServoState()
        {
            if (grippers == null || Time.fixedTimeAsDouble < nextServoPublish) return;
            nextServoPublish = Time.fixedTimeAsDouble + .01;
            var stamp = RosTime.FixedNow();
            ros.Publish("/x2_sim/gripper/servo_state", new StringMsg(JsonUtility.ToJson(new ClawServoState
            {
                episode_id = competitionRuntime != null ? competitionRuntime.EpisodeId : 0,
                stamp_sec = stamp.sec, stamp_nanosec = stamp.nanosec,
                physics_time = Time.fixedTimeAsDouble, left = ClawServo(false), right = ClawServo(true)
            })));
        }

        void UpdateArmPositionTracking(SimulationCommandAuthority authority)
        {
            if (!(authority != null && authority.OwnsRunningControl) &&
                !(motion != null && motion.UpperBodyMode) || armTimedOut || !CommandsEnabled())
                return;
            double now = Time.realtimeSinceStartupAsDouble;
            for (int index = 0; index < joints.Length; index++)
            {
                ArticulationBody joint = joints[index];
                if (!armTargetReceived[index] || joint == null || joint.dofCount != 1)
                    continue;
                Vector2 limits = JointLimits[index];
                // Motion lag is not static-load error. Retain load compensation,
                // but advance it only after the streamed position has stopped changing.
                if (now - armTargetChangedAt[index] >= ArmTargetSettlingSeconds)
                    armTrackingBias[index] = AdvanceArmTrackingBias(armTrackingBias[index],
                        requestedArmPositions[index], joint.jointPosition[0],
                        limits.x, limits.y, Time.fixedDeltaTime);
                ArticulationDrive drive = joint.xDrive;
                drive.target = (requestedArmPositions[index] + armTrackingBias[index]) * Mathf.Rad2Deg;
                joint.xDrive = drive;
            }
        }

        static float AdvanceArmTrackingBias(float bias, float requested, float measured,
            float lowerLimit, float upperLimit, float stepSeconds)
        {
            if (!Finite(bias) || !Finite(requested) || !Finite(measured) ||
                !Finite(lowerLimit) || !Finite(upperLimit) || !Finite(stepSeconds) ||
                lowerLimit > upperLimit || stepSeconds <= 0f)
                return 0f;
            requested = Mathf.Clamp(requested, lowerLimit, upperLimit);
            float error = requested - measured;
            float correction = Mathf.Abs(error) <= .002f ? 0f :
                error - Mathf.Sign(error) * .002f;
            float increment = Mathf.Clamp(correction, -.06f, .06f) * Mathf.Min(stepSeconds, .02f);
            return Mathf.Clamp(bias + increment, -.15f, .15f);
        }

        // Navigation leaves the arm drives at their existing targets. This
        // compatibility helper no longer adds a gait-dependent shoulder swing.
        public static float NavigationSwing(float forward, float lateral,
            float gaitAmplitude, int gaitPhase) => 0f;

        void Update()
        {
            if (ros == null)
                return;
            PublishHandState();
            PublishJointStates();
        }

        void OnDisable()
        {
            ClearCommands();
            ClearHandFeedback();
            armSample = headSample = waistSample = legSample = null;
            publishedArmSample = publishedHeadSample = publishedWaistSample = publishedLegSample = null;
            nextArmPublish = nextHeadPublish = nextWaistPublish = nextLegPublish = 0;
            nextJointCapture = 0;
        }

        void ClearHandFeedback()
        {
            nextServoPublish = 0;
            handSample = null;
            nextHandPublish = 0;
            nextHandContactBind = 0;
            lastLeftHandState = lastRightHandState = Array.Empty<HandStateMsg>();
            handProgressAt[0] = handProgressAt[1] = -1f;
            foreach (var grip in handGrips) grip.Reset();
            foreach (var travel in handTravel) travel.Reset();
            foreach (var sensor in handContactSensors)
                if (sensor != null) sensor.Clear();
        }

        public void ClearCommands(bool releaseHeldTarget = true)
        {
            grippers?.ResetContactHolds();
            bool holdMeasuredPose = GetComponent<SimulationCommandAuthority>() == null ||
                ShouldHoldMeasuredArmPose(false, armTimedOut);
            if (!armTimedOut)
            {
                for (int index = 0; index < joints.Length; index++)
                    if (armTargetReceived[index] && joints[index] != null && joints[index].dofCount == 1)
                        Debug.Log($"[ArmTracking] stop joint={JointNames[index]} " +
                            $"requested_rad={requestedArmPositions[index]:F6} " +
                            $"measured_rad={joints[index].jointPosition[0]:F6} " +
                            $"bias_rad={armTrackingBias[index]:F6}", this);
            }
            Array.Clear(armTrackingBias, 0, armTrackingBias.Length);
            Array.Clear(armTargetReceived, 0, armTargetReceived.Length);
            if (competitionRuntime != null && competitionRuntime.ActiveTarget != null)
                LogGraspGeometry("stop", competitionRuntime.ActiveTarget, rightGripperBase, true);
            lastArmCommandTime = double.NegativeInfinity;
            lastHandCommandTime = double.NegativeInfinity;
            armTimedOut = true;
            handTimedOut = true;
            if (holdMeasuredPose)
                HoldMeasuredArmPose();
            HoldMeasuredHeadPose();
            if (releaseHeldTarget)
            {
                rightCaptureRequested = false;
                leftCaptureRequested = false;
                rightGripContactLatched = false;
                leftGripContactLatched = false;
                ReleaseHeldTarget();
            }
        }

        public bool HardwareReady => AllArmsBound() && grippers != null &&
            ValidHandType(HandType(false)) && ValidHandType(HandType(true));

        static bool ValidHandType(byte type) => type == HandTypeMsg.CLAW || type == HandTypeMsg.NIMBLE_HANDS;

        internal IEnumerable<ArticulationBody> ControlledBodyJoints
        {
            get
            {
                foreach (var joint in joints) yield return joint;
                foreach (var joint in bodyJoints) yield return joint;
            }
        }

        public bool WaistBound => bodyJoints[12] != null && bodyJoints[13] != null && bodyJoints[14] != null;

        public GetHandTypeResponse ReadHandTypes() => new GetHandTypeResponse
        {
            left_hands_type = new HandTypeMsg(HandType(false)),
            right_hands_type = new HandTypeMsg(HandType(true))
        };

        byte HandType(bool right)
        {
            if (grippers == null || !grippers.isActiveAndEnabled) return HandTypeMsg.NONE;
            var hand = right ? grippers.rightHand : grippers.leftHand;
            if (hand.HasOmniPicker) return hand.pickerNarrowJaw.dofCount == 1 &&
                hand.pickerWideJaw.dofCount == 1 &&
                hand.pickerNarrowJaw.gameObject.activeInHierarchy &&
                hand.pickerWideJaw.gameObject.activeInHierarchy &&
                Finite(JointValue(hand.pickerNarrowJaw, true)) &&
                Finite(JointValue(hand.pickerWideJaw, true)) ? HandTypeMsg.CLAW : HandTypeMsg.ERROR;
            foreach (var joint in OmniHandGripperController.ActiveFingerJoints(hand))
                if (joint == null) return HandTypeMsg.NONE;
            return HandTypeMsg.NIMBLE_HANDS;
        }

        public GetAllJointStateResponse ReadAllJointStates()
        {
            ReadDriveForces();
            var response = new GetAllJointStateResponse();
            var arms = new List<RosMessageTypes.Aimdk.JointStateMsg>();
            var heads = new List<RosMessageTypes.Aimdk.JointStateMsg>();
            var waists = new List<RosMessageTypes.Aimdk.JointStateMsg>();
            var legs = new List<RosMessageTypes.Aimdk.JointStateMsg>();
            for (int i = 0; i < joints.Length; i++) arms.Add(JointState(JointNames[i], joints[i]));
            for (int i = 0; i < bodyJoints.Length; i++)
                (i < 12 ? legs : i < 15 ? waists : heads).Add(JointState(BodyJointNames[i], bodyJoints[i]));
            response.arm_joints = arms.ToArray();
            response.head_joints = heads.ToArray();
            response.waist_joints = waists.ToArray();
            response.leg_joints = legs.ToArray();
            response.reponse.header.stamp = RosTime.Now();
            bool valid = ValidJointStates(response.arm_joints) && ValidJointStates(response.head_joints) &&
                ValidJointStates(response.waist_joints) && ValidJointStates(response.leg_joints);
            response.reponse.header.code = valid ? 0 : 1;
            response.reponse.status.value = valid ? CommonStateMsg.SUCCESS : CommonStateMsg.FAILURE;
            response.reponse.message = valid ? "Measured joint states." : "Joint feedback unavailable.";
            return response;
        }

        static bool ValidJointStates(RosMessageTypes.Aimdk.JointStateMsg[] states)
        {
            foreach (var state in states)
                if (state.error_code != 0 || double.IsNaN(state.position) || double.IsInfinity(state.position) ||
                    double.IsNaN(state.velocity) || double.IsInfinity(state.velocity) ||
                    double.IsNaN(state.effort) || double.IsInfinity(state.effort))
                    return false;
            return true;
        }

        RosMessageTypes.Aimdk.JointStateMsg JointState(string name, ArticulationBody joint) =>
            new RosMessageTypes.Aimdk.JointStateMsg(name,
                joint != null ? JointValue(joint, true) : double.NaN,
                joint != null ? JointValue(joint, false) : double.NaN,
                MeasuredEffort(joint),
                (ushort)(joint == null ? 1 : 0));

        public McServoStatusMsg ReadServoStatus() => new McServoStatusMsg
        {
            head_yaw_offset = JointValue(bodyJoints[15], true),
            head_pitch_offset = JointValue(bodyJoints[16], true),
            waist_yaw_offset = JointValue(bodyJoints[12], true),
            waist_pitch_offset = JointValue(bodyJoints[13], true),
            waist_roll_offset = JointValue(bodyJoints[14], true)
        };

        public void HoldMeasuredHeadPose()
        {
            if (headTimedOut) return;
            headTimedOut = true;
            for (int index = 15; index < 17; index++)
            {
                ArticulationBody joint = bodyJoints[index];
                if (joint == null || joint.dofCount == 0) continue;
                var drive = joint.xDrive;
                drive.target = joint.jointPosition[0] * Mathf.Rad2Deg;
                drive.targetVelocity = 0;
                joint.xDrive = drive;
            }
        }

        public bool ApplyUpperBody(UpperBodyCommandArrayMsg command, bool headOnly)
        {
            if (!CommandsEnabled() || command == null ||
                command.head_pos == null || command.head_pos.Length != 2 ||
                command.arm_pos == null || command.arm_pos.Length != 14)
                return false;
            if (headOnly)
            {
                if (!Finite(command.head_pos[0]) || !Finite(command.head_pos[1])) return false;
                for (int i = 0; i < 2; i++)
                {
                    ArticulationBody joint = bodyJoints[i + 15];
                    if (joint == null || joint.dofCount != 1) return false;
                }
                for (int i = 0; i < 2; i++)
                {
                    ArticulationBody joint = bodyJoints[i + 15];
                    var drive = joint.xDrive;
                    drive.target = Mathf.Clamp((float)command.head_pos[i] * Mathf.Rad2Deg, drive.lowerLimit, drive.upperLimit);
                    joint.xDrive = drive;
                }
                headTimedOut = false;
                return true;
            }
            foreach (double position in command.arm_pos) if (!Finite(position)) return false;
            int handCount = command.hand_sub_mode == 1 ? 2 : command.hand_sub_mode == 2 ? 20 : 0;
            if (handCount == 0 || command.hand_pos == null || command.hand_pos.Length != handCount) return false;
            foreach (double position in command.hand_pos)
                if (!Finite(position) || handCount == 2 && (position < 0 || position > 1)) return false;
            byte expectedHand = handCount == 2 ? HandTypeMsg.CLAW : HandTypeMsg.NIMBLE_HANDS;
            if (HandType(false) != expectedHand || HandType(true) != expectedHand) return false;
            var commands = new JointCommandMsg[14];
            for (int i = 0; i < commands.Length; i++)
                // UpperBody carries positions only; use the configured HAL drive defaults.
                commands[i] = new JointCommandMsg(JointNames[i], command.arm_pos[i], 0, 0, 0, 0);
            ApplyArmCommands(commands);
            for (int side = 0; side < 2; side++)
            {
                var hand = new HandCommandMsg[handCount / 2];
                for (int i = 0; i < hand.Length; i++)
                    hand[i] = new HandCommandMsg("", command.hand_pos[side * hand.Length + i], 1, 1, 1, 1);
                ApplyHandCommands(hand, side == 1, expectedHand);
            }
            lastHandCommandTime = Time.realtimeSinceStartupAsDouble;
            handTimedOut = false;
            return true;
        }

        public void StopIndependentMotion()
        {
            ClearCommands(false);
            rightCaptureRequested = leftCaptureRequested = false;
            rightGripContactLatched = leftGripContactLatched = false;
            if (grippers == null) return;
            GripperContactTelemetry contacts = GetComponent<GripperContactTelemetry>();
            foreach (bool right in new[] { false, true })
            {
                var hand = right ? grippers.rightHand : grippers.leftHand;
                if (hand.HasOmniPicker && hand.pickerNarrowJaw.dofCount > 0 && hand.pickerWideJaw.dofCount > 0)
                {
                    // Retain the existing closing demand within two degrees
                    // of the measured jaw. Replacing a blocked closing target
                    // with only force/stiffness preload loses pressure as a
                    // tapered object settles. This remains a single bounded
                    // setpoint with the same finite motor torque, no following
                    // of object pose and no advancing grasp trajectory.
                    float preload = contacts != null && contacts.HasOpposingPhysicalContact(right)
                        ? Mathf.Clamp(grippers.driveForceLimit / Mathf.Max(1f, grippers.driveStiffness) * Mathf.Rad2Deg, 0f, 2f)
                        : 0f;
                    grippers.SetOmniPickerJawTargets(right,
                        BoundedStoppedJawTarget(hand.pickerNarrowJaw.jointPosition[0] * Mathf.Rad2Deg,
                            hand.pickerNarrowJaw.xDrive.target, preload, true),
                        BoundedStoppedJawTarget(hand.pickerWideJaw.jointPosition[0] * Mathf.Rad2Deg,
                            hand.pickerWideJaw.xDrive.target, preload, false));
                }
            }
        }

        public static float BoundedStoppedJawTarget(float measured, float previousTarget, float preload, bool narrow)
        {
            float sign = narrow ? -1f : 1f;
            float opening = Mathf.Max(0f, sign * measured);
            float closing = preload > 0f
                ? Mathf.Clamp(Mathf.Max(preload, opening - sign * previousTarget), 0f, 2f)
                : 0f;
            return sign * Mathf.Max(0f, opening - closing);
        }

        public void ResetArmPose()
        {
            ClearCommands();
            ClearHandFeedback();
            headTimedOut = true;
            for (int i = 0; i < joints.Length; i++)
            {
                ArticulationBody joint = joints[i];
                if (joint == null || !initialArmPoseCaptured[i] || joint.dofCount != 1)
                    continue;

                // Reset both the physical state and its drive. Clearing commands
                // deliberately holds the measured pose for pauses and timeouts.
                ArticulationDrive drive = initialArmDrives[i];
                drive.targetVelocity = 0f;
                joint.xDrive = drive;
                joint.jointPosition = new ArticulationReducedSpace(drive.target * Mathf.Deg2Rad);
                joint.jointVelocity = new ArticulationReducedSpace(0f);
                joint.jointForce = new ArticulationReducedSpace(0f);
                joint.velocity = Vector3.zero;
                joint.angularVelocity = Vector3.zero;
            }
            for (int index = 15; index < 17; index++)
            {
                ArticulationBody head = bodyJoints[index];
                if (head == null || head.dofCount != 1) continue;
                var drive = head.xDrive;
                drive.target = 0;
                drive.targetVelocity = 0;
                head.xDrive = drive;
                head.jointPosition = new ArticulationReducedSpace(0);
                head.jointVelocity = new ArticulationReducedSpace(0);
            }
        }

        void ReceiveArmCommand(JointCommandArrayMsg message)
        {
            if (!CommandsEnabled() || message == null || message.joints == null)
                return;
            SimulationCommandAuthority authority = GetComponent<SimulationCommandAuthority>();
            if (authority != null && !authority.Accept(message.header, false)) return;
            ApplyArmCommands(message.joints);
        }

        void ApplyArmCommands(JointCommandMsg[] commands)
        {
            bool accepted = false;
            foreach (JointCommandMsg command in commands)
            {
                if (command == null || !jointIndex.TryGetValue(command.name, out int index) ||
                    !Finite(command.position) || !Finite(command.velocity) ||
                    !Finite(command.effort) || !Finite(command.stiffness) ||
                    !Finite(command.damping))
                    continue;
                ArticulationBody joint = joints[index];
                if (joint == null || joint.jointType != ArticulationJointType.RevoluteJoint)
                    continue;
                Vector2 limit = JointLimits[index];
                ArticulationDrive drive = joint.xDrive;
                drive.lowerLimit = limit.x * Mathf.Rad2Deg;
                drive.upperLimit = limit.y * Mathf.Rad2Deg;
                float requested = Mathf.Clamp((float)command.position, limit.x, limit.y);
                if (!armTargetReceived[index] || requestedArmPositions[index] != requested)
                    armTargetChangedAt[index] = Time.realtimeSinceStartupAsDouble;
                requestedArmPositions[index] = requested;
                armTargetReceived[index] = true;
                drive.target = (requestedArmPositions[index] + armTrackingBias[index]) * Mathf.Rad2Deg;
                drive.targetVelocity = Mathf.Clamp((float)command.velocity * Mathf.Rad2Deg, -360f, 360f);
                drive.stiffness = command.stiffness > 0.0
                    ? Mathf.Min((float)command.stiffness, 500f) : defaultStiffness;
                drive.damping = command.damping > 0.0
                    ? Mathf.Min((float)command.damping, 100f) : defaultDamping;
                drive.forceLimit = command.effort > 0.0
                    ? Mathf.Min((float)command.effort, maximumForce) : maximumForce;
                joint.xDrive = drive;
                accepted = true;
            }
            if (accepted)
            {
                practiceScorer?.ObserveActivity();
                lastArmCommandTime = Time.realtimeSinceStartupAsDouble;
                armTimedOut = false;
            }
        }

        void ReceiveHandCommand(HandCommandArrayMsg message)
        {
            if (!CommandsEnabled() || grippers == null || message == null)
                return;
            SimulationCommandAuthority authority = GetComponent<SimulationCommandAuthority>();
            bool privateCommand = message.header?.frame_id != null &&
                message.header.frame_id.StartsWith("x2_sim/", StringComparison.Ordinal);
            if (privateCommand && authority != null && !authority.Accept(message.header, true)) return;
            if (!privateCommand && motion != null && !motion.DirectHandCommandsEnabled) return;
            bool accepted = false;
            if (message.left_hand_type != null)
                accepted |= ApplyHandCommands(message.left_hands, false, message.left_hand_type.value);
            if (message.right_hand_type != null)
                accepted |= ApplyHandCommands(message.right_hands, true, message.right_hand_type.value);
            if (accepted)
            {
                practiceScorer?.ObserveActivity();
                lastHandCommandTime = Time.realtimeSinceStartupAsDouble;
                handTimedOut = false;
            }
        }

        bool ApplyHandCommands(HandCommandMsg[] commands, bool right, byte type)
        {
            if (grippers == null || type != HandType(right) ||
                type != HandTypeMsg.CLAW && type != HandTypeMsg.NIMBLE_HANDS ||
                commands == null || commands.Length != (type == HandTypeMsg.CLAW ? 1 : 10))
                return false;
            foreach (HandCommandMsg command in commands)
                if (command == null || !Finite(command.position) ||
                    type == HandTypeMsg.CLAW && (!Normalized(command.position) ||
                    !Normalized(command.velocity) || !Normalized(command.acceleration) ||
                    !Normalized(command.deceleration) || !Normalized(command.effort)))
                    return false;
            ClawGripObservation grip = handGrips[right ? 1 : 0];
            grip.Command(false);
            if (type == HandTypeMsg.NIMBLE_HANDS)
            {
                var positions = new double[10];
                for (int i = 0; i < positions.Length; i++) positions[i] = commands[i].position;
                grippers.SetFingerTargets(right, positions);
                return true;
            }
            bool accepted = false;
            foreach (HandCommandMsg command in commands)
            {
                // AimDK hand commands and feedback use normalized opening.
                float closure = 1f - Mathf.Clamp01((float)command.position);
                grippers.RequestContactHold(right, (float)command.position);
                float previousTarget = right ? grippers.RightTargetClosure : grippers.LeftTargetClosure;
                if (Mathf.Abs(previousTarget - closure) > .001f)
                    handProgressAt[right ? 1 : 0] = Time.realtimeSinceStartup;
                float previousClosure = right ? grippers.rightClosure : grippers.leftClosure;
                grip.Command(previousClosure - closure >= .01f || previousTarget - closure > .001f);
                if (OpeningReleasesHeldTarget(closure, previousClosure,
                    heldTarget != null && heldByRight == right))
                {
                    competitionRuntime?.NotifyTargetReleaseCommanded(heldTarget);
                    releaseRequested = true;
                }
                grippers.ConfigureClawDrive(right, (float)command.velocity * clawMaximumSpeed,
                    (float)command.acceleration * clawMaximumAcceleration,
                    (float)command.deceleration * clawMaximumAcceleration,
                    (float)command.effort * clawMaximumTorque);
                if (right)
                {
                    if (closure <= 0.1f)
                        rightGripContactLatched = false;
                    if (!rightGripContactLatched)
                    {
                        grippers.ClearOmniPickerJawTargetOverride(true);
                        grippers.SetRightClosure(closure);
                    }
                    rightCaptureRequested = closure >= captureClosureThreshold;
                    if (closure <= 0.1f)
                    {
                        LastNarrowContactDistance = -1f;
                        LastWideContactDistance = -1f;
                        LastNarrowContactOffset = Vector3.zero;
                        LastWideContactOffset = Vector3.zero;
                        if (heldTarget != null && heldByRight)
                        {
                            competitionRuntime?.NotifyTargetReleaseCommanded(heldTarget);
                            releaseRequested = true;
                        }
                    }
                }
                else
                {
                    if (closure <= 0.1f)
                        leftGripContactLatched = false;
                    if (!leftGripContactLatched)
                    {
                        grippers.ClearOmniPickerJawTargetOverride(false);
                        grippers.SetLeftClosure(closure);
                    }
                    leftCaptureRequested = closure >= captureClosureThreshold;
                    if (closure <= 0.1f)
                    {
                        LastNarrowContactDistance = -1f;
                        LastWideContactDistance = -1f;
                        LastNarrowContactOffset = Vector3.zero;
                        LastWideContactOffset = Vector3.zero;
                        if (heldTarget != null && !heldByRight)
                        {
                            competitionRuntime?.NotifyTargetReleaseCommanded(heldTarget);
                            releaseRequested = true;
                        }
                    }
                }
                accepted = true;
            }
            return accepted;
        }

        void TryCaptureTarget(bool right)
        {
            Transform gripperBase = right ? rightGripperBase : leftGripperBase;
            if (heldTarget != null || gripperBase == null)
                return;
            ElderCareTargetItem target = null;
            foreach (ElderCareTargetItem candidate in FindObjectsByType<ElderCareTargetItem>(
                FindObjectsInactive.Exclude, FindObjectsSortMode.None))
            {
                if (!candidate.available)
                    continue;
                if (competitionRuntime != null && competitionRuntime.ActiveTarget != null &&
                    candidate != competitionRuntime.ActiveTarget)
                    continue;
                bool touching = HasBilateralPhysicalContact(
                    gripperBase, candidate.transform, graspContactTolerance,
                    out float narrowDistance, out float wideDistance,
                    out Vector3 narrowOffset, out Vector3 wideOffset);
                // Publish current geometry: historical minima point the servo at
                // a contact that may no longer exist after the wrist moves.
                RecordContactGeometry(narrowDistance, wideDistance, narrowOffset, wideOffset);
                if (touching && HasGripperContact(candidate, gripperBase))
                {
                    target = candidate;
                    break;
                }
            }
            if (target == null)
                return;
            competitionRuntime?.NotifyTargetContact(target);
            heldTarget = target;
            heldByRight = right;
            releaseRequested = false;
            lostContactSince = -1f;
            // Contact starts a finite-force finger servo, never an attachment
            // to the object. It can take up slack as the contact patch moves.
            OmniHandGripperController.HandJoints hand = right ? grippers.rightHand : grippers.leftHand;
            if (GetComponent<SimulationCommandAuthority>() == null && motion == null && hand.HasOmniPicker &&
                !(right ? rightGripContactLatched : leftGripContactLatched))
            {
                if (right) rightGripContactLatched = true;
                else leftGripContactLatched = true;
                ApplyGripForceHold(right);
            }
            competitionRuntime?.NotifyTargetCaptured(target);
            LogGraspGeometry("contact", target, gripperBase, right);
            Debug.Log($"[AimDK] Bilateral friction contact with {target.name}.", this);
        }

        void RecordContactGeometry(float narrowDistance, float wideDistance,
            Vector3 narrowOffset, Vector3 wideOffset)
        {
            float distance = narrowDistance + wideDistance;
            if (distance >= bestContactDistance)
                return;
            bestContactDistance = distance;
            LastNarrowContactDistance = narrowDistance;
            LastWideContactDistance = wideDistance;
            LastNarrowContactOffset = narrowOffset;
            LastWideContactOffset = wideOffset;
        }

        void ApplyGripForceHold(bool right)
        {
            if (grippers == null || !(right ? rightGripContactLatched && rightCaptureRequested
                    : leftGripContactLatched && leftCaptureRequested))
                return;
            var hand = right ? grippers.rightHand : grippers.leftHand;
            if (!hand.HasOmniPicker || hand.pickerNarrowJaw.jointPosition.dofCount == 0 ||
                hand.pickerWideJaw.jointPosition.dofCount == 0)
                return;
            // Small position error requests the configured finite motor torque.
            // Recompute from measured joints so a tapered object does not lose
            // pressure after a millimetre of slip. PhysX still limits motion.
            float preload = Mathf.Clamp(grippers.driveForceLimit /
                Mathf.Max(1f, grippers.driveStiffness) * Mathf.Rad2Deg, 0f, 4f);
            // The paired jaws share an opening command. Independent following
            // targets let the unloaded jaw creep fully shut while the other
            // jaw remains open, pushing the object out of the grasp centre.
            float opening = (Mathf.Abs(hand.pickerNarrowJaw.jointPosition[0]) +
                Mathf.Abs(hand.pickerWideJaw.jointPosition[0])) * Mathf.Rad2Deg * 0.5f;
            float targetOpening = Mathf.Max(0f, opening - preload);
            grippers.SetOmniPickerJawTargets(right, -targetOpening, targetOpening);
        }

        void LogGraspGeometry(string phase, ElderCareTargetItem target, Transform gripperBase, bool right)
        {
            if (grippers == null || gripperBase == null || target == null)
                return;
            OmniHandGripperController.HandJoints hand = right ? grippers.rightHand : grippers.leftHand;
            if (!hand.HasOmniPicker)
                return;
            ArticulationBody narrow = hand.pickerNarrowJaw;
            ArticulationBody wide = hand.pickerWideJaw;
            string pads = "";
            foreach (Collider collider in gripperBase.GetComponentsInChildren<Collider>())
                if (collider.name.Contains("narrow3") || collider.name.Contains("wide3"))
                {
                    float penetration = 0f;
                    float gap4 = float.PositiveInfinity, gap128 = float.PositiveInfinity;
                    string penetratingShape = "none";
                    foreach (Collider other in target.GetComponentsInChildren<Collider>())
                    {
                        Vector3 point = other.bounds.center;
                        for (int iteration = 0; iteration < 128; iteration++)
                        {
                            Vector3 first = collider.ClosestPoint(point);
                            point = other.ClosestPoint(first);
                            float gap = Vector3.Distance(first, point);
                            if (iteration == 3) gap4 = Mathf.Min(gap4, gap);
                            if (iteration == 127) gap128 = Mathf.Min(gap128, gap);
                        }
                        if (Physics.ComputePenetration(collider, collider.transform.position,
                            collider.transform.rotation, other, other.transform.position,
                            other.transform.rotation, out _, out float depth))
                            if (depth > penetration)
                            {
                                penetration = depth;
                                penetratingShape = other.name;
                            }
                    }
                    pads += $"{collider.name}:{gripperBase.InverseTransformPoint(collider.bounds.center).ToString("F4")}, depth={penetration:F4}m({penetratingShape}), gap4={gap4:F6}, gap128={gap128:F6}; ";
                }
            Vector3 center = target.GetComponentInChildren<Collider>().bounds.center;
            Debug.Log($"[GraspGeometry] {phase} {target.name}: " +
                $"targetInBase={gripperBase.InverseTransformPoint(center).ToString("F4")}; " +
                $"baseWorld={gripperBase.position.ToString("F4")}; baseRotation={gripperBase.rotation.ToString("F4")}; pads={pads}; " +
                $"narrowAngle={narrow.jointPosition[0] * Mathf.Rad2Deg:F2}, " +
                $"wideAngle={wide.jointPosition[0] * Mathf.Rad2Deg:F2}; " +
                $"driveTargets={narrow.xDrive.target:F2}/{wide.xDrive.target:F2}; " +
                $"forceLimits={narrow.xDrive.forceLimit:F2}/{wide.xDrive.forceLimit:F2}", this);
        }

        static bool HasGripperContact(ElderCareTargetItem target, Transform gripperBase)
        {
            if (target == null || gripperBase == null)
                return false;
            bool narrow = false;
            bool wide = false;
            foreach (Collider collider in gripperBase.GetComponentsInChildren<Collider>())
            {
                if (!collider.enabled || collider.isTrigger || !target.HasPhysicalContact(collider))
                    continue;
                narrow |= HasNamedAncestor(collider.transform, gripperBase, "narrow3");
                wide |= HasNamedAncestor(collider.transform, gripperBase, "wide3");
            }
            return narrow && wide && HasBilateralPhysicalContact(gripperBase,
                target.transform, 0.003f, out _, out _, out _, out _);
        }

        static bool HasBilateralPhysicalContact(
            Transform gripperBase, Transform targetRoot, float tolerance,
            out float narrowDistance, out float wideDistance,
            out Vector3 narrowOffset, out Vector3 wideOffset)
        {
            Collider[] gripperColliders = gripperBase.GetComponentsInChildren<Collider>(true);
            Collider[] targetColliders = targetRoot.GetComponentsInChildren<Collider>(true);
            bool narrowContact = false;
            bool wideContact = false;
            narrowDistance = float.PositiveInfinity;
            wideDistance = float.PositiveInfinity;
            narrowOffset = Vector3.zero;
            wideOffset = Vector3.zero;
            foreach (Collider gripperCollider in gripperColliders)
            foreach (Collider targetCollider in targetColliders)
            {
                if (gripperCollider == null || targetCollider == null ||
                    !gripperCollider.enabled || !targetCollider.enabled)
                    continue;
                bool isNarrow = HasNamedAncestor(gripperCollider.transform, gripperBase, "narrow3");
                bool isWide = HasNamedAncestor(gripperCollider.transform, gripperBase, "wide3");
                if (!isNarrow && !isWide)
                    continue;
                bool touching = Physics.ComputePenetration(
                    gripperCollider, gripperCollider.transform.position,
                    gripperCollider.transform.rotation, targetCollider,
                    targetCollider.transform.position, targetCollider.transform.rotation,
                    out _, out float penetrationDepth);
                // Deeply intersecting shapes can generate contact/friction
                // events, but an object jammed inside a finger is not a grasp.
                if (touching && penetrationDepth > 0.005f)
                    return false;
                if (!touching)
                {
                    Vector3 seed = targetCollider.bounds.center;
                    var sensor = gripperCollider.GetComponentInParent<GripperJawContactSensor>();
                    if (sensor != null &&
                        sensor.TryGetContactSeed(gripperCollider, targetCollider, out Vector3 contactSeed))
                        seed = contactSeed;
                    Vector3 gripperPoint = gripperCollider.ClosestPoint(seed);
                    Vector3 targetPoint = targetCollider.ClosestPoint(gripperPoint);
                    // Alternate projections so a tall target's bounds centre
                    // does not bias the measured gap toward a fingertip corner.
                    float previousGap = float.PositiveInfinity;
                    for (int iteration = 0; iteration < 128; iteration++)
                    {
                        gripperPoint = gripperCollider.ClosestPoint(targetPoint);
                        targetPoint = targetCollider.ClosestPoint(gripperPoint);
                        float gap = Vector3.Distance(gripperPoint, targetPoint);
                        if (gap <= tolerance || Mathf.Abs(previousGap - gap) < 0.0000001f)
                            break;
                        previousGap = gap;
                    }
                    float distance = Vector3.Distance(gripperPoint, targetPoint);
                    if (isNarrow)
                    {
                        narrowDistance = Mathf.Min(narrowDistance, distance);
                        if (distance <= narrowDistance)
                            narrowOffset = targetPoint - gripperPoint;
                    }
                    if (isWide)
                    {
                        wideDistance = Mathf.Min(wideDistance, distance);
                        if (distance <= wideDistance)
                            wideOffset = targetPoint - gripperPoint;
                    }
                    touching = distance <= tolerance;
                }
                else
                {
                    if (isNarrow) narrowDistance = 0f;
                    if (isWide) wideDistance = 0f;
                }
                if (!touching)
                    continue;
                narrowContact |= isNarrow;
                wideContact |= isWide;
            }
            return narrowContact && wideContact;
        }

        static bool HasNamedAncestor(Transform candidate, Transform root, string fragment)
        {
            for (Transform current = candidate; current != null; current = current.parent)
            {
                if (current.name.IndexOf(fragment, StringComparison.OrdinalIgnoreCase) >= 0)
                    return true;
                if (current == root)
                    break;
            }
            return false;
        }

        public bool IsHoldingTarget(ElderCareTargetItem target) =>
            heldTarget != null && heldTarget == target;

        public bool HasTargetJawContact(ElderCareTargetItem target)
        {
            if (target == null)
                return false;
            foreach (Transform gripperBase in new[] { leftGripperBase, rightGripperBase })
            {
                if (gripperBase == null)
                    continue;
                foreach (Collider collider in gripperBase.GetComponentsInChildren<Collider>())
                {
                    if (collider.enabled && !collider.isTrigger && target.HasPhysicalContact(collider))
                        return true;
                }
            }
            return false;
        }

        public bool GripperEnvironmentMonitorReady()
        {
            foreach (Transform gripper in new[] { leftGripperBase, rightGripperBase })
            {
                if (gripper == null || !gripper.gameObject.activeInHierarchy)
                    return false;
                Collider[] colliders = gripper.GetComponentsInChildren<Collider>();
                if (colliders.Length == 0)
                    return false;
                foreach (Collider collider in colliders)
                {
                    ArticulationBody body = collider.GetComponentInParent<ArticulationBody>();
                    GameObject receiver = body != null ? body.gameObject : collider.gameObject;
                    CompetitionGripperContactMonitor monitor = receiver.GetComponent<CompetitionGripperContactMonitor>();
                    if (!collider.enabled || collider.isTrigger || monitor == null ||
                        !monitor.isActiveAndEnabled || monitor.runtime != competitionRuntime ||
                        monitor.robotRoot != transform)
                        return false;
                }
            }
            return true;
        }

        public bool DeliveryActuationSettled(ElderCareTargetItem target)
        {
            double quietSeconds = Time.realtimeSinceStartupAsDouble -
                Math.Max(lastArmCommandTime, lastHandCommandTime);
            SimulationCommandAuthority authority = GetComponent<SimulationCommandAuthority>();
            if (authority == null && motion == null)
                return true;
            return CanCompleteDelivery(quietSeconds, commandTimeoutSeconds,
                HasTargetJawContact(target), HardwareReady,
                authority != null && authority.OwnsRunningControl || motion != null && motion.UpperBodyMode);
        }

        static bool CanCompleteDelivery(double quietSeconds, double timeoutSeconds,
            bool jawContact, bool hardwareReady, bool controlActive) =>
            hardwareReady && !controlActive && !jawContact && quietSeconds >= timeoutSeconds;

        static bool OpeningReleasesHeldTarget(float closure, float previousClosure, bool holding) =>
            holding && previousClosure - closure >= 0.01f;

        static bool ShouldHoldMeasuredArmPose(bool walkingActive, bool armAlreadyStopped) =>
            walkingActive || !armAlreadyStopped;

        void ReleaseAfterContactLoss()
        {
            ReleaseHeldTarget();
        }

        void ReleaseHeldTarget()
        {
            if (heldTarget == null)
                return;
            LogGraspGeometry("lost", heldTarget, heldByRight ? rightGripperBase : leftGripperBase, heldByRight);
            Debug.Log($"[AimDK] Physical contact released: {heldTarget.name}.", this);
            heldTarget = null;
            releaseRequested = false;
            lostContactSince = -1f;
        }

        static Transform FindChild(Transform root, string childName)
        {
            foreach (Transform candidate in root.GetComponentsInChildren<Transform>(true))
                if (candidate.name == childName)
                    return candidate;
            return null;
        }

        bool CommandsEnabled()
        {
            if (!isActiveAndEnabled)
                return false;
            if (competitionRuntime == null)
                competitionRuntime = GetComponent<CompetitionRuntimeController>();
            return competitionRuntime == null ||
                competitionRuntime.State == CompetitionRuntimeController.RuntimeState.Running ||
                motion != null && motion.AllowsActuation;
        }

        float MeasuredHandOpening(bool right)
        {
            if (grippers == null)
                return 0f;
            OmniHandGripperController.HandJoints hand = right ? grippers.rightHand : grippers.leftHand;
            if (!hand.HasOmniPicker)
                return 1f - (right ? grippers.rightClosure : grippers.leftClosure);
            return Mathf.Clamp01((Mathf.Abs(hand.pickerNarrowJaw.jointPosition[0]) +
                Mathf.Abs(hand.pickerWideJaw.jointPosition[0])) * Mathf.Rad2Deg /
                (2f * grippers.OmniPickerOpenDegrees));
        }

        void CaptureJointStates()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (now < nextJointCapture) return;
            nextJointCapture = now + 1d / Mathf.Max(1f, publishFrequency, headPublishFrequency);
            GetAllJointStateResponse states = ReadAllJointStates();
            var stamp = RosTime.FixedNow();
            armSample = JointSample("arm_state", states.arm_joints, stamp);
            headSample = JointSample("head_state", states.head_joints, stamp);
            waistSample = JointSample("waist_state", states.waist_joints, stamp);
            legSample = JointSample("leg_state", states.leg_joints, stamp);
        }

        static JointStateArrayMsg JointSample(string frame, RosMessageTypes.Aimdk.JointStateMsg[] states,
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            return new JointStateArrayMsg(new MessageHeaderMsg(stamp, frame, 0, stamp),
                new DomainErrorStateMsg(ValidJointStates(states)
                    ? DomainErrorStateMsg.NONE : DomainErrorStateMsg.DISCONNECT), states);
        }

        JointStateArrayMsg JointPacket(JointStateArrayMsg sample)
        {
            return new JointStateArrayMsg(
                new MessageHeaderMsg(RosTime.Now(), sample.header.frame_id, sequence++, sample.header.meas_stamp),
                sample.state, sample.joints);
        }

        void PublishJointStates()
        {
            if (ros == null) return;
            double now = Time.realtimeSinceStartupAsDouble;
            PublishJointGroup(armStateTopic, armSample, publishFrequency, now, ref nextArmPublish, ref publishedArmSample);
            PublishJointGroup(headStateTopic, headSample, headPublishFrequency, now, ref nextHeadPublish, ref publishedHeadSample);
            PublishJointGroup(waistStateTopic, waistSample, publishFrequency, now, ref nextWaistPublish, ref publishedWaistSample);
            PublishJointGroup(legStateTopic, legSample, publishFrequency, now, ref nextLegPublish, ref publishedLegSample);
        }

        static bool JointSampleDue(JointStateArrayMsg sample, JointStateArrayMsg published, double now, double next)
        {
            if (sample == null || now < next) return false;
            return published == null || sample.header.meas_stamp.sec != published.header.meas_stamp.sec ||
                sample.header.meas_stamp.nanosec != published.header.meas_stamp.nanosec;
        }

        void PublishJointGroup(string topic, JointStateArrayMsg sample, float frequency,
            double now, ref double next, ref JointStateArrayMsg published)
        {
            if (!JointSampleDue(sample, published, now, next)) return;
            double period = 1d / Mathf.Max(1f, frequency);
            ros.Publish(topic, JointPacket(sample));
            published = sample;
            next = now + period;
        }

        MessageHeaderMsg AimdkHeader(string frame)
        {
            return new MessageHeaderMsg(RosTime.Now(), frame, sequence++, RosTime.Now());
        }

        void ReadDriveForces()
        {
            if (articulationRoot == null || !articulationRoot.gameObject.activeInHierarchy) return;
            articulationRoot.GetDofStartIndices(dofStarts);
            articulationRoot.GetDriveForces(driveForces);
        }

        double MeasuredEffort(ArticulationBody joint)
        {
            if (joint == null || joint.dofCount == 0 || joint.index < 0 || joint.index >= dofStarts.Count) return 0;
            int index = dofStarts[joint.index];
            return index >= 0 && index < driveForces.Count ? driveForces[index] : 0;
        }

        void CaptureHandState()
        {
            ReadDriveForces();
            byte leftType = FeedbackHandType(false), rightType = FeedbackHandType(true);
            if (ValidHandType(leftType)) lastLeftHandState = HandStates(false, leftType);
            if (ValidHandType(rightType)) lastRightHandState = HandStates(true, rightType);
            handSample = new HandStateArrayMsg(
                AimdkHeader("hand_state"), new HandTypeMsg(leftType),
                lastLeftHandState, new HandTouchSensorDataMsg(),
                new HandTypeMsg(rightType), lastRightHandState, new HandTouchSensorDataMsg());
            handSample.header.meas_stamp = RosTime.FixedNow();
        }

        byte FeedbackHandType(bool right)
        {
            byte type = HandType(right);
            if (type == HandTypeMsg.CLAW && !HandContactAvailable(right)) type = HandTypeMsg.ERROR;
            if (!ValidHandType(type))
            {
                int side = right ? 1 : 0;
                handGrips[side].Reset();
                handTravel[side].Reset();
                handProgressAt[side] = -1f;
                for (int index = side * 2; index < side * 2 + 2; index++)
                    if (handContactSensors[index] != null) handContactSensors[index].Clear();
            }
            return type;
        }

        void PublishHandState()
        {
            if (handSample == null) return;
            double now = Time.realtimeSinceStartupAsDouble;
            double period = 1.0 / Math.Max(1, handPublishFrequency);
            if (nextHandPublish == 0) nextHandPublish = now;
            // Transport cadence is independent of the physics step. Repeated
            // snapshots retain meas_stamp; they are never new physical samples.
            // Bound catch-up after a stalled frame to 100ms of packets. The
            // latest physical observation is repeated, never resampled here.
            if (nextHandPublish < now - .1) nextHandPublish = now;
            for (int sent = 0; sent < 20 && nextHandPublish <= now; sent++, nextHandPublish += period)
                ros.Publish(handStateTopic, new HandStateArrayMsg(
                    new MessageHeaderMsg(RosTime.Now(), "hand_state", sequence++, handSample.header.meas_stamp),
                    handSample.left_hand_type, handSample.left_hands, handSample.left_touch_sensors,
                    handSample.right_hand_type, handSample.right_hands, handSample.right_touch_sensors));
            if (nextHandPublish < now - .1) nextHandPublish = now + period;
        }

        HandStateMsg[] HandStates(bool right, byte type)
        {
            var hand = right ? grippers.rightHand : grippers.leftHand;
            if (type == HandTypeMsg.NIMBLE_HANDS)
            {
                var active = OmniHandGripperController.ActiveFingerJoints(hand);
                var values = new HandStateMsg[active.Length];
                for (int i = 0; i < values.Length; i++)
                    values[i] = new HandStateMsg(active[i].name, JointValue(active[i], true),
                        JointValue(active[i], false), MeasuredEffort(active[i]), 0, 0);
                return values;
            }
            float opening = MeasuredHandOpening(right);
            float requested = 1f - (right ? grippers.RightTargetClosure : grippers.LeftTargetClosure);
            // Solver joint velocities can remain nonzero against a rigid
            // contact while the measured aperture is stationary. The logical
            // OmniPicker speed must describe the same travel as its position.
            int side = right ? 1 : 0;
            double physicalSpeed = handTravel[side].Sample(opening, Time.fixedTimeAsDouble);
            double effort = (Math.Abs(MeasuredEffort(hand.pickerNarrowJaw)) +
                Math.Abs(MeasuredEffort(hand.pickerWideJaw))) * .5;
            bool reached = Math.Abs(opening - requested) <= .02;
            if (handProgressAt[side] < 0 || reached ||
                Mathf.Abs(opening - previousMeasuredOpening[side]) > .001f)
            {
                handProgressAt[side] = Time.realtimeSinceStartup;
                previousMeasuredOpening[side] = opening;
            }
            float normalizedEffort = Mathf.Clamp01((float)(effort / Mathf.Max(.001f, clawMaximumTorque)));
            ObserveHandGrip(right, normalizedEffort, requested > opening + .02f);
            int status = ClawState(reached, physicalSpeed, normalizedEffort,
                Time.realtimeSinceStartup - handProgressAt[side],
                handGrips[side].Dropped);
            return new[] { new HandStateMsg("claw", opening,
                Mathf.Clamp01((float)(physicalSpeed / Mathf.Max(.001f, clawMaximumSpeed))),
                normalizedEffort, status, 0) };
        }

        void ObserveHandGrip(bool right, float effort, bool opening)
        {
            if (!HandContactAvailable(right)) return;
            int side = right ? 1 : 0, offset = side * 2;
            ClawGripObservation grip = handGrips[side];
            GripperJawContactSensor narrow = handContactSensors[offset];
            Rigidbody body = narrow != null && (grip.HasGrip || effort >= .05f)
                ? narrow.OpposingBody(handContactSensors[offset + 1], grip.Body) : null;
            grip.Observe(body, Time.fixedTimeAsDouble, contactLossGraceSeconds, opening);
        }

        static int ClawState(bool reached, double speed, double effort, double stagnantSeconds, bool dropped)
        {
            if (dropped) return 3;
            if (reached && speed < .01) return 0;
            // These are simulation thresholds, not firmware constants. Lack
            // of motion alone does not prove that a powered claw is blocked.
            return !reached && speed < .01 && effort >= .05 && stagnantSeconds > .25 ? 2 : 1;
        }

        void BindAndPrepareArms()
        {
            ArticulationBody[] bodies = GetComponentsInChildren<ArticulationBody>(true);
            ArticulationBody root = null;
            foreach (ArticulationBody body in bodies)
            {
                if (body.isRoot)
                    articulationRoot = root = body;
                UrdfJointRevolute metadata = body.GetComponent<UrdfJointRevolute>();
                string candidateName = metadata != null ? metadata.jointName : LinkToJoint(body.name);
                if (jointIndex.TryGetValue(candidateName, out int index))
                    joints[index] = body;
                int bodyIndex = Array.IndexOf(BodyJointNames,
                    body.name == "torso_link" ? "waist_roll_joint" : candidateName);
                if (bodyIndex >= 0)
                    bodyJoints[bodyIndex] = body;
            }
            for (int index = 15; index < 17; index++)
            {
                ArticulationBody head = bodyJoints[index];
                if (head == null) continue;
                head.jointType = ArticulationJointType.RevoluteJoint;
                head.twistLock = ArticulationDofLock.LimitedMotion;
                head.swingYLock = head.swingZLock = ArticulationDofLock.LockedMotion;
                var drive = head.xDrive;
                float limit = (index == 15 ? .366f : .3838f) * Mathf.Rad2Deg;
                drive.lowerLimit = -limit;
                drive.upperLimit = limit;
                drive.target = Mathf.Clamp((float)JointValue(head, true) * Mathf.Rad2Deg, -limit, limit);
                drive.stiffness = 40f;
                drive.damping = 4f;
                drive.forceLimit = index == 15 ? 2.6f : .6f;
                head.xDrive = drive;
            }
            Vector3 rootPosition = root != null ? root.transform.position : transform.position;
            Quaternion rootRotation = root != null ? root.transform.rotation : transform.rotation;
            for (int i = 0; i < joints.Length; i++)
            {
                ArticulationBody joint = joints[i];
                if (joint == null)
                    continue;
                if (joint.jointType == ArticulationJointType.FixedJoint)
                {
                    joint.jointType = ArticulationJointType.RevoluteJoint;
                    joint.linearLockX = ArticulationDofLock.LimitedMotion;
                    joint.linearLockY = ArticulationDofLock.LockedMotion;
                    joint.linearLockZ = ArticulationDofLock.LockedMotion;
                    joint.twistLock = ArticulationDofLock.LimitedMotion;
                    joint.swingYLock = ArticulationDofLock.LockedMotion;
                    joint.swingZLock = ArticulationDofLock.LockedMotion;
                }
                ArticulationDrive drive = joint.xDrive;
                drive.lowerLimit = JointLimits[i].x * Mathf.Rad2Deg;
                drive.upperLimit = JointLimits[i].y * Mathf.Rad2Deg;
                drive.target = Mathf.Clamp((float)JointValue(joint, true) * Mathf.Rad2Deg,
                    drive.lowerLimit, drive.upperLimit);
                drive.stiffness = defaultStiffness;
                drive.damping = defaultDamping;
                drive.forceLimit = maximumForce;
                joint.xDrive = drive;
                if (!initialArmPoseCaptured[i])
                {
                    if (UpstreamTestScene.Requested)
                    {
                        drive.target = Mathf.Clamp(UpstreamTestScene.Settings.initial_arm_positions[i] * Mathf.Rad2Deg,
                            drive.lowerLimit, drive.upperLimit);
                        joint.xDrive = drive;
                        joint.jointPosition = new ArticulationReducedSpace(drive.target * Mathf.Deg2Rad);
                        joint.jointVelocity = new ArticulationReducedSpace(0f);
                    }
                    initialArmDrives[i] = drive;
                    initialArmPoseCaptured[i] = true;
                }
            }
            if (root != null)
            {
                root.TeleportRoot(rootPosition, rootRotation);
                root.velocity = Vector3.zero;
                root.angularVelocity = Vector3.zero;
            }
        }

        void HoldMeasuredArmPose()
        {
            Array.Clear(armTrackingBias, 0, armTrackingBias.Length);
            Array.Clear(armTargetReceived, 0, armTargetReceived.Length);
            foreach (ArticulationBody joint in joints)
            {
                if (joint == null || joint.jointPosition.dofCount == 0)
                    continue;
                ArticulationDrive drive = joint.xDrive;
                drive.target = Mathf.Clamp(joint.jointPosition[0] * Mathf.Rad2Deg,
                    drive.lowerLimit, drive.upperLimit);
                drive.targetVelocity = 0f;
                joint.xDrive = drive;
            }
        }

        bool AllArmsBound()
        {
            foreach (ArticulationBody joint in joints)
                if (joint == null) return false;
            return true;
        }

        static double JointValue(ArticulationBody joint, bool position)
        {
            if (joint == null) return 0.0;
            ArticulationReducedSpace value = position ? joint.jointPosition : joint.jointVelocity;
            return value.dofCount > 0 ? value[0] : 0.0;
        }

        static string LinkToJoint(string name)
        {
            return name.EndsWith("_link", StringComparison.OrdinalIgnoreCase)
                ? name.Substring(0, name.Length - 5) + "_joint" : name;
        }

        static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        static bool Normalized(double value) => Finite(value) && value >= 0 && value <= 1;
    }
}
