using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>
    /// Owns the simulator lifecycle and publishes competition facts. Planning
    /// and task sequencing deliberately live in external ROS nodes.
    /// </summary>
    public sealed class CompetitionRuntimeController : MonoBehaviour
    {
        public enum RuntimeState
        {
            Ready,
            Running,
            Paused,
            Stopped,
            Failed,
            Resetting
        }

        [Header("ROS interfaces")]
        public string statusTopic = "/eldercare/competition/status";
        public string targetPosesTopic = "/eldercare/competition/target_poses";
        public string targetMetadataTopic = "/eldercare/competition/target_metadata";
        public string mapFrame = "map";
        [Min(1f)] public float publishFrequency = 10f;
        [Min(1f)] public float episodeTimeoutSeconds = 300f;
        [Min(1f)] public float practiceTimeoutSeconds = 180f;

        [Header("Judge configuration")]
        [Min(0.01f)] public float liftedHeightThreshold = 0.05f;
        [Min(0.05f)] public float deliveryRadius = 0.50f;
        [Min(0f)] public float stableDeliverySeconds = 1.0f;
        [Min(0.01f)] public float minimumDeliverySupportThickness = 0.08f;
        [Min(0f)] public float releaseSurfaceClearance = 0.003f;
        [Min(0f)] public float maximumReleasePenetrationCorrection = 0.10f;
        [Min(0.01f)] public float objectDisplacementThreshold = 0.05f;
        [Range(1f, 90f)] public float objectTiltThresholdDegrees = 20f;
        [Range(20f, 90f)] public float preGraspTipFailureDegrees = 45f;
        [Min(0f)] public float objectDisturbanceStableSeconds = 0.25f;
        [Min(0.05f)] public float robotFallHeightDrop = 0.30f;
        [Min(0.01f)] public float robotFallStableSeconds = 0.25f;
        float robotFallStartedAt = -1f;
        [Min(1f)] public float robotStuckSeconds = 8f;
        float motionProgressStartedAt = -1f;
        Vector3 motionProgressPosition;
        Quaternion motionProgressRotation;
        bool checkingTranslation;
        public Transform deliveryCenter;

        public uint EpisodeId { get; private set; } = 1;
        public RuntimeState State { get; private set; } = RuntimeState.Resetting;
        public string Detail { get; private set; } = "preparing stable stance";
        public int ActiveTargetIndex { get; private set; } = -1;
        public uint Seed { get; private set; } = 42;
        public bool PauseRequested { get; private set; }
        public bool DeliveryCompleted { get; private set; }
        public bool RequiresPassiveStop { get; private set; }
        public bool ObstacleLayoutValid { get; private set; } = true;
        public int ObstacleLayoutAttempts { get; private set; }
        public IReadOnlyDictionary<string, float[]> ObstaclePositionsUnity =>
            CopyObstaclePositionsUnity();
        public bool TabletopDistractorsEnabled { get; private set; }
        public IReadOnlyDictionary<string, float[]> DistractorPositionsUnity =>
            CopyDistractorPositionsUnity();
        public ElderCareTargetItem ActiveTarget =>
            ActiveTargetIndex >= 0 && ActiveTargetIndex < targets.Count
                ? targets[ActiveTargetIndex].Target
                : null;
        public float ElapsedTimeSeconds => ElapsedSeconds();
        public float AdjustedTimeSeconds => ElapsedSeconds() +
            (velocityController != null ? velocityController.SafetyPenaltySeconds : 0f);

        sealed class TargetSnapshot
        {
            public ElderCareTargetItem Target;
            public Rigidbody Body;
            public Vector3 BasePosition;
            public Quaternion BaseRotation;
            public Bounds BaseBounds;
            public Vector3 Position;
            public Quaternion Rotation;
            public Vector3 LocalUprightAxis;
            public float InitialBottom;
            public bool Lifted;
            public bool Captured;
            public bool ReleaseCommanded;
            public float LostGripSince = -1f;
            public bool GripLossRecorded;
            public bool WrongTargetRecorded;
            public bool TippedRecorded;
            public bool PickedAwarded;
            public bool PlacementAwarded;
            public float DeliveryStableSince = -1f;
            public float DisturbanceStartedAt = -1f;
            public float HorizontalDisplacement;
            public float VerticalDisplacement;
            public float TiltDegrees;
            public float MaximumHorizontalDisplacement;
            public float MaximumVerticalDisplacement;
            public float MaximumTiltDegrees;
        }

        sealed class LinkedPartSnapshot
        {
            public Transform Transform;
            public Vector3 BaseWorldOffset;
            public Quaternion BaseRotation;
        }

        sealed class MovableObstacleSnapshot
        {
            public MovableObstacleItem Item;
            public string Id;
            public Vector3 BasePosition;
            public Quaternion BaseRotation;
            public float BaseYawDegrees;
            public ObstacleLayoutPlanner.ObstacleSpec Spec;
            public LinkedPartSnapshot[] LinkedParts;
            public Vector3 Position;
            public float YawDegrees;
        }

        readonly List<TargetSnapshot> targets = new List<TargetSnapshot>();
        readonly List<MovableObstacleSnapshot> movableObstacles = new List<MovableObstacleSnapshot>();
        readonly Dictionary<string, GameObject> tabletopDistractors =
            new Dictionary<string, GameObject>(StringComparer.Ordinal);
        readonly Dictionary<string, float[]> activeDistractorPoses =
            new Dictionary<string, float[]>(StringComparer.Ordinal);
        GameObject tabletopDistractorRoot;
        float targetOffsetRangeMeters = 0.04f;
        ObstacleLayoutPlanner.GridMap? cachedSkeletonGrid;
        bool skeletonGridLoadAttempted;
        ROSConnection ros;
        AimdkLocalizationPublisher localization;
        AimdkMapServer mapServer;
        X02LocomotionAgent agent;
        OmniHandGripperController grippers;
        Ros2VelocityCommandSubscriber velocityController;
        AimdkArmHandController armHandController;
        AimdkMotionController motionController;
        CompetitionPracticeScorer scorer;
        int observedCollisionCount;
        int gripperEnvironmentContactCount;
        ElderCareZoneMarker departureZone;
        ElderCareZoneMarker forbiddenZone;
        Vector3 initialAgentPosition;
        float readyStanceHeight;
        ArticulationBody robotBody;
        ArticulationBody[] robotJoints;
        bool returnedHomeAwarded;
        float nextPublishTime;
        float episodeStartedAt;
        float pausedAt;
        float previousTimeScale = 1f;
        bool resetPosePending = true;
        float stanceStableSince = -1f;
        float stancePreparationStartedAt;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        internal static void EnsureCompetitionRuntime()
        {
            X02LocomotionAgent liveAgent = FindFirstObjectByType<X02LocomotionAgent>();
            if (liveAgent == null)
                return;
            ConfigureRosConnectionFromCommandLine();

            GameObject host = liveAgent.transform.root.gameObject;
            CompetitionRuntimeController runtime =
                host.GetComponent<CompetitionRuntimeController>();
            if (runtime == null)
                runtime = host.AddComponent<CompetitionRuntimeController>();
            runtime.DisableManualGripperInput();
            if (host.GetComponent<GripperContactTelemetry>() == null)
                host.AddComponent<GripperContactTelemetry>();
            if (GraspBenchController.EnabledByCommandLine && host.GetComponent<GraspBenchController>() == null)
                host.AddComponent<GraspBenchController>();
            if (SimulationCommandAuthority.Requested && host.GetComponent<SimulationCommandAuthority>() == null)
                host.AddComponent<SimulationCommandAuthority>();
        }

        static void ConfigureRosConnectionFromCommandLine()
        {
            string[] arguments = Environment.GetCommandLineArgs();
            string rosIp = ReadArgument(arguments, "--ros-ip");
            string rosPort = ReadArgument(arguments, "--ros-port");
            ROSConnection connection = ROSConnection.GetOrCreateInstance();
            if (!string.IsNullOrWhiteSpace(rosIp))
                connection.RosIPAddress = rosIp;
            if (int.TryParse(rosPort, out int port) && port > 0 && port <= 65535)
                connection.RosPort = port;
            connection.ConnectOnStart = true;
        }

        static string ReadArgument(string[] arguments, string name)
        {
            for (int i = 0; i + 1 < arguments.Length; i++)
            {
                if (string.Equals(arguments[i], name, StringComparison.Ordinal))
                    return arguments[i + 1];
            }
            return string.Empty;
        }

        void Awake()
        {
            ConfigureSceneOptionsFromCommandLine();
            localization = GetComponent<AimdkLocalizationPublisher>();
            mapServer = GetComponent<AimdkMapServer>();
            DisableManualGripperInput();
            agent = GetComponentInChildren<X02LocomotionAgent>(true);
            grippers = FindFirstObjectByType<OmniHandGripperController>();
            velocityController = GetComponent<Ros2VelocityCommandSubscriber>();
            armHandController = GetComponent<AimdkArmHandController>();
            motionController = GetComponent<AimdkMotionController>();
            scorer = GetComponent<CompetitionPracticeScorer>();
            if (scorer == null)
                scorer = gameObject.AddComponent<CompetitionPracticeScorer>();
            if (GetComponent<CompetitionVisualizationController>() == null)
                gameObject.AddComponent<CompetitionVisualizationController>();
            if (GetComponent<CompetitionLightingController>() == null)
                gameObject.AddComponent<CompetitionLightingController>();
            if (velocityController != null)
                velocityController.enabled = false;
            if (agent != null)
            {
                robotBody = agent.GetComponentInChildren<ArticulationBody>();
                robotJoints = agent.GetComponentsInChildren<ArticulationBody>(true);
                initialAgentPosition = RobotPosition();
                agent.competitionMode = true;
                agent.fixbody = false;
                agent.stableVisualGait = false;
                agent.keyboard = false;
                agent.train = false;
                agent.randomizeFriction = false;
                agent.randomizeBaseMass = false;
                agent.pushRobots = false;
                agent.addNoise = false;
                if (Array.IndexOf(Environment.GetCommandLineArgs(), "--free-base") >= 0)
                {
                    agent.freezeStationaryRoot = false;
                    agent.enableNavigationUprightAssist = false;
                    if (velocityController != null)
                        velocityController.kinematicBaseExecution = false;
                }
                if (robotBody != null)
                    robotBody.immovable = false;
                agent.CompetitionFaulted += HandleAgentFault;
            }
        }

        void Start()
        {
            if (velocityController != null)
                velocityController.EnsureTransportRegistered();
            UpstreamTestScene.InstallSupports();
            EnsureDeliverySupportThickness();
            CaptureTargets();
            CaptureMovableObstacles();
            if (TabletopDistractorsEnabled)
            {
                ApplyTabletopDistractors();
                Physics.SyncTransforms();
            }
            if (armHandController == null)
                armHandController = GetComponent<AimdkArmHandController>();
            foreach (ElderCareZoneMarker marker in FindObjectsByType<ElderCareZoneMarker>(
                FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                if (!string.IsNullOrEmpty(marker.zoneLabel) && marker.zoneLabel.Contains("出发"))
                    departureZone = marker;
                if (!string.IsNullOrEmpty(marker.zoneLabel) && marker.zoneLabel.Contains("禁行"))
                    forbiddenZone = marker;
            }
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>(statusTopic, 1);
            ros.RegisterPublisher<PoseArrayMsg>(targetPosesTopic, 1);
            ros.RegisterPublisher<StringMsg>(targetMetadataTopic, 1);
            if (GetComponent<CompetitionWebSocketServer>() == null)
                gameObject.AddComponent<CompetitionWebSocketServer>();
            stancePreparationStartedAt = Time.realtimeSinceStartup;
            PublishState();
        }

        void FixedUpdate()
        {
            if (State != RuntimeState.Resetting)
                return;
            if (resetPosePending)
            {
                RestoreRobotStance();
                return;
            }
            if (!RobotHasStableStance())
                stanceStableSince = -1f;
            else if (stanceStableSince < 0f)
                stanceStableSince = Time.fixedTime;
            else if (Time.fixedTime - stanceStableSince >= 0.25f)
            {
                velocityController?.SynchronizeKinematicPose();
                velocityController?.ResetSafetyMetrics();
                State = RuntimeState.Ready;
                readyStanceHeight = RobotPosition().y;
                Detail = "ready";
                PublishState();
            }
            if (State == RuntimeState.Resetting &&
                Time.realtimeSinceStartup - stancePreparationStartedAt > 10f)
                Fail("robot reset posture did not settle");
        }

        void RestoreRobotStance()
        {
            ClearExternalCommands();
            agent?.ResetCompetitionEpisode();
            armHandController?.ResetArmPose();
            motionController = GetComponent<AimdkMotionController>();
            motionController?.ResetForEpisode();
            // TeleportRoot may leave Transform on the previous physics pose
            // until the next simulation step, especially after a fall.
            initialAgentPosition = agent != null ? agent.StandingResetPosition : RobotPosition();
            velocityController?.SynchronizeKinematicPose();
            velocityController?.ResetSafetyMetrics();
            resetPosePending = false;
            stanceStableSince = -1f;
            Physics.SyncTransforms();
        }

        bool RobotHasStableStance()
        {
            return RobotHasStableStanceAtHeight(State == RuntimeState.Running
                ? readyStanceHeight : initialAgentPosition.y);
        }

        bool RobotHasStableStanceAtHeight(float referenceHeight)
        {
            if (robotBody == null || armHandController == null ||
                !armHandController.HardwareReady ||
                !StableRoot(robotBody.velocity, robotBody.angularVelocity,
                    Vector3.Angle(robotBody.transform.up, Vector3.up),
                    referenceHeight - RobotPosition().y) ||
                (agent != null && !agent.IsGaitSettled()))
                return false;
            if (robotJoints == null)
                return false;
            foreach (ArticulationBody joint in robotJoints)
            {
                if (joint == null) continue;
                ArticulationReducedSpace speed = joint.jointVelocity;
                for (int axis = 0; axis < speed.dofCount; axis++)
                    if (float.IsNaN(speed[axis]) || float.IsInfinity(speed[axis]) ||
                        Mathf.Abs(speed[axis]) >= 0.10f)
                        return false;
            }
            return true;
        }

        static bool StableRoot(Vector3 velocity, Vector3 angularVelocity, float tilt, float heightDrop)
        {
            // The authored spawn settles slightly as soles and joint drives take load.
            return velocity.magnitude < 0.02f && angularVelocity.magnitude < 0.05f &&
                tilt < 5f && Mathf.Abs(heightDrop) < 0.05f;
        }

        void Update()
        {
            if (PauseRequested && State == RuntimeState.Running &&
                // Compare with the loaded standing height, rather than the
                // airborne spawn. Parking adds a normal knee bend; the fall
                // judge still retains its independent original height guard.
                RobotHasStableStanceAtHeight(readyStanceHeight) &&
                armHandController.DeliveryActuationSettled(null) &&
                (velocityController == null || velocityController.RequestedMotion.sqrMagnitude < 0.0001f))
            {
                ClearExternalCommands(false);
                State = RuntimeState.Paused;
                Detail = "paused";
                pausedAt = Time.realtimeSinceStartup;
                SetTimePaused(true);
                PublishState();
            }
            if (State == RuntimeState.Running)
            {
                EvaluateRobotFall();
                EvaluateMotionProgress();
                if (State != RuntimeState.Running)
                    return;
                EvaluateJudge();
                if (State != RuntimeState.Running)
                    return;
                EvaluateReturnHome();
                if (scorer != null && scorer.OfficialMode && IsInsideZone(forbiddenZone))
                    RecordJudgeViolation("forbidden_area", "robot entered forbidden area");
                if (State == RuntimeState.Running && velocityController != null &&
                    velocityController.PersistentUnsafeCommand)
                    RecordJudgeViolation("unsafe_command", "persistent unsafe base command");
                if (velocityController != null &&
                    velocityController.CollisionCount > observedCollisionCount)
                {
                    observedCollisionCount = velocityController.CollisionCount;
                    scorer?.Record("obstacle_collision", "unity", "base contacted an obstacle");
                    Fail("机器人碰撞障碍物");
                    return;
                }
                if (ElapsedSeconds() >= episodeTimeoutSeconds)
                    Fail("episode timeout");
            }
            else if (scorer != null && scorer.Active && scorer.OfficialMode &&
                scorer.ElapsedSeconds >= practiceTimeoutSeconds)
            {
                Fail("practice episode timeout");
            }

            if (Time.realtimeSinceStartup >= nextPublishTime)
            {
                nextPublishTime = Time.realtimeSinceStartup + 1f / Mathf.Max(1f, publishFrequency);
                PublishState();
            }
        }

        void EvaluateMotionProgress()
        {
            if (State != RuntimeState.Running || robotBody == null || velocityController == null)
                return;
            Vector3 requested = velocityController.RequestedMotion;
            bool translating = new Vector2(requested.x, requested.y).magnitude >= 0.04f;
            bool rotating = Mathf.Abs(requested.z) >= 0.10f;
            if (!translating && !rotating)
            {
                motionProgressStartedAt = -1f;
                return;
            }
            Vector3 position = robotBody.transform.position;
            Quaternion rotation = robotBody.transform.rotation;
            Vector3 displacement = position - motionProgressPosition;
            displacement.y = 0f;
            bool progressed = translating
                ? displacement.magnitude >= 0.12f
                : Vector3.Angle(motionProgressRotation * Vector3.forward,
                    rotation * Vector3.forward) >= 12f;
            if (motionProgressStartedAt < 0f || translating != checkingTranslation || progressed)
            {
                motionProgressStartedAt = Time.time;
                motionProgressPosition = position;
                motionProgressRotation = rotation;
                checkingTranslation = translating;
                return;
            }
            if (Time.time - motionProgressStartedAt >= robotStuckSeconds)
            {
                RecordJudgeViolation("robot_stuck",
                    "机器人卡住：持续收到移动命令但没有有效位移");
                motionProgressStartedAt = Time.time;
            }
        }

        void EvaluateRobotFall()
        {
            if (robotBody == null)
                return;
            float tilt = Vector3.Angle(robotBody.transform.up, Vector3.up);
            float heightDrop = initialAgentPosition.y - RobotPosition().y;
            float fallAngle = agent != null ? agent.navigationFallAngle : 38f;
            if (tilt < fallAngle && heightDrop < robotFallHeightDrop)
            {
                robotFallStartedAt = -1f;
                return;
            }
            if (robotFallStartedAt < 0f)
                robotFallStartedAt = Time.time;
            if (Time.time - robotFallStartedAt >= robotFallStableSeconds)
                EmergencyStop($"机器人跌倒：躯干倾角 {tilt:F1}°，高度下降 {heightDrop:F2} m");
        }

        void OnDestroy()
        {
            if (agent != null)
                agent.CompetitionFaulted -= HandleAgentFault;
            if (tabletopDistractorRoot != null)
            {
                if (Application.isPlaying)
                    Destroy(tabletopDistractorRoot);
                else
                    DestroyImmediate(tabletopDistractorRoot);
                tabletopDistractorRoot = null;
                tabletopDistractors.Clear();
                activeDistractorPoses.Clear();
            }
            Time.timeScale = previousTimeScale;
        }

        float completedElapsedSeconds;

        public void ClearExternalCommands(bool releaseHeldTarget = true)
        {
            if (velocityController != null)
                velocityController.enabled = false;
            AimdkArmHandController armHand = GetComponent<AimdkArmHandController>();
            if (armHand != null)
                armHand.ClearCommands(releaseHeldTarget);
        }

        TriggerResponse ResetEpisode(TriggerRequest request)
        {
            PauseRequested = false;
            DeliveryCompleted = false;
            RequiresPassiveStop = false;
            gripperEnvironmentContactCount = 0;
            SetTimePaused(false);
            ClearExternalCommands();
            GetComponent<GripperContactTelemetry>()?.Clear();
            ApplySeededPlacements();

            foreach (TargetSnapshot snapshot in targets)
            {
                if (snapshot.Target == null)
                    continue;
                snapshot.Target.ClearSupportContacts();
                snapshot.Target.transform.SetPositionAndRotation(snapshot.Position, snapshot.Rotation);
                if (snapshot.Body != null)
                {
                    snapshot.Body.position = snapshot.Position;
                    snapshot.Body.rotation = snapshot.Rotation;
                    snapshot.Body.isKinematic = false;
                    snapshot.Body.useGravity = true;
                    snapshot.Body.velocity = Vector3.zero;
                    snapshot.Body.angularVelocity = Vector3.zero;
                    snapshot.Body.Sleep();
                }
                snapshot.Lifted = false;
                snapshot.Captured = false;
                snapshot.ReleaseCommanded = false;
                snapshot.LostGripSince = -1f;
                snapshot.GripLossRecorded = false;
                snapshot.WrongTargetRecorded = false;
                snapshot.TippedRecorded = false;
                snapshot.PickedAwarded = false;
                snapshot.PlacementAwarded = false;
                snapshot.DeliveryStableSince = -1f;
                snapshot.DisturbanceStartedAt = -1f;
                snapshot.HorizontalDisplacement = 0f;
                snapshot.VerticalDisplacement = 0f;
                snapshot.TiltDegrees = 0f;
                snapshot.MaximumHorizontalDisplacement = 0f;
                snapshot.MaximumVerticalDisplacement = 0f;
                snapshot.MaximumTiltDegrees = 0f;
            }

            grippers?.OpenBoth(true);
            UnityEngine.Random.InitState(unchecked((int)Seed));
            Physics.SyncTransforms();
            EpisodeId++;
            completedElapsedSeconds = 0f;
            ActiveTargetIndex = -1;
            State = RuntimeState.Resetting;
            Detail = "preparing stable stance";
            resetPosePending = true;
            stanceStableSince = -1f;
            stancePreparationStartedAt = Time.realtimeSinceStartup;
            observedCollisionCount = 0;
            returnedHomeAwarded = false;
            robotFallStartedAt = -1f;
            motionProgressStartedAt = -1f;
            scorer?.Reset(EpisodeId);
            RestoreRobotStance();
            GetComponent<AimdkLocalizationPublisher>()?.ResetLocalization();
            PublishState();
            return new TriggerResponse(true, $"episode {EpisodeId} resetting");
        }

        static Quaternion BenchResetRotation(Quaternion standingRotation, double rosYaw)
        {
            Vector3 forward = standingRotation * Vector3.forward;
            float currentYaw = Mathf.Atan2(-forward.x, forward.z);
            return Quaternion.AngleAxis(
                -((float)rosYaw - currentYaw) * Mathf.Rad2Deg, Vector3.up) * standingRotation;
        }

        public TriggerResponse ResetForGraspBench(double rosX, double rosY, double rosYaw)
        {
            if (!GraspBenchController.CanConfigure(
                GraspBenchController.EnabledByCommandLine, State, rosX, rosY, rosYaw))
                return new TriggerResponse(false, "bench placement requires a ready diagnostic episode");
            if (robotBody == null)
                return new TriggerResponse(false, "robot articulation is unavailable");
            ResetEpisode(new TriggerRequest());
            Vector3 position = robotBody.transform.position;
            Quaternion rotation = BenchResetRotation(
                agent != null ? agent.StandingResetRotation : robotBody.transform.rotation, rosYaw);
            Vector3 resetPosition = new Vector3(-(float)rosY,
                agent != null ? agent.StandingResetPosition.y : position.y, (float)rosX);
            robotBody.TeleportRoot(resetPosition, rotation);
            robotBody.velocity = Vector3.zero;
            robotBody.angularVelocity = Vector3.zero;
            Physics.SyncTransforms();
            initialAgentPosition = resetPosition;
            velocityController?.SynchronizeKinematicPose();
            GetComponent<AimdkLocalizationPublisher>()?.ResetLocalization();
            Detail = "diagnostic grasp bench initialized; navigation not evaluated";
            PublishState();
            return new TriggerResponse(true, $"bench episode {EpisodeId} resetting");
        }

        TriggerResponse StartEpisode(TriggerRequest request)
        {
            if (State != RuntimeState.Ready)
                return new TriggerResponse(false, "reset the episode before starting");
            if (!RobotHasStableStance())
                return new TriggerResponse(false, "robot posture is not ready; reset before starting");
            if (ActiveTargetIndex < 0 || ActiveTargetIndex >= targets.Count)
                return new TriggerResponse(false, "select a valid target_index before starting");
            SetTimePaused(false);
            ClearExternalCommands();
            State = RuntimeState.Running;
            Detail = "running";
            episodeStartedAt = Time.realtimeSinceStartup;
            if (scorer != null && !scorer.Active)
                scorer.Begin(EpisodeId, false);
            pausedAt = 0f;
            if (velocityController != null)
            {
                velocityController.ResetSafetyMetrics();
                velocityController.SynchronizeKinematicPose();
                velocityController.enabled = true;
            }
            PublishState();
            return new TriggerResponse(true, $"episode {EpisodeId} started");
        }

        // Both the local UI and WebSocket endpoint use this main-thread entry point.
        public TriggerResponse ExecuteOperatorCommand(string command, int targetIndex, uint seed)
        {
            switch (command)
            {
                case "start":
                    if (State != RuntimeState.Ready)
                        return new TriggerResponse(false, "reset the episode before starting");
                    SelectSeed(new UInt32Msg(seed));
                    SelectTarget(new UInt32Msg(unchecked((uint)targetIndex)));
                    return StartEpisode(new TriggerRequest());
                case "reset":
                    if (State == RuntimeState.Resetting)
                        return new TriggerResponse(false, "reset already in progress");
                    Seed = seed;
                    return ResetEpisode(new TriggerRequest());
                case "start_practice":
                    return StartPractice(new TriggerRequest());
                case "pause":
                case "resume":
                    SetBoolResponse result = SetPaused(new SetBoolRequest(command == "pause"));
                    return new TriggerResponse(result.success, result.message);
                case "select_target":
                    if (State != RuntimeState.Ready || targetIndex < 0 ||
                        targetIndex >= targets.Count || !targets[targetIndex].Target.available)
                        return new TriggerResponse(false, "target selection requires a ready episode and valid target");
                    SelectTarget(new UInt32Msg((uint)targetIndex));
                    return new TriggerResponse(true, Detail);
                case "set_seed":
                    if (State != RuntimeState.Ready)
                        return new TriggerResponse(false, "seed selection requires a ready episode");
                    SelectSeed(new UInt32Msg(seed));
                    return new TriggerResponse(true, Detail);
                default:
                    return new TriggerResponse(false, "unknown operator command");
            }
        }

        public TriggerResponse SetTabletopDistractors(bool enabled)
        {
            if (State != RuntimeState.Ready)
                return new TriggerResponse(false, "distractor mode requires a ready episode");
            TabletopDistractorsEnabled = enabled;
            ApplyTabletopDistractors();
            Physics.SyncTransforms();
            Detail = enabled ? "tabletop distractors enabled" : "tabletop distractors disabled";
            PublishState();
            return new TriggerResponse(true, Detail);
        }

        void ConfigureSceneOptionsFromCommandLine()
        {
            string[] arguments = Environment.GetCommandLineArgs();
            for (int i = 0; i < arguments.Length; i++)
            {
                if (string.Equals(arguments[i], "--tabletop-distractors", StringComparison.Ordinal))
                {
                    TabletopDistractorsEnabled = true;
                }
                else if (string.Equals(arguments[i], "--target-offset-range", StringComparison.Ordinal) &&
                    i + 1 < arguments.Length &&
                    float.TryParse(arguments[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture,
                        out float parsedRange) &&
                    float.IsFinite(parsedRange))
                {
                    targetOffsetRangeMeters = Mathf.Clamp(parsedRange, 0f, 0.12f);
                }
            }
        }

        TriggerResponse StartPractice(TriggerRequest request)
        {
            if (State != RuntimeState.Ready)
                return new TriggerResponse(false, "reset before starting a practice round");
            scorer?.Begin(EpisodeId, true);
            Detail = "practice round started; waiting for voice task";
            PublishState();
            return new TriggerResponse(true, $"practice episode {EpisodeId} started");
        }

        SetBoolResponse SetPaused(SetBoolRequest request)
        {
            if (scorer != null && scorer.Active && scorer.OfficialMode)
            {
                Fail("operator changed pause state during practice round");
                return new SetBoolResponse(false, Detail);
            }
            if (request.data && State != RuntimeState.Running)
                return new SetBoolResponse(false, "only a running episode can be paused");
            if (!request.data && State != RuntimeState.Paused &&
                !(State == RuntimeState.Running && PauseRequested))
                return new SetBoolResponse(false, "episode is not paused");

            if (request.data)
            {
                PauseRequested = true;
                Detail = "pause requested; waiting for physical stop";
            }
            else
            {
                PauseRequested = false;
                if (State == RuntimeState.Running)
                {
                    Detail = "running";
                    PublishState();
                    return new SetBoolResponse(true, Detail);
                }
                SetTimePaused(false);
                float pausedDuration = Time.realtimeSinceStartup - pausedAt;
                episodeStartedAt += pausedDuration;
                foreach (TargetSnapshot snapshot in targets)
                {
                    if (snapshot.DeliveryStableSince >= 0f)
                        snapshot.DeliveryStableSince += pausedDuration;
                    if (snapshot.LostGripSince >= 0f)
                        snapshot.LostGripSince += pausedDuration;
                }
                pausedAt = 0f;
                State = RuntimeState.Running;
                Detail = "running";
                if (velocityController != null)
                    velocityController.enabled = true;
            }
            PublishState();
            return new SetBoolResponse(true, Detail);
        }

        void CaptureTargets()
        {
            targets.Clear();
            ElderCareTargetItem[] found = FindObjectsByType<ElderCareTargetItem>(
                FindObjectsInactive.Include, FindObjectsSortMode.None);
            Array.Sort(found, (left, right) => string.CompareOrdinal(left.name, right.name));
            foreach (ElderCareTargetItem target in found)
            {
                Rigidbody body = target.GetComponent<Rigidbody>();
                Bounds bounds = TargetBounds(target);
                targets.Add(new TargetSnapshot
                {
                    Target = target,
                    Body = body,
                    BasePosition = target.transform.position,
                    BaseRotation = target.transform.rotation,
                    BaseBounds = bounds,
                    Position = target.transform.position,
                    Rotation = target.transform.rotation,
                    LocalUprightAxis = Quaternion.Inverse(target.transform.rotation) * Vector3.up,
                    InitialBottom = bounds.min.y
                });
            }
        }

        void CaptureMovableObstacles()
        {
            movableObstacles.Clear();
            MovableObstacleItem[] found = FindObjectsByType<MovableObstacleItem>(
                FindObjectsInactive.Exclude, FindObjectsSortMode.None);
            Array.Sort(found, (left, right) =>
                string.CompareOrdinal(left.EffectiveId, right.EffectiveId));

            var usedIds = new HashSet<string>(StringComparer.Ordinal);
            foreach (MovableObstacleItem obstacle in found)
            {
                if (obstacle == null)
                    continue;
                string id = obstacle.EffectiveId;
                if (!usedIds.Add(id))
                {
                    int suffix = 1;
                    while (!usedIds.Add($"{id}_{suffix}"))
                        suffix++;
                    id = $"{id}_{suffix}";
                }

                Vector3 basePosition = obstacle.transform.position;
                Quaternion baseRotation = obstacle.transform.rotation;
                float baseYawDegrees = Mathf.Repeat(obstacle.transform.eulerAngles.y, 360f);
                obstacle.ComputeFootprint(
                    out Vector2 centerOffset,
                    out Vector2 halfExtents,
                    out float baseBoxYawRad,
                    out float clearanceRadius);

                List<Transform> linkedRoots = obstacle.CollectRigidLinkedRoots();
                var linkedSnapshots = new LinkedPartSnapshot[linkedRoots.Count];
                for (int i = 0; i < linkedRoots.Count; i++)
                {
                    Transform part = linkedRoots[i];
                    linkedSnapshots[i] = new LinkedPartSnapshot
                    {
                        Transform = part,
                        BaseWorldOffset = part.position - basePosition,
                        BaseRotation = part.rotation
                    };
                }

                movableObstacles.Add(new MovableObstacleSnapshot
                {
                    Item = obstacle,
                    Id = id,
                    BasePosition = basePosition,
                    BaseRotation = baseRotation,
                    BaseYawDegrees = baseYawDegrees,
                    Spec = new ObstacleLayoutPlanner.ObstacleSpec(
                        id,
                        basePosition,
                        halfExtents,
                        obstacle.allowedUnityXRange,
                        obstacle.allowedUnityZRange,
                        obstacle.allowYawRotation,
                        clearanceRadius,
                        centerOffset,
                        baseBoxYawRad),
                    LinkedParts = linkedSnapshots,
                    Position = basePosition,
                    YawDegrees = baseYawDegrees
                });
            }
            ObstacleLayoutValid = true;
            ObstacleLayoutAttempts = 0;
        }

        public Dictionary<string, float[]> CopyObstaclePositionsUnity()
        {
            var result = new Dictionary<string, float[]>(movableObstacles.Count, StringComparer.Ordinal);
            for (int i = 0; i < movableObstacles.Count; i++)
            {
                MovableObstacleSnapshot snapshot = movableObstacles[i];
                if (snapshot.Item == null)
                    continue;
                Vector3 position = snapshot.Item.transform.position;
                result[snapshot.Id] = new[]
                {
                    position.x,
                    position.y,
                    position.z,
                    snapshot.YawDegrees
                };
            }
            return result;
        }

        bool TryResolveStaticSkeletonGrid(out ObstacleLayoutPlanner.GridMap grid)
        {
            if (cachedSkeletonGrid.HasValue)
            {
                grid = cachedSkeletonGrid.Value;
                return true;
            }

            StoredMap map = localization?.ActiveMap;
            if (map == null)
            {
                if (mapServer == null)
                    mapServer = GetComponent<AimdkMapServer>();
                map = mapServer?.Catalog?.FindByName("eldercare");
            }
            if (map == null && !skeletonGridLoadAttempted)
            {
                skeletonGridLoadAttempted = true;
                string directory = Path.Combine(Application.streamingAssetsPath, "AimdkMaps");
                if (Directory.Exists(directory))
                {
                    try
                    {
                        map = new StoredMapCatalog(directory).FindByName("eldercare");
                    }
                    catch (Exception error) when (error is InvalidDataException ||
                        error is IOException || error is ArgumentException ||
                        error is UnauthorizedAccessException ||
                        error is System.Security.SecurityException)
                    {
                        Debug.LogWarning(
                            $"[ObstacleLayout] Failed to load static map catalog: {error.Message}",
                            this);
                    }
                }
            }

            if (map == null)
            {
                grid = default;
                return false;
            }

            cachedSkeletonGrid = ObstacleLayoutPlanner.GridMap.FromStoredMap(map);
            grid = cachedSkeletonGrid.Value;
            return true;
        }

        void ApplySeededObstacleLayout()
        {
            if (movableObstacles.Count == 0)
            {
                ObstacleLayoutValid = true;
                ObstacleLayoutAttempts = 0;
                return;
            }

            if (Seed == 42u)
            {
                RestoreBaselineObstacles();
                ObstacleLayoutValid = true;
                ObstacleLayoutAttempts = 0;
                Debug.Log(
                    $"[ObstacleLayout] seed=42 baseline restored ({movableObstacles.Count} movable obstacles).",
                    this);
                return;
            }

            if (!TryResolveStaticSkeletonGrid(out ObstacleLayoutPlanner.GridMap skeletonGrid))
            {
                RestoreBaselineObstacles();
                ObstacleLayoutValid = false;
                ObstacleLayoutAttempts = 0;
                Debug.LogWarning(
                    $"[ObstacleLayout] seed={Seed} kept baseline: static skeleton map is unavailable.",
                    this);
                return;
            }

            var specs = new ObstacleLayoutPlanner.ObstacleSpec[movableObstacles.Count];
            for (int i = 0; i < movableObstacles.Count; i++)
                specs[i] = movableObstacles[i].Spec;

            Vector3 startUnity = agent != null ? agent.StandingResetPosition : initialAgentPosition;
            ObstacleLayoutPlanner.KeyPoint[] keyPoints =
                ObstacleLayoutPlanner.DefaultElderCareKeyPoints(startUnity);
            ObstacleLayoutPlanner.LayoutResult layout =
                ObstacleLayoutPlanner.Plan(skeletonGrid, specs, keyPoints, Seed);

            ObstacleLayoutValid = layout.Valid;
            ObstacleLayoutAttempts = layout.AttemptCount;
            if (!layout.Valid)
            {
                RestoreBaselineObstacles();
                Debug.LogWarning(
                    $"[ObstacleLayout] seed={Seed} rejected after {layout.AttemptCount} attempts " +
                    $"({layout.FailureReason}); reverted to baseline.",
                    this);
                return;
            }

            StringBuilder summary = new StringBuilder();
            summary.Append(
                $"[ObstacleLayout] seed={Seed} valid=True attempts={layout.AttemptCount} ");
            for (int i = 0; i < movableObstacles.Count; i++)
            {
                MovableObstacleSnapshot snapshot = movableObstacles[i];
                ObstacleLayoutPlanner.ObstaclePlacement placement = layout.Placements[i];
                ApplyObstaclePose(snapshot, placement.PositionUnity, placement.DeltaYawDegrees);
                if (i > 0) summary.Append(", ");
                summary.Append(string.Format(
                    CultureInfo.InvariantCulture,
                    "{0}=({1:F2},{2:F2},yaw={3:F0}deg,d={4:F2}m)",
                    snapshot.Id,
                    snapshot.Position.x,
                    snapshot.Position.z,
                    snapshot.YawDegrees,
                    placement.MovedDistanceM));
            }
            Debug.Log(summary.ToString(), this);
        }

        void RestoreBaselineObstacles()
        {
            for (int i = 0; i < movableObstacles.Count; i++)
            {
                MovableObstacleSnapshot snapshot = movableObstacles[i];
                ApplyObstaclePose(snapshot, snapshot.BasePosition, 0f);
            }
        }

        static void ApplyObstaclePose(
            MovableObstacleSnapshot snapshot,
            Vector3 targetPosition,
            float deltaYawDegrees)
        {
            if (snapshot.Item == null)
                return;
            Quaternion deltaRotation = Quaternion.AngleAxis(deltaYawDegrees, Vector3.up);
            snapshot.Item.transform.SetPositionAndRotation(
                targetPosition, deltaRotation * snapshot.BaseRotation);
            if (snapshot.LinkedParts != null)
            {
                for (int i = 0; i < snapshot.LinkedParts.Length; i++)
                {
                    LinkedPartSnapshot part = snapshot.LinkedParts[i];
                    if (part.Transform == null)
                        continue;
                    part.Transform.SetPositionAndRotation(
                        targetPosition + deltaRotation * part.BaseWorldOffset,
                        deltaRotation * part.BaseRotation);
                }
            }
            snapshot.Position = targetPosition;
            snapshot.YawDegrees = Mathf.Repeat(snapshot.BaseYawDegrees + deltaYawDegrees, 360f);
        }

        void EvaluateJudge()
        {
            for (int i = 0; i < targets.Count; i++)
            {
                TargetSnapshot snapshot = targets[i];
                if (snapshot.Target == null)
                    continue;
                Bounds bounds = TargetBounds(snapshot.Target);
                Vector3 displacement = snapshot.Target.transform.position - snapshot.Position;
                displacement.y = 0f;
                snapshot.HorizontalDisplacement = displacement.magnitude;
                snapshot.VerticalDisplacement =
                    snapshot.Target.transform.position.y - snapshot.Position.y;
                snapshot.TiltDegrees = Vector3.Angle(
                    Vector3.up, snapshot.Target.transform.rotation * snapshot.LocalUprightAxis);
                snapshot.MaximumHorizontalDisplacement = Mathf.Max(
                    snapshot.MaximumHorizontalDisplacement,
                    snapshot.HorizontalDisplacement);
                snapshot.MaximumVerticalDisplacement = Mathf.Max(
                    snapshot.MaximumVerticalDisplacement,
                    snapshot.VerticalDisplacement);
                snapshot.MaximumTiltDegrees = Mathf.Max(
                    snapshot.MaximumTiltDegrees, snapshot.TiltDegrees);
                bool held = armHandController != null &&
                    armHandController.IsHoldingTarget(snapshot.Target);
                if ((held || snapshot.Captured) &&
                    snapshot.VerticalDisplacement >= liftedHeightThreshold)
                {
                    snapshot.Lifted = true;
                    if (i == ActiveTargetIndex && !snapshot.PickedAwarded)
                    {
                        snapshot.PickedAwarded = true;
                        scorer?.Record("target_picked", "unity", $"lifted {snapshot.Target.name}");
                    }
                }

                if (snapshot.Lifted && i != ActiveTargetIndex && !snapshot.WrongTargetRecorded)
                {
                    snapshot.WrongTargetRecorded = true;
                    RecordJudgeViolation("wrong_target_lifted",
                        $"wrong target lifted: {snapshot.Target.name}");
                }

                if (i == ActiveTargetIndex && !held && !snapshot.Captured &&
                    snapshot.TiltDegrees >= preGraspTipFailureDegrees &&
                    !snapshot.TippedRecorded)
                {
                    snapshot.TippedRecorded = true;
                    RecordJudgeViolation("target_tipped",
                        $"夹爪碰倒目标 {ChineseTargetName(snapshot.Target)}");
                }

                // Displacement and tilt remain judge facts. Competition rules
                // score collisions separately; disturbance alone is not an
                // episode-ending condition.
                snapshot.DisturbanceStartedAt = -1f;
            }

            if (ActiveTargetIndex < 0 || ActiveTargetIndex >= targets.Count)
                return;
            TargetSnapshot active = targets[ActiveTargetIndex];
            if (active.Target == null)
                return;
            Bounds activeBounds = TargetBounds(active.Target);
            bool activelyHeld = armHandController != null &&
                armHandController.IsHoldingTarget(active.Target);
            // A target can be knocked from its table before it clears the lift
            // threshold. Fail the task while retaining upright leg support.
            if (!activelyHeld && activeBounds.max.y < active.InitialBottom - liftedHeightThreshold)
            {
                Fail($"target dropped: {active.Target.name}");
                return;
            }
            if (!active.Lifted || deliveryCenter == null)
                return;
            if (!activelyHeld && !active.ReleaseCommanded)
            {
                if (active.LostGripSince < 0f)
                    active.LostGripSince = Time.realtimeSinceStartup;
                if (Time.realtimeSinceStartup - active.LostGripSince >= 0.50f &&
                    !active.GripLossRecorded)
                {
                    active.GripLossRecorded = true;
                    RecordJudgeViolation("target_slipped",
                        $"target slipped before release: {active.Target.name}");
                }
            }
            else
                active.LostGripSince = -1f;
            Vector3 delta = active.Target.transform.position - DeliveryPoint();
            delta.y = 0f;
            bool delivered = active.ReleaseCommanded &&
                active.HorizontalDisplacement >= objectDisplacementThreshold &&
                delta.magnitude <= deliveryRadius &&
                active.Body != null && active.Body.velocity.magnitude <= 0.10f &&
                active.Body.angularVelocity.magnitude <= 0.20f &&
                (armHandController == null ||
                 (!armHandController.IsHoldingTarget(active.Target) &&
                  armHandController.DeliveryActuationSettled(active.Target))) &&
                IsSupportedByDelivery(active.Target);
            if (!delivered)
            {
                if (active.DeliveryStableSince >= 0f)
                    Debug.Log($"Delivery stability reset for {active.Target.name}.", this);
                active.DeliveryStableSince = -1f;
                return;
            }
            if (active.DeliveryStableSince < 0f)
            {
                active.DeliveryStableSince = Time.realtimeSinceStartup;
                Debug.Log($"Delivery stability started for {active.Target.name}.", this);
            }
            if (Time.realtimeSinceStartup - active.DeliveryStableSince < stableDeliverySeconds)
                return;
            if (!active.PlacementAwarded)
            {
                active.PlacementAwarded = true;
                scorer?.Record("target_placed", "unity", $"placed {active.Target.name}");
                if (velocityController == null || velocityController.CollisionCount == 0)
                    scorer?.Record("obstacle_avoided", "unity", "completed without obstacle contact");
                scorer?.Complete();
            }
            // A placement score alone is not a terminal result. Wait until the
            // arm has withdrawn/released control and the physical robot is still.
            if (delta.magnitude < 0.10f && RobotHasStableStance() &&
                armHandController != null && armHandController.GripperEnvironmentMonitorReady() &&
                gripperEnvironmentContactCount == 0 &&
                (velocityController == null || velocityController.CollisionCount == 0))
                CompleteDelivery();
        }

        void CompleteDelivery()
        {
            if (State != RuntimeState.Running)
                return;
            completedElapsedSeconds = ElapsedSeconds();
            DeliveryCompleted = true;
            PauseRequested = false;
            State = RuntimeState.Stopped;
            Detail = "delivery complete";
            ClearExternalCommands(false);
            SetTimePaused(true);
            PublishState();
        }

        public void NotifyTargetCaptured(ElderCareTargetItem target)
        {
            if (State == RuntimeState.Running && target == ActiveTarget)
            {
                if (ActiveTargetIndex >= 0 && ActiveTargetIndex < targets.Count)
                    targets[ActiveTargetIndex].Captured = true;
                Detail = $"grasped {target.name}; waiting for lift";
            }
        }

        public void NotifyTargetReleaseCommanded(ElderCareTargetItem target)
        {
            if (State == RuntimeState.Running && target == ActiveTarget &&
                ActiveTargetIndex >= 0 && ActiveTargetIndex < targets.Count &&
                targets[ActiveTargetIndex].Captured)
                targets[ActiveTargetIndex].ReleaseCommanded = true;
        }

        static string ChineseTargetName(ElderCareTargetItem target)
        {
            if (target == null)
                return "未知物品";
            switch (target.itemType)
            {
                case ElderCareItemType.Cup: return "水杯";
                case ElderCareItemType.MedicineBottle: return "药瓶";
                case ElderCareItemType.MedicineBox: return "药盒";
                case ElderCareItemType.Milk: return "牛奶";
                default: return target.name;
            }
        }

        public void NotifyTargetContact(ElderCareTargetItem target)
        {
            if (State == RuntimeState.Running && target == ActiveTarget)
                scorer?.Record("target_contact", "unity", $"contacted {target.name}");
        }

        public void NotifyReturnedHome()
        {
            if (State == RuntimeState.Running && armHandController != null &&
                armHandController.IsHoldingTarget(ActiveTarget))
                scorer?.Record("returned_home", "unity", "returned to departure area with target");
        }

        void EvaluateReturnHome()
        {
            if (returnedHomeAwarded || agent == null ||
                armHandController == null || !armHandController.IsHoldingTarget(ActiveTarget))
                return;
            Vector3 delta = RobotPosition() - initialAgentPosition;
            delta.y = 0f;
            if (delta.magnitude > 0.45f)
                return;
            returnedHomeAwarded = true;
            NotifyReturnedHome();
        }

        bool IsInsideZone(ElderCareZoneMarker zone)
        {
            if (zone == null || agent == null)
                return false;
            Vector3 local = zone.transform.InverseTransformPoint(RobotPosition());
            return Mathf.Abs(local.x) <= zone.zoneSize.x * 0.5f &&
                Mathf.Abs(local.z) <= zone.zoneSize.y * 0.5f;
        }

        Vector3 RobotPosition() => robotBody != null
            ? robotBody.transform.position : agent != null ? agent.transform.position : Vector3.zero;

        void PublishState()
        {
            if (ros == null)
                return;
            float elapsed = ElapsedSeconds();
            float unsafeSeconds = velocityController != null
                ? velocityController.UnsafeCommandSeconds : 0f;
            float penaltySeconds = velocityController != null
                ? velocityController.SafetyPenaltySeconds : 0f;
            int violationCount = velocityController != null
                ? velocityController.SafetyViolationCount : 0;
            float pathLength = velocityController != null
                ? velocityController.PathLengthMeters : 0f;
            float collisionSeconds = velocityController != null
                ? velocityController.CollisionBlockedSeconds : 0f;
            int collisionCount = velocityController != null
                ? velocityController.CollisionCount : 0;
            float adjustedTime = elapsed + penaltySeconds;
            string adjustedTimeJson = adjustedTime.ToString("0.000", CultureInfo.InvariantCulture);
            TargetSnapshot activeSnapshot = ActiveTargetIndex >= 0 &&
                ActiveTargetIndex < targets.Count ? targets[ActiveTargetIndex] : null;
            bool targetHeld = activeSnapshot != null && armHandController != null &&
                armHandController.IsHoldingTarget(activeSnapshot.Target);
            float deliveryDistance = -1f;
            bool deliverySupported = false;
            bool targetDisplacedForDelivery = false;
            float targetSpeed = 0f;
            float targetAngularSpeed = 0f;
            float targetDisplacement = 0f;
            float targetVerticalDisplacement = 0f;
            float targetMaximumVerticalDisplacement = 0f;
            float targetTilt = 0f;
            float maximumNonTargetDisplacement = 0f;
            float maximumNonTargetTilt = 0f;
            bool deliveryReady = false;
            float deliveryStableSeconds = 0f;
            bool targetJawContact = armHandController != null && activeSnapshot != null &&
                armHandController.HasTargetJawContact(activeSnapshot.Target);
            bool deliveryActuationSettled = armHandController == null ||
                (activeSnapshot != null &&
                 armHandController.DeliveryActuationSettled(activeSnapshot.Target));
            bool gripperEnvironmentMonitorReady = armHandController != null &&
                armHandController.GripperEnvironmentMonitorReady();
            float narrowContactDistance = armHandController != null
                ? armHandController.LastNarrowContactDistance : -1f;
            float wideContactDistance = armHandController != null
                ? armHandController.LastWideContactDistance : -1f;
            Vector3 narrowContactOffset = armHandController != null
                ? armHandController.LastNarrowContactOffset : Vector3.zero;
            Vector3 wideContactOffset = armHandController != null
                ? armHandController.LastWideContactOffset : Vector3.zero;
            if (activeSnapshot != null && activeSnapshot.Target != null && deliveryCenter != null)
            {
                Vector3 deliveryDelta = activeSnapshot.Target.transform.position - DeliveryPoint();
                deliveryDelta.y = 0f;
                deliveryDistance = deliveryDelta.magnitude;
                deliverySupported = IsSupportedByDelivery(activeSnapshot.Target);
                if (activeSnapshot.Body != null)
                {
                    targetSpeed = activeSnapshot.Body.velocity.magnitude;
                    targetAngularSpeed = activeSnapshot.Body.angularVelocity.magnitude;
                }
                targetDisplacedForDelivery =
                    activeSnapshot.HorizontalDisplacement >= objectDisplacementThreshold;
                deliveryReady = activeSnapshot.Lifted && activeSnapshot.ReleaseCommanded &&
                    targetDisplacedForDelivery &&
                    deliveryDistance <= deliveryRadius &&
                    activeSnapshot.Body != null && targetSpeed <= 0.10f &&
                    activeSnapshot.Body.angularVelocity.magnitude <= 0.20f &&
                    !targetHeld && deliverySupported && deliveryActuationSettled;
                if (deliveryReady && activeSnapshot.DeliveryStableSince >= 0f)
                    deliveryStableSeconds = Mathf.Max(
                        0f, Time.realtimeSinceStartup -
                        activeSnapshot.DeliveryStableSince);
                targetDisplacement = activeSnapshot.HorizontalDisplacement;
                targetVerticalDisplacement = activeSnapshot.VerticalDisplacement;
                targetMaximumVerticalDisplacement =
                    activeSnapshot.MaximumVerticalDisplacement;
                targetTilt = activeSnapshot.TiltDegrees;
            }
            for (int i = 0; i < targets.Count; i++)
            {
                if (i == ActiveTargetIndex)
                    continue;
                maximumNonTargetDisplacement = Mathf.Max(
                    maximumNonTargetDisplacement,
                    targets[i].MaximumHorizontalDisplacement);
                maximumNonTargetTilt = Mathf.Max(
                    maximumNonTargetTilt, targets[i].MaximumTiltDegrees);
            }
            string targetSpeedJson = targetSpeed.ToString("0.000", CultureInfo.InvariantCulture);
            string targetAngularSpeedJson = targetAngularSpeed.ToString("0.000", CultureInfo.InvariantCulture);
            ros.Publish(statusTopic, new StringMsg(
                $"{{\"episode_id\":{EpisodeId},\"state\":\"{State.ToString().ToLowerInvariant()}\"," +
                $"\"pause_requested\":{(PauseRequested ? "true" : "false")}," +
                $"\"delivery_completed\":{(DeliveryCompleted ? "true" : "false")}," +
                $"\"elapsed_sec\":{elapsed:F3},\"target_index\":{ActiveTargetIndex}," +
                $"\"seed\":{Seed},\"tabletop_distractors_enabled\":{(TabletopDistractorsEnabled ? "true" : "false")}," +
                $"\"tabletop_distractor_count\":{activeDistractorPoses.Count},\"detail\":\"{EscapeJson(Detail)}\"," +
                $"\"navigation_metrics\":{{\"path_length_m\":{pathLength:F3}," +
                $"\"unsafe_command_sec\":{unsafeSeconds:F3}," +
                $"\"limiter_interventions\":{violationCount}," +
                $"\"collision_count\":{collisionCount}," +
                $"\"collision_blocked_sec\":{collisionSeconds:F3}," +
                $"\"penalty_sec\":{penaltySeconds:F3}," +
                $"\"adjusted_time_sec\":{adjustedTimeJson}}}," +
                $"\"judge_metrics\":{{\"target_lifted\":" +
                (activeSnapshot != null && activeSnapshot.Lifted ? "true" : "false") +
                $",\"target_held\":" + (targetHeld ? "true" : "false") +
                $",\"release_commanded\":" +
                (activeSnapshot != null && activeSnapshot.ReleaseCommanded ? "true" : "false") +
                $",\"delivery_distance_m\":{deliveryDistance:F3}," +
                $"\"delivery_supported\":" + (deliverySupported ? "true" : "false") +
                ",\"target_jaw_contact\":" + (targetJawContact ? "true" : "false") +
                ",\"delivery_actuation_settled\":" + (deliveryActuationSettled ? "true" : "false") +
                ",\"gripper_environment_monitor_ready\":" + (gripperEnvironmentMonitorReady ? "true" : "false") +
                $",\"gripper_environment_contact_count\":{gripperEnvironmentContactCount}" +
                $",\"delivery_radius_m\":{deliveryRadius:F3}" +
                $",\"delivery_required_stable_sec\":{stableDeliverySeconds:F3}" +
                ",\"target_displaced_for_delivery\":" +
                (targetDisplacedForDelivery ? "true" : "false") +
                ",\"delivery_ready\":" + (deliveryReady ? "true" : "false") +
                $",\"delivery_stable_sec\":{deliveryStableSeconds:F3}" +
                ",\"target_speed_mps\":" + targetSpeedJson +
                ",\"target_angular_speed_radps\":" + targetAngularSpeedJson +
                $",\"target_displacement_m\":{targetDisplacement:F3}" +
                $",\"target_vertical_displacement_m\":{targetVerticalDisplacement:F3}" +
                $",\"target_max_vertical_displacement_m\":{targetMaximumVerticalDisplacement:F3}" +
                $",\"target_tilt_deg\":{targetTilt:F1}" +
                $",\"max_non_target_displacement_m\":{maximumNonTargetDisplacement:F3}" +
                $",\"max_non_target_tilt_deg\":{maximumNonTargetTilt:F1}" +
                $",\"narrow_contact_distance_m\":{narrowContactDistance:F3}," +
                $"\"wide_contact_distance_m\":{wideContactDistance:F3}," +
                $"\"narrow_contact_offset_unity\":[{narrowContactOffset.x:F3}," +
                $"{narrowContactOffset.y:F3},{narrowContactOffset.z:F3}]," +
                $"\"wide_contact_offset_unity\":[{wideContactOffset.x:F3}," +
                $"{wideContactOffset.y:F3},{wideContactOffset.z:F3}]" + "}}"));

            StoredMap activeMap = localization?.ActiveMap;
            if (activeMap == null) return;
            PoseMsg[] poses = new PoseMsg[targets.Count];
            StringBuilder metadata = new StringBuilder("{\"frame_id\":\"map\",\"targets\":[");
            for (int i = 0; i < targets.Count; i++)
            {
                TargetSnapshot snapshot = targets[i];
                Bounds targetBounds = TargetBounds(snapshot.Target);
                poses[i] = activeMap.WorldPose(targetBounds.center, snapshot.Target.transform.rotation);
                Vector3 a = activeMap.WorldVector(Vector3.right * targetBounds.size.x);
                Vector3 b = activeMap.WorldVector(Vector3.up * targetBounds.size.y);
                Vector3 c = activeMap.WorldVector(Vector3.forward * targetBounds.size.z);
                Vector3 size = new Vector3(Mathf.Abs(a.x) + Mathf.Abs(b.x) + Mathf.Abs(c.x),
                    Mathf.Abs(a.y) + Mathf.Abs(b.y) + Mathf.Abs(c.y),
                    Mathf.Abs(a.z) + Mathf.Abs(b.z) + Mathf.Abs(c.z));
                if (i > 0)
                    metadata.Append(',');
                metadata.Append($"{{\"index\":{i},\"id\":\"{EscapeJson(snapshot.Target.name)}\"," +
                    $"\"type\":\"{snapshot.Target.itemType}\",\"available\":" +
                    (snapshot.Target.available ? "true" : "false") +
                    $",\"size_m\":[{size.x:F3},{size.y:F3},{size.z:F3}]}}");
            }
            metadata.Append("]}");
            ros.Publish(targetPosesTopic, new PoseArrayMsg(
                new HeaderMsg { stamp = RosTime.Now(), frame_id = mapFrame }, poses));
            ros.Publish(targetMetadataTopic, new StringMsg(metadata.ToString()));
        }

        void HandleAgentFault(string reason)
        {
            if (State == RuntimeState.Running || State == RuntimeState.Paused)
                EmergencyStop(reason);
        }

        void SelectTarget(UInt32Msg message)
        {
            if (State != RuntimeState.Ready)
                return;
            int index = unchecked((int)message.data);
            if (index < 0 || index >= targets.Count || !targets[index].Target.available)
            {
                ActiveTargetIndex = -1;
                Detail = $"invalid target_index {message.data}";
            }
            else
            {
                ActiveTargetIndex = index;
                Detail = $"selected {targets[index].Target.name}";
            }
            PublishState();
        }

        void SelectSeed(UInt32Msg message)
        {
            if (State == RuntimeState.Running || State == RuntimeState.Paused)
                return;
            Seed = message.data;
            if (State == RuntimeState.Ready)
                ApplySeededPlacements();
            Detail = $"seed set to {Seed}";
            PublishState();
        }

        static Vector3 SeededPlacementOffset(uint seed, int targetIndex) =>
            SeededPlacementOffsetWithRange(seed, targetIndex, 0.04f);

        static Vector3 SeededPlacementOffsetWithRange(uint seed, int targetIndex, float maxOffsetMeters)
        {
            // Preserve the established seed-42 placement for comparisons with older runs.
            if (seed == 42 || maxOffsetMeters <= 0f)
                return Vector3.zero;
            uint mixed = seed ^ (unchecked((uint)(targetIndex + 1)) * 0x9E3779B9u);
            var random = new System.Random(unchecked((int)mixed));
            return new Vector3(
                ((float)random.NextDouble() * 2f - 1f) * maxOffsetMeters,
                0f,
                ((float)random.NextDouble() * 2f - 1f) * maxOffsetMeters);
        }

        static Vector3 FitOffsetToSupport(Vector3 offset, Bounds bounds)
        {
            foreach (UpstreamTestScene.Table table in UpstreamTestScene.Settings.tables)
            {
                float centerX = -table.center[1];
                float centerZ = table.center[0];
                float halfX = table.size[1] * .5f;
                float halfZ = table.size[0] * .5f;
                if (Mathf.Abs(bounds.center.x - centerX) > halfX ||
                    Mathf.Abs(bounds.center.z - centerZ) > halfZ)
                    continue;

                const float margin = .005f;
                float minX = centerX - halfX + margin - bounds.min.x;
                float maxX = centerX + halfX - margin - bounds.max.x;
                float minZ = centerZ - halfZ + margin - bounds.min.z;
                float maxZ = centerZ + halfZ - margin - bounds.max.z;
                // Zero stays allowed when the calibrated baseline already overhangs an edge.
                return new Vector3(
                    Mathf.Clamp(offset.x, Mathf.Min(0f, minX), Mathf.Max(0f, maxX)),
                    0f,
                    Mathf.Clamp(offset.z, Mathf.Min(0f, minZ), Mathf.Max(0f, maxZ)));
            }
            return Vector3.zero;
        }

        void ApplySeededPlacements()
        {
            for (int i = 0; i < targets.Count; i++)
            {
                TargetSnapshot snapshot = targets[i];
                if (snapshot.Target == null)
                    continue;
                Vector3 offset = SeededPlacementOffsetWithRange(Seed, i, targetOffsetRangeMeters);
                snapshot.Position = snapshot.BasePosition + FitOffsetToSupport(offset, snapshot.BaseBounds);
                snapshot.Rotation = snapshot.BaseRotation;
                snapshot.Target.ClearSupportContacts();
                snapshot.Target.transform.SetPositionAndRotation(snapshot.Position, snapshot.Rotation);
                if (snapshot.Body == null)
                    continue;
                snapshot.Body.position = snapshot.Position;
                snapshot.Body.rotation = snapshot.Rotation;
                snapshot.Body.velocity = Vector3.zero;
                snapshot.Body.angularVelocity = Vector3.zero;
                snapshot.Body.Sleep();
            }
            ApplySeededObstacleLayout();
            ApplyTabletopDistractors();
            Physics.SyncTransforms();
        }

        public Dictionary<string, float[]> CopyDistractorPositionsUnity()
        {
            var result = new Dictionary<string, float[]>(activeDistractorPoses.Count, StringComparer.Ordinal);
            foreach (KeyValuePair<string, float[]> entry in activeDistractorPoses)
                result[entry.Key] = (float[])entry.Value.Clone();
            return result;
        }

        void ApplyTabletopDistractors()
        {
            activeDistractorPoses.Clear();
            if (!TabletopDistractorsEnabled)
            {
                foreach (GameObject item in tabletopDistractors.Values)
                    if (item != null) item.SetActive(false);
                return;
            }

            UpstreamTestScene.Configuration settings;
            try
            {
                settings = UpstreamTestScene.Settings;
            }
            catch (InvalidOperationException)
            {
                return;
            }

            TabletopDistractorPlanner.TableSurface[] tables =
                TabletopDistractorPlanner.BuildElderCareTables(settings.tables, settings.support_raise_m);
            if (tables.Length == 0)
                return;

            var targetFootprints = new List<TabletopDistractorPlanner.Footprint2D>(targets.Count);
            for (int i = 0; i < targets.Count; i++)
            {
                TargetSnapshot snapshot = targets[i];
                if (snapshot.Target == null)
                    continue;
                Bounds bounds = TargetBounds(snapshot.Target);
                targetFootprints.Add(new TabletopDistractorPlanner.Footprint2D(
                    bounds.center.x,
                    bounds.center.z,
                    Mathf.Max(0.02f, bounds.extents.x),
                    Mathf.Max(0.02f, bounds.extents.z)));
            }

            List<TabletopDistractorPlanner.DistractorPlacement> placements =
                TabletopDistractorPlanner.Plan(
                    tables,
                    TabletopDistractorPlanner.DefaultElderCareSpecs(),
                    targetFootprints,
                    Seed);

            if (tabletopDistractorRoot == null)
                tabletopDistractorRoot = new GameObject("TabletopDistractors");

            var placedIds = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < placements.Count; i++)
            {
                TabletopDistractorPlanner.DistractorPlacement placement = placements[i];
                GameObject item = GetOrCreateDistractorObject(placement.Spec);
                placedIds.Add(placement.Spec.Id);
                Quaternion rotation = Quaternion.Euler(0f, placement.YawDegrees, 0f);
                item.SetActive(true);
                item.transform.SetPositionAndRotation(placement.PositionUnity, rotation);
                Rigidbody body = item.GetComponent<Rigidbody>();
                if (body != null)
                {
                    body.position = placement.PositionUnity;
                    body.rotation = rotation;
                    body.velocity = Vector3.zero;
                    body.angularVelocity = Vector3.zero;
                    body.Sleep();
                }
                activeDistractorPoses[placement.Spec.Id] = new[]
                {
                    placement.PositionUnity.x,
                    placement.PositionUnity.y,
                    placement.PositionUnity.z,
                    placement.YawDegrees
                };
            }

            foreach (KeyValuePair<string, GameObject> entry in tabletopDistractors)
            {
                if (!placedIds.Contains(entry.Key) && entry.Value != null)
                    entry.Value.SetActive(false);
            }

            Debug.Log(
                $"[TabletopDistractors] seed={Seed} placed={placements.Count} distractors.",
                this);
        }

        GameObject GetOrCreateDistractorObject(TabletopDistractorPlanner.DistractorSpec spec)
        {
            if (tabletopDistractors.TryGetValue(spec.Id, out GameObject existing) && existing != null)
                return existing;

            PrimitiveType primitive = spec.Shape == TabletopDistractorPlanner.ShapeKind.Cylinder
                ? PrimitiveType.Cylinder
                : PrimitiveType.Cube;
            GameObject item = GameObject.CreatePrimitive(primitive);
            item.name = spec.Id;
            item.isStatic = false;
            item.transform.SetParent(tabletopDistractorRoot.transform, false);
            item.transform.localScale = spec.Shape == TabletopDistractorPlanner.ShapeKind.Cylinder
                ? new Vector3(spec.SizeMeters.x, spec.SizeMeters.y * 0.5f, spec.SizeMeters.z)
                : spec.SizeMeters;

            Renderer renderer = item.GetComponent<Renderer>();
            if (renderer != null)
            {
                var block = new MaterialPropertyBlock();
                renderer.GetPropertyBlock(block);
                block.SetColor("_Color", spec.Color);
                block.SetColor("_BaseColor", spec.Color);
                renderer.SetPropertyBlock(block);
            }

            Rigidbody body = item.AddComponent<Rigidbody>();
            body.mass = spec.MassKg;
            body.drag = 0.5f;
            body.angularDrag = 0.8f;
            body.useGravity = true;
            body.isKinematic = false;
            body.collisionDetectionMode = CollisionDetectionMode.Continuous;

            tabletopDistractors[spec.Id] = item;
            return item;
        }

        public void Fail(string reason)
        {
            if (State == RuntimeState.Failed || DeliveryCompleted)
                return;
            completedElapsedSeconds = ElapsedSeconds();
            scorer?.Stop();
            State = RuntimeState.Failed;
            Detail = reason;
            ClearExternalCommands();
            PublishState();
        }

        public void EmergencyStop(string reason)
        {
            RequiresPassiveStop = true;
            Fail(reason);
        }

        public void RecordGripperEnvironmentContact(string reason)
        {
            if (State != RuntimeState.Running)
                return;
            gripperEnvironmentContactCount++;
            // The failure revokes every task command immediately. Keep the
            // independent leg balance controller available for an upright
            // robot; damping all legs here creates a second, avoidable fall.
            Fail(reason);
        }

        public void RecordJudgeViolation(string ruleId, string detail)
        {
            if (State != RuntimeState.Running)
                return;
            if (scorer != null && scorer.Record(ruleId, "unity", detail))
            {
                Debug.LogWarning($"[CompetitionJudge] {detail}", this);
                PublishState();
            }
        }

        void SetTimePaused(bool paused)
        {
            if (paused)
            {
                previousTimeScale = Mathf.Max(0.01f, Time.timeScale);
                Time.timeScale = 0f;
            }
            else if (Time.timeScale == 0f)
            {
                Time.timeScale = previousTimeScale;
            }
        }

        float ElapsedSeconds()
        {
            if (State != RuntimeState.Running && State != RuntimeState.Paused)
                return completedElapsedSeconds;
            float end = State == RuntimeState.Paused ? pausedAt : Time.realtimeSinceStartup;
            return Mathf.Max(0f, end - episodeStartedAt);
        }

        Vector3 DeliveryPoint()
        {
            Collider collider = deliveryCenter.GetComponentInChildren<Collider>(true);
            return collider != null ? collider.bounds.center : deliveryCenter.position;
        }

        void EnsureDeliverySupportThickness()
        {
            if (deliveryCenter == null)
                return;
            foreach (BoxCollider support in
                deliveryCenter.GetComponentsInChildren<BoxCollider>(true))
            {
                if (support == null || support.isTrigger ||
                    Vector3.Dot(support.transform.up, Vector3.up) < 0.95f)
                    continue;
                float worldHeight = support.bounds.size.y;
                float scaleY = Mathf.Abs(support.transform.lossyScale.y);
                if (worldHeight >= minimumDeliverySupportThickness || scaleY < 0.0001f)
                    continue;
                float localIncrease =
                    (minimumDeliverySupportThickness - worldHeight) / scaleY;
                Vector3 size = support.size;
                Vector3 center = support.center;
                size.y += localIncrease;
                center.y -= localIncrease * 0.5f;
                support.size = size;
                support.center = center;
                Debug.Log($"Thickened delivery support {support.name} to " +
                    $"{support.bounds.size.y:0.000} m without moving its top surface.", this);
            }
        }

        bool IsSupportedByDelivery(ElderCareTargetItem target)
        {
            if (target == null || deliveryCenter == null)
                return false;
            Renderer[] renderers = target.GetComponentsInChildren<Renderer>();
            bool hasVisibleBounds = false;
            Bounds visibleBounds = default;
            foreach (Renderer renderer in renderers)
            {
                // A static-batched target can leave its visible mesh behind
                // while its Rigidbody reaches the tray. Never award that state.
                if (renderer.isPartOfStaticBatch)
                    return false;
                if (!renderer.enabled || !renderer.gameObject.activeInHierarchy)
                    continue;
                if (!hasVisibleBounds)
                    visibleBounds = renderer.bounds;
                else
                    visibleBounds.Encapsulate(renderer.bounds);
                hasVisibleBounds = true;
            }
            if (!hasVisibleBounds)
                return false;
            foreach (Collider support in deliveryCenter.GetComponentsInChildren<Collider>(true))
            {
                if (support == null || !support.enabled || support.isTrigger ||
                    !target.HasSupportContact(support))
                    continue;
                Bounds surface = support.bounds;
                Vector3 center = visibleBounds.center;
                bool centerOverSurface = center.x >= surface.min.x && center.x <= surface.max.x &&
                    center.z >= surface.min.z && center.z <= surface.max.z;
                float gap = visibleBounds.min.y - surface.max.y;
                if (centerOverSurface && Mathf.Abs(gap) <= 0.015f)
                    return true;
            }
            return false;
        }

        void DisableManualGripperInput()
        {
            OmniHandGripperController hand = FindFirstObjectByType<OmniHandGripperController>();
            if (hand != null)
                hand.enableManualTest = false;
        }

        static Bounds TargetBounds(ElderCareTargetItem target)
        {
            Collider[] colliders = target.GetComponentsInChildren<Collider>(true);
            if (colliders.Length == 0)
                return new Bounds(target.transform.position, Vector3.zero);
            Bounds bounds = colliders[0].bounds;
            for (int i = 1; i < colliders.Length; i++)
                bounds.Encapsulate(colliders[i].bounds);
            return bounds;
        }

        static string EscapeJson(string value)
        {
            return string.IsNullOrEmpty(value)
                ? string.Empty
                : value.Replace("\\", "\\\\").Replace("\"", "\\\"");
        }
    }
}
