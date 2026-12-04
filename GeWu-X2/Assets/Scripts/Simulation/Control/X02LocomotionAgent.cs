using UnityEngine;
using UnityEngine.Scripting.APIUpdating;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using Random = UnityEngine.Random;
using System.Collections.Generic;
using System;

[MovedFrom(true, "", "Assembly-CSharp", "X02newAgent")]
public class X02LocomotionAgent : Agent
{
    // Mode control suspends joint writes without disabling/re-enabling Agent,
    // which could invoke an episode reset and teleport the articulation.
    public bool MotionPolicyEnabled { get; set; } = true;
    public bool UsesPolicyActions => MotionPolicyEnabled &&
        !(stationaryHold && competitionMode && !train && !fixbody);
    int gaitPhaseStep = 0;
    int episodeStepCount = 0;

    public bool fixbody = false;
    public bool train;
    public bool keyboard = false;
    [Tooltip("Competition runtime keeps a fall latched until the reset service starts a new episode.")]
    public bool competitionMode = false;
    float leftLegLift = 0;
    float rightLegLift = 0;
    float[] filteredPolicyActions = new float[12] { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    float[] legTargetDegrees = new float[12] { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    readonly float[] stableStanceTargets = new float[12];
    int halfCycleSteps = 50;
    int halfCyclePhaseStep = 0;
    
    Transform body;
    public int ActionNum;

    List<float> initialJointPositions = new List<float>();
    List<float> initialJointVelocities = new List<float>();
    readonly List<float> topologyProbePositions = new List<float>();
    readonly List<float> topologyProbeVelocities = new List<float>();
    List<Transform> bodypart = new List<Transform>();
    Vector3 initialRootPosition;
    Quaternion initialRootRotation;
    ArticulationBody[] articulationBodies = new ArticulationBody[40];
    ArticulationBody[] legJoints = new ArticulationBody[20];
    ArticulationBody[] arms = new ArticulationBody[10];
    GameObject robot;

    float[] policyActionScaleDegrees = new float[12] { 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30 };
    public float vr = 0;
    public float wr = 0;
    public float vd = 0;

    [Header("Locomotion transition")]
    [Min(0.05f)] public float gaitStartBlendSeconds = 0.30f;
    [Min(0.05f)] public float gaitStopBlendSeconds = 0.80f;
    [Min(0f)] public float standCommandDeadband = 0.01f;
    [Min(1f)] public float standingJointBlendDegreesPerSecond = 120f;
    [Tooltip("Physical joint damping used only while parked with a free base.")]
    [Min(0f)] public float standingJointDamping = 80f;
    [Tooltip("Physics integration step while parked; policy timing remains at 100 Hz.")]
    [Range(0.0025f, 0.01f)] public float parkingPhysicsStepSeconds = 0.005f;
    [Tooltip("Physics integration step; policy inference and gait phase remain at 100 Hz.")]
    [Range(0.0025f, 0.01f)] public float walkingPhysicsStepSeconds = 0.005f;
    [Min(0.05f)] public float parkingJointBlendSeconds = 0.60f;
    [Min(0.05f)] public float parkingExitBlendSeconds = 0.30f;
    [Range(0f, 40f)] public float parkingKneeBendDegrees = 32f;
    readonly float[] parkingStartTargets = new float[12];
    readonly float[] parkingExitTargets = new float[12];
    readonly float[] parkingExitStiffness = new float[12];
    readonly float[] parkingExitDamping = new float[12];
    float parkingExitBlendElapsed = float.PositiveInfinity;
    float parkingJointBlendElapsed = float.PositiveInfinity;
    bool parkedAfterNavigation;
    float gaitAmplitude;
    bool stationaryHold;
    bool stationaryStopRequested;
    [Tooltip("Diagnostic stationary root lock; disable for physical free-base standing.")]
    public bool freezeStationaryRoot = true;
    public Vector3 StandingCenterOfMass { get; private set; }
    public Vector3 StandingSupportCenter { get; private set; }
    public Vector2 StandingAnkleTorque { get; private set; }
    public float StandingMass { get; private set; }
    float nextRuntimeGaitTelemetryTime;
    bool automaticReverseHeld;
    float automaticReverseTarget = 0.4f;
    bool competitionFaultLatched;
    float competitionResetGraceUntil;

    [Header("Navigation stability")]
    [Tooltip("Keep the competition base fixed while animating a restrained walking cycle on the leg joints.")]
    public bool stableVisualGait = false;
    [Tooltip("Apply the same inference-time pelvis stabilization used by unity-nav2.")]
    public bool enableNavigationUprightAssist = true;
    [Range(0f, 30f)] public float uprightAssistStartAngle = 8f;
    [Min(0f)] public float uprightAssistStrength = 18f;
    [Min(0f)] public float uprightAssistDamping = 4f;
    [Range(20f, 80f)] public float navigationFallAngle = 38f;
    [Min(0f)] public float recoveryCommandHoldSeconds = 1f;
    [Min(0)] public int maximumCompetitionRecoveries = 3;
    public bool IsRecovering { get; private set; }
    bool recoverAtCurrentPose;
    Vector3 recoveryPosition;
    Quaternion recoveryRotation;
    float recoveryHoldRemaining;
    int competitionRecoveryCount;

    public bool CompetitionFaultLatched => competitionFaultLatched;
    public event Action<string> CompetitionFaulted;

    public float CurrentGaitAmplitude => gaitAmplitude;
    public Vector3 StandingResetPosition => initialRootPosition;
    public Quaternion StandingResetRotation => initialRootRotation;
    public int CurrentGaitPhase => gaitPhaseStep;
    public int CurrentGaitCycleSteps => 2 * halfCycleSteps;
    public bool IsPolicyControlStep => !competitionMode || train || fixbody || stationaryHold ||
        IsPolicyTick(Time.fixedTimeAsDouble, Time.fixedDeltaTime);

    internal static bool IsPolicyTick(double physicsTime, float physicsStep)
    {
        int steps = Mathf.Max(1, Mathf.RoundToInt(0.01f / physicsStep));
        return (long)Math.Round(physicsTime / physicsStep) % steps == 0;
    }

    [Header("Domain Randomization")]
    public bool randomizeFriction = true;
    public Vector2 frictionRange = new Vector2(0.1f, 1.25f);
    public bool randomizeBaseMass = true;
    public Vector2 baseMassDeltaRange = new Vector2(-1f, 3f);
    public bool pushRobots = true;
    public float pushIntervalSeconds = 5f;
    public float maxPushVelocity = 1.5f;

    Collider[] colliders;
    float baseMass;
    float pushTimer;
    [Header("Observation Noise")]
    public bool addNoise = true;
    public float gravityNoise = 0.05f;
    public float angularVelNoise = 0.05f;
    public float jointPosNoise = 0.01f;
    public float jointVelNoise = 0.075f;

    public override void Initialize()
    {
        articulationBodies = this.GetComponentsInChildren<ArticulationBody>();
        ActionNum = 0;
        int armJointCount = 0;
        for (int k = 0; k < articulationBodies.Length; k++)
        {
            if(articulationBodies[k].jointType.ToString() == "RevoluteJoint")
            {
                string jointName = articulationBodies[k].gameObject.name.ToLower();
                if (jointName.Contains("hip") || jointName.Contains("knee") || jointName.Contains("ankle"))
                {
                    legJoints[ActionNum] = articulationBodies[k];
                    ActionNum++;
                }
            }
            if(articulationBodies[k].jointType.ToString() == "RevoluteJoint")
            {
                string jointName = articulationBodies[k].gameObject.name.ToLower();
                if (jointName.Contains("shoulder") || jointName.Contains("elbow") || jointName.Contains("wrist"))
                {
                    //arms[armJointCount] = articulationBodies[k];
                    armJointCount++;
                }
            }
        }
        ActionNum = 12;
        for (int i = 0; i < ActionNum; i++)
        {
            ArticulationReducedSpace position = legJoints[i] != null
                ? legJoints[i].jointPosition : default;
            stableStanceTargets[i] = position.dofCount > 0
                ? position[0] * Mathf.Rad2Deg : 0f;
        }
        if (competitionMode)
        {
            string[] jointNames = new string[ActionNum];
            for (int i = 0; i < ActionNum; i++)
                jointNames[i] = $"{legJoints[i].name}={stableStanceTargets[i]:F1}";
            Debug.Log($"[X02StableGait] Initial leg pose: {string.Join(", ", jointNames)}", this);
        }
        body = articulationBodies[0].GetComponent<Transform>();
        initialRootPosition = body.position;
        initialRootRotation = body.rotation;
        baseMass = articulationBodies[0].mass;
        colliders = GetComponentsInChildren<Collider>();
        articulationBodies[0].GetJointPositions(initialJointPositions);
        articulationBodies[0].GetJointVelocities(initialJointVelocities);

    }

    private bool isClone = false;
    void Start()
    {
        // Match the standalone policy's 100 Hz control and 0.6-second gait cycle.
        Time.fixedDeltaTime = competitionMode && !train && !fixbody
            ? walkingPhysicsStepSeconds : 0.01f;
        int robotCount=1;
        if(train)robotCount=32;//2048;//512;
        if (!isClone)
        {
            for (int i = 1; i < robotCount; i++)
            {
                GameObject clone = Instantiate(gameObject);
                clone.name = $"{name}_Clone_{i}";
                clone.GetComponent<X02LocomotionAgent>().isClone = true;
            }
        }
    }
    void ChangeLayerRecursively(GameObject obj, int targetLayer)
    {
        obj.layer = targetLayer;
        foreach (Transform child in obj.transform)ChangeLayerRecursively(child.gameObject, targetLayer);
    }

    public override void OnEpisodeBegin()
    {
        parkedAfterNavigation = false;
        competitionFaultLatched = false;
        automaticReverseHeld = false;
        SetStationaryHold(competitionMode && !train);
        gaitPhaseStep = 0;
        episodeStepCount = 0;
        for (int i = 0; i< 12; i++) filteredPolicyActions[i] = 0;
        
        bool recoveringInPlace = recoverAtCurrentPose && competitionMode && !train;
        Quaternion randRot = recoveringInPlace ? recoveryRotation : initialRootRotation;
        //if(train)randRot = initialRootRotation * Quaternion.Euler(0, Random.Range(-180f,180f), 0);
        float px=0;
        float pz=0;
        if(train)
        {
            //px = Random.Range(-2f,2f);
            //pz = Random.Range(-2f,2f);
        }
        
        Vector3 randPos = recoveringInPlace
            ? recoveryPosition
            : new Vector3(initialRootPosition[0]+px, initialRootPosition[1], initialRootPosition[2]+pz);
        if (fixbody) articulationBodies[0].immovable = true;
        if (!fixbody || stableVisualGait)
        {
            articulationBodies[0].TeleportRoot(randPos, randRot);
            articulationBodies[0].velocity = Vector3.zero;
            articulationBodies[0].angularVelocity = Vector3.zero;
            EnsureArticulationResetCacheMatchesTopology();
            articulationBodies[0].SetJointPositions(initialJointPositions);
            articulationBodies[0].SetJointVelocities(initialJointVelocities);
        }

        vr=0;
        vd=0;
        wr=0;
        if(train && Random.Range(0,3)==0)
        {
            int a = Random.Range(0,2);
            vr = Random.Range(0.5f,1.2f)*a + Random.Range(-1.0f,-0.4f)*(1-a);
            //vr = 1;//Random.Range(0.6f,1.5f);
        }
        else if(train && Random.Range(0,3)==0) vd = Random.Range(0.3f,0.6f)*(Random.Range(0,2)*2-1);
        else if(train && Random.Range(0,2)==0) wr = Random.Range(0.6f,1.2f)*(Random.Range(0,2)*2-1);
 
        if(keyboard)
        {
            vr=0;
            vd=0;
            wr=0;
        }
        // The original X02new stand branch uses zero gait amplitude when all
        // motion commands are zero. Start an idle runtime episode in that same
        // standing state; training episodes with a sampled command start in gait.
        gaitAmplitude = MotionCommandMagnitude() <= standCommandDeadband ? 0f : 40f;

        // Domain randomization belongs to training only. Applying it in the
        // live task changes traction and base inertia after every fall/reset.
        if(train && randomizeFriction) RandomizeFriction();
        if(train && randomizeBaseMass) RandomizeBaseMass();
        pushTimer = 0f;
        recoverAtCurrentPose = false;
        IsRecovering = recoveringInPlace;
        recoveryHoldRemaining = recoveringInPlace ? recoveryCommandHoldSeconds : 0f;
    }

    void EnsureArticulationResetCacheMatchesTopology()
    {
        topologyProbePositions.Clear();
        topologyProbeVelocities.Clear();
        articulationBodies[0].GetJointPositions(topologyProbePositions);
        articulationBodies[0].GetJointVelocities(topologyProbeVelocities);

        if (initialJointPositions.Count == topologyProbePositions.Count &&
            initialJointVelocities.Count == topologyProbeVelocities.Count)
            return;

        int previousPositionCount = initialJointPositions.Count;
        int previousVelocityCount = initialJointVelocities.Count;
        initialJointPositions.Clear();
        initialJointVelocities.Clear();
        initialJointPositions.AddRange(topologyProbePositions);
        initialJointVelocities.AddRange(topologyProbeVelocities);
        Debug.LogWarning(
            $"[X02Agent] Articulation topology changed after initialization; " +
            $"reset cache refreshed from position/velocity " +
            $"{previousPositionCount}/{previousVelocityCount} to {initialJointPositions.Count}/{initialJointVelocities.Count}.",
            this);
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        //sensor.AddObservation(ApplyVectorNoise(body.InverseTransformDirection(Vector3.down), gravityNoise));
        sensor.AddObservation(NormalizeAngleDegrees(body.eulerAngles[0])*3.14f/180f);
        sensor.AddObservation(NormalizeAngleDegrees(body.eulerAngles[2])*3.14f/180f);
        sensor.AddObservation(ApplyVectorNoise(body.InverseTransformDirection(articulationBodies[0].angularVelocity), angularVelNoise));
        sensor.AddObservation(body.InverseTransformDirection(articulationBodies[0].velocity));
        for (int i = 0; i < ActionNum; i++)
        {
            ArticulationReducedSpace position = legJoints[i] != null
                ? legJoints[i].jointPosition
                : default;
            ArticulationReducedSpace velocity = legJoints[i] != null
                ? legJoints[i].jointVelocity
                : default;
            sensor.AddObservation(position.dofCount > 0
                ? ApplyNoise(position[0], jointPosNoise)
                : 0f);
            sensor.AddObservation(velocity.dofCount > 0
                ? ApplyNoise(velocity[0], jointVelNoise)
                : 0f);
        }
        sensor.AddObservation(vr);
        sensor.AddObservation(vd);
        sensor.AddObservation(wr);
        sensor.AddObservation(Mathf.Sin(3.14f * 1 * gaitPhaseStep / halfCycleSteps));
        sensor.AddObservation(Mathf.Cos(3.14f * 1 * gaitPhaseStep / halfCycleSteps));
    }
    float NormalizeAngleDegrees(float angle)
    {
        angle = angle % 360f;
        if (angle > 180f)angle -= 360f;
        else if (angle < -180f)angle += 360f;
        return angle;
    }
    public override void OnActionReceived(ActionBuffers actionBuffers)
    {
        if (!MotionPolicyEnabled || !IsPolicyControlStep)
            return;
        if (stationaryHold && competitionMode && !train && !fixbody)
        {
            if (freezeStationaryRoot)
                ApplyStationaryHold();
            return;
        }

        if (competitionMode && fixbody && stableVisualGait)
        {
            ApplyStableVisualGait();
            return;
        }

        for (int i = 0; i < 12; i++) legTargetDegrees[i] = 0;
        var continuousActions = actionBuffers.ContinuousActions;
        var kk = 0.9f;
        policyActionScaleDegrees = new float[12] { 40, 30, 10, 40, 40, 30,   40, 30, 10, 40, 40, 30};
        
        for (int i = 0; i < ActionNum; i++)
        {
            filteredPolicyActions[i] = filteredPolicyActions[i] * kk + (1 - kk) * continuousActions[i];
            legTargetDegrees[i] = policyActionScaleDegrees[i] * filteredPolicyActions[i];
        }
        

        int[] idx = new int[6] { -1, -4, -5, -7, -10, -11 };
        halfCycleSteps = 30;
        float d0 = 10;
        float dh = gaitAmplitude;
        if(train && episodeStepCount>halfCycleSteps*25)
        {
            vr=0;
            vd=0;
            wr=0;
        }
        
        legTargetDegrees[Mathf.Abs(idx[0]) - 1] += (dh * leftLegLift + d0) * Mathf.Sign(idx[0]);
        legTargetDegrees[Mathf.Abs(idx[1]) - 1] -= 2 * (dh * leftLegLift + d0) * Mathf.Sign(idx[1]);
        legTargetDegrees[Mathf.Abs(idx[2]) - 1] += (dh * leftLegLift + d0) * Mathf.Sign(idx[2]);
        legTargetDegrees[Mathf.Abs(idx[3]) - 1] += (dh * rightLegLift + d0) * Mathf.Sign(idx[3]);
        legTargetDegrees[Mathf.Abs(idx[4]) - 1] -= 2 * (dh * rightLegLift + d0) * Mathf.Sign(idx[4]);
        legTargetDegrees[Mathf.Abs(idx[5]) - 1] += (dh * rightLegLift + d0) * Mathf.Sign(idx[5]);

        //legTargetDegrees[1] = Mathf.Clamp(legTargetDegrees[1], -200f, 0f);
        //legTargetDegrees[7] = Mathf.Clamp(legTargetDegrees[7], 0f, 200f);
        // Keep the standalone scaffold and policy residual unchanged during gait.
        // The competition stationary-hold branch above owns the stopped posture.
        parkingExitBlendElapsed += 0.01f;
        for (int i = 0; i < ActionNum; i++)
        {
            SetJointTargetDegrees(legJoints[i], legTargetDegrees[i]);
            if (competitionMode && !train && !fixbody &&
                parkingExitBlendElapsed < parkingExitBlendSeconds)
            {
                float blend = Mathf.SmoothStep(0f, 1f,
                    parkingExitBlendElapsed / Mathf.Max(0.05f, parkingExitBlendSeconds));
                ArticulationDrive drive = legJoints[i].xDrive;
                drive.target = Mathf.Lerp(parkingExitTargets[i], drive.target, blend);
                drive.stiffness = Mathf.Lerp(parkingExitStiffness[i], 200f, blend);
                drive.damping = Mathf.Lerp(parkingExitDamping[i], 10f, blend);
                legJoints[i].xDrive = drive;
            }
        }

        //float[] uarm = new float[10] { Mathf.Clamp(vr,0,3)*20*Mathf.Sin(3.14f * 1 * gaitPhaseStep / halfCycleSteps), -10, 0, 80, 0,      -Mathf.Clamp(vr,0,3)*20*Mathf.Sin(3.14f * 1 * gaitPhaseStep / halfCycleSteps), 10, 0, 80, 0 };
        //for (int i = 0; i < 10; i++) SetJointTargetDegrees(arms[i], uarm[i]);
    }
    void SetJointTargetDegrees(ArticulationBody joint, float x)
    {
        var drive = joint.xDrive;
        drive.stiffness = 200f;
        drive.damping = 10f;
        //drive.forceLimit = 300f;
        drive.target = x;
        joint.xDrive = drive;
    }
    public override void Heuristic(in ActionBuffers actionsOut)
    {
        
    }

    // The ROS command watchdog uses this phase boundary to settle the gait.
    public bool IsGaitSupportPhase(int toleranceSteps = 1)
    {
        int halfCycle = Mathf.Max(1, halfCycleSteps);
        int cycle = halfCycle * 2;
        int phase = ((gaitPhaseStep % cycle) + cycle) % cycle;
        int tolerance = Mathf.Clamp(toleranceSteps, 0, Mathf.Max(1, halfCycle / 4));
        return phase <= tolerance ||
               Mathf.Abs(phase - halfCycle) <= tolerance ||
               phase >= cycle - tolerance;
    }

    public bool SettleGaitAtSupportPhase(int toleranceSteps = 1)
    {
        if (!IsGaitSupportPhase(toleranceSteps))
            return false;

        // A phase boundary is not a physical stop. Keep the original policy
        // balancing at zero command while the step amplitude and momentum
        // decay; taking its joint control away sooner can topple the robot.
        if (competitionMode && !train && !fixbody && !freezeStationaryRoot &&
            !stationaryHold)
        {
            ArticulationBody root = articulationBodies[0];
            if (root == null || !CanEnterPhysicalParking(gaitAmplitude,
                    Vector3.ProjectOnPlane(root.velocity, Vector3.up).magnitude,
                    root.angularVelocity.magnitude, Vector3.Angle(body.up, Vector3.up)))
                return false;
        }

        vr = 0f;
        vd = 0f;
        wr = 0f;
        SetStationaryHold(competitionMode && !train);
        for (int i = 0; i < ActionNum; i++)
        {
            ArticulationBody joint = legJoints[i];
            parkingStartTargets[i] = joint != null && joint.dofCount > 0
                ? joint.jointPosition[0] * Mathf.Rad2Deg : stableStanceTargets[i];
        }
        parkingJointBlendElapsed = 0f;
        parkedAfterNavigation = true;
        return true;
    }

    internal static bool CanEnterPhysicalParking(
        float amplitude, float speed, float angularSpeed, float tilt)
    {
        return amplitude <= 1f && speed <= 0.06f && angularSpeed <= 0.15f && tilt <= 3f;
    }

    public void SetLocomotionCommand(float forward, float lateral, float yaw)
    {
        vr = forward;
        vd = lateral;
        wr = yaw;
        if (MotionCommandMagnitude() > standCommandDeadband)
        {
            stationaryStopRequested = false;
            SetStationaryHold(false);
        }
    }

    // A terminal task can disable the velocity subscriber. Finish braking here
    // so zero-command policy balancing continues without accepting new motion.
    public void RequestStationaryStop()
    {
        vr = vd = wr = 0f;
        if (stationaryHold || competitionFaultLatched) return;
        stationaryStopRequested = true;
    }

    public void HoldStationary()
    {
        stationaryStopRequested = false;
        vr = 0f;
        vd = 0f;
        wr = 0f;
        SetStationaryHold(competitionMode && !train);
    }

    public bool IsGaitSettled(float maximumAmplitude = 1f)
    {
        return MotionCommandMagnitude() <= standCommandDeadband &&
               gaitAmplitude <= Mathf.Max(0f, maximumAmplitude);
    }

    public void SetAutomaticReverseHeld(bool held, float targetMagnitude = 0.4f)
    {
        automaticReverseHeld = held;
        automaticReverseTarget = Mathf.Clamp(targetMagnitude, 0.4f, 1f);
    }

    void FixedUpdate()
    {
        if (!MotionPolicyEnabled)
            return;
        if (competitionFaultLatched)
        {
            vr = 0f;
            vd = 0f;
            wr = 0f;
            return;
        }

        if (stationaryStopRequested && SettleGaitAtSupportPhase(1))
            stationaryStopRequested = false;

        if (IsRecovering)
        {
            vr = 0f;
            vd = 0f;
            wr = 0f;
            recoveryHoldRemaining -= Time.fixedDeltaTime;
            if (recoveryHoldRemaining <= 0f)
                IsRecovering = false;
        }

        if (competitionMode && fixbody && stableVisualGait)
        {
            UpdateGaitAmplitude();
            AdvanceGaitPhase();
            ApplyStableVisualGait();
            episodeStepCount++;
            return;
        }

        ApplyNavigationUprightAssist();
        bool stationaryHoldActive =
            stationaryHold && competitionMode && !train && !fixbody;
        if (stationaryHoldActive)
        {
            if (!freezeStationaryRoot)
                ApplyFreeBaseStandingHold();
            gaitAmplitude = Mathf.MoveTowards(
                gaitAmplitude, 0f,
                40f / Mathf.Max(0.05f, gaitStopBlendSeconds) * Time.fixedDeltaTime);
        }
        else
        {
            UpdateGaitAmplitude();
            AdvanceGaitPhase();
        }

        episodeStepCount++;
        if (keyboard)
        {
            UpdateKeyboardStyleCommand(
                Input.GetKey(KeyCode.W),
                Input.GetKey(KeyCode.S),
                Input.GetKey(KeyCode.Q),
                Input.GetKey(KeyCode.E),
                Input.GetKey(KeyCode.A),
                Input.GetKey(KeyCode.D),
                1f);
        }
        else if (automaticReverseHeld)
            UpdateKeyboardStyleCommand(false, true, false, false, false, false,
                                       automaticReverseTarget);

        float uSumAbs = 0f;
        for (int i = 0; i < filteredPolicyActions.Length; i++) uSumAbs += Mathf.Abs(filteredPolicyActions[i]);
        var policyActionPenalty = -1f * uSumAbs;
        var vel = body.InverseTransformDirection(articulationBodies[0].velocity);
        var wel = body.InverseTransformDirection(articulationBodies[0].angularVelocity);
        LogRuntimeGaitTelemetry(vel, wel);
        var survivalReward = 1f;
        var pitchReward = -0.1f * Mathf.Abs(NormalizeAngleDegrees(body.eulerAngles[0]));
        var rollReward = -0.1f * Mathf.Abs(NormalizeAngleDegrees(body.eulerAngles[2]));
        var angularVelocityReward = 1 - 2*Mathf.Abs(wel[1] - wr);
        var linearVelocityReward = 1 - 2*Mathf.Abs(vel[2] - vr) - 2*Mathf.Abs(vel[0]-vd)- 1*Mathf.Abs(vel[1]);
        var reward = survivalReward + (pitchReward + rollReward) * 1 +  angularVelocityReward * 1 + linearVelocityReward + (vr==0 && vd==0 && wr==0 ? 1f : 0.1f)*policyActionPenalty;

        AddReward(reward);
        float fallAngle = competitionMode && !train ? navigationFallAngle : 30f;
        if (Mathf.Abs(NormalizeAngleDegrees(body.eulerAngles[0])) > fallAngle || Mathf.Abs(NormalizeAngleDegrees(body.eulerAngles[2])) > fallAngle)
        {
            if (competitionMode && !train &&
                Time.realtimeSinceStartup < competitionResetGraceUntil)
            {
                vr = 0f;
                vd = 0f;
                wr = 0f;
                return;
            }
            Vector3 localVelocity = body.InverseTransformDirection(articulationBodies[0].velocity);
            Debug.LogError(
                $"[X02LocomotionAgent] Episode reset: fall protection; " +
                $"pitch={NormalizeAngleDegrees(body.eulerAngles[0]):F1} deg, " +
                $"roll={NormalizeAngleDegrees(body.eulerAngles[2]):F1} deg, " +
                $"command=({vr:F3}, {vd:F3}, {wr:F3}), " +
                $"localVelocity=({localVelocity.x:F3}, {localVelocity.y:F3}, {localVelocity.z:F3}) m/s.",
                this);
            if (competitionMode && !train)
            {
                // A competition fall is terminal. Never teleport upright and
                // continue the same judged episode, even if an old scene still
                // serializes a nonzero maximumCompetitionRecoveries value.
                competitionFaultLatched = true;
                vr = 0f;
                vd = 0f;
                wr = 0f;
                CompetitionFaulted?.Invoke("机器人跌倒：触发姿态保护");
                return;
            }
            EndEpisode();
            return;
        }
        if(train && episodeStepCount>1000)
        {
            Debug.Log(
                $"[X02LocomotionAgent] Episode reset: training time limit; steps={episodeStepCount}.",
                this);
            EndEpisode();
        }

        // Never inject the training-time random velocity kick during runtime
        // navigation; it bypasses all navigation command limits.
        if(train && pushRobots) HandleRandomPush();
    }

    void AdvanceGaitPhase()
    {
        if (!IsPolicyControlStep)
            return;
        gaitPhaseStep++;
        if (gaitPhaseStep > 0 && gaitPhaseStep <= halfCycleSteps)
        {
            halfCyclePhaseStep = gaitPhaseStep;
            leftLegLift = (-Mathf.Cos(3.14f * 2 * halfCyclePhaseStep / halfCycleSteps) + 1f) / 2f;
            rightLegLift = 0;
        }
        if (gaitPhaseStep > halfCycleSteps && gaitPhaseStep <= 2 * halfCycleSteps)
        {
            halfCyclePhaseStep = gaitPhaseStep - halfCycleSteps;
            leftLegLift = 0;
            rightLegLift = (-Mathf.Cos(3.14f * 2 * halfCyclePhaseStep / halfCycleSteps) + 1f) / 2f;
        }
        if (gaitPhaseStep >= 2 * halfCycleSteps) gaitPhaseStep = 0;
    }

    void ApplyStableVisualGait()
    {
        float blend = Mathf.Clamp01(gaitAmplitude / 40f);
        float leftLift = leftLegLift * blend;
        float rightLift = rightLegLift * blend;
        float stride = Mathf.Sin(Mathf.PI * gaitPhaseStep / Mathf.Max(1, halfCycleSteps)) * blend;
        float commandScale = Mathf.Clamp01(MotionCommandMagnitude() / 0.2f);

        float[] offsets = new float[12]
        {
            -3f * leftLift, 0f, 3f * stride * commandScale,
            6f * leftLift, -3f * leftLift, 0f,
            -3f * rightLift, 0f, -3f * stride * commandScale,
            6f * rightLift, -3f * rightLift, 0f
        };
        for (int i = 0; i < ActionNum; i++)
            SetJointTargetDegrees(legJoints[i], stableStanceTargets[i] + offsets[i]);
    }

    void ApplyStationaryHold()
    {
        for (int i = 0; i < ActionNum; i++)
        {
            if (legJoints[i] == null)
                continue;
            ArticulationDrive drive = legJoints[i].xDrive;
            drive.stiffness = Mathf.Max(drive.stiffness, 160f);
            drive.damping = Mathf.Max(drive.damping, 12f);
            drive.target = Mathf.MoveTowards(
                drive.target, stableStanceTargets[i],
                standingJointBlendDegreesPerSecond * Time.fixedDeltaTime);
            legJoints[i].xDrive = drive;
        }
    }

    void ApplyFreeBaseStandingHold()
    {
        parkingJointBlendElapsed += Time.fixedDeltaTime;
        float parkingBlend = Mathf.SmoothStep(
            0f, 1f, parkingJointBlendElapsed / Mathf.Max(0.05f, parkingJointBlendSeconds));
        // All corrections act through physical leg joints and foot contact.
        // No root forces, torque assistance, locking or pose writes are used.
        float mass = 0f;
        Vector3 center = Vector3.zero;
        Vector3 velocity = Vector3.zero;
        Vector3 support = Vector3.zero;
        int feet = 0;
        foreach (ArticulationBody part in articulationBodies)
        {
            if (part == null) continue;
            mass += part.mass;
            center += part.worldCenterOfMass * part.mass;
            velocity += part.velocity * part.mass;
            if (!part.name.Contains("ankle_roll")) continue;
            bool found = false;
            Bounds bounds = default;
            foreach (Collider collider in part.GetComponentsInChildren<Collider>())
            {
                if (!collider.enabled || collider.isTrigger) continue;
                if (!found) bounds = collider.bounds;
                else bounds.Encapsulate(collider.bounds);
                found = true;
            }
            if (!found) continue;
            support += new Vector3(bounds.center.x, bounds.min.y, bounds.center.z);
            feet++;
        }
        if (mass <= 0f || feet != 2) return;
        center /= mass;
        velocity /= mass;
        support /= feet;
        StandingCenterOfMass = center;
        StandingSupportCenter = support;
        StandingMass = mass;
        float height = Mathf.Max(0.1f, center.y - support.y);
        Vector3 error = center - support;
        // Gravity compensation plus bounded inverted-pendulum position and
        // velocity feedback. Equal load split is appropriate to double support.
        Vector3 rootTorque = -0.5f * mass * Vector3.Cross(
            9.81f * error + height * (25f * error + 10f * velocity), Vector3.down);
        for (int i = 0; i < ActionNum; i++)
        {
            ArticulationBody joint = legJoints[i];
            if (joint == null || joint.dofCount == 0) continue;
            ArticulationDrive drive = joint.xDrive;
            drive.driveType = ArticulationDriveType.Force;
            drive.stiffness = 800f;
            drive.damping = standingJointDamping;
            bool anklePitch = joint.name.Contains("ankle_pitch");
            bool ankleRoll = joint.name.Contains("ankle_roll");
            drive.forceLimit = anklePitch ? 36f : ankleRoll ? 24f : 120f;
            float reference = stableStanceTargets[i];
            if (parkedAfterNavigation)
            {
                // Keep hip + knee + ankle pitch at zero through the shared
                // interpolation so both feet stay flat as the torso lowers.
                if (joint.name.Contains("knee")) reference += parkingKneeBendDegrees;
                else if (joint.name.Contains("hip_pitch") || joint.name.Contains("ankle_pitch"))
                    reference -= 0.5f * parkingKneeBendDegrees;
            }
            float target = Mathf.Lerp(parkingStartTargets[i], reference, parkingBlend);
            if (anklePitch || ankleRoll)
            {
                // A revolute drive applies torque to the child, and its
                // opposite to the parent. Use the actual imported anchor axis;
                // angular axes cannot use the FLU linear-vector sign rule.
                Vector3 axis = joint.transform.TransformDirection(joint.anchorRotation * Vector3.right);
                float torque = Mathf.Clamp(-Vector3.Dot(rootTorque, axis), -drive.forceLimit, drive.forceLimit);
                StandingAnkleTorque = anklePitch
                    ? new Vector2(torque, StandingAnkleTorque.y)
                    : new Vector2(StandingAnkleTorque.x, torque);
                // Retain restoring stiffness about the calibrated stance.
                // Re-basing on each measured angle removes that stiffness and
                // lets a loaded inverted pendulum settle into a forward lean.
                target += torque / drive.stiffness * Mathf.Rad2Deg;
            }
            drive.target = Mathf.Clamp(target, drive.lowerLimit, drive.upperLimit);
            joint.xDrive = drive;
        }
    }

    void SetStationaryHold(bool active)
    {
        if (active) stationaryStopRequested = false;
        if (stationaryHold && !active && competitionMode && !train && !fixbody)
        {
            for (int i = 0; i < ActionNum; i++)
            {
                ArticulationBody joint = legJoints[i];
                if (joint == null || joint.dofCount == 0) continue;
                parkingExitTargets[i] = joint.jointPosition[0] * Mathf.Rad2Deg;
                parkingExitStiffness[i] = joint.xDrive.stiffness;
                parkingExitDamping[i] = joint.xDrive.damping;
            }
            parkingExitBlendElapsed = 0f;
        }
        else if (active)
            parkingExitBlendElapsed = float.PositiveInfinity;
        parkingJointBlendElapsed = float.PositiveInfinity;
        stationaryHold = active;
        if (competitionMode && !train && !fixbody)
            Time.fixedDeltaTime = active ? parkingPhysicsStepSeconds : walkingPhysicsStepSeconds;
        if (!fixbody && articulationBodies[0] != null)
            articulationBodies[0].immovable = active && freezeStationaryRoot;
    }

    void ApplyNavigationUprightAssist()
    {
        if (train || !enableNavigationUprightAssist || fixbody || articulationBodies[0] == null)
            return;

        float tiltAngle = Vector3.Angle(body.up, Vector3.up);
        if (tiltAngle <= uprightAssistStartAngle)
            return;

        Vector3 correctionAxis = Vector3.Cross(body.up, Vector3.up);
        if (correctionAxis.sqrMagnitude < 1e-8f)
            return;

        float blend = Mathf.InverseLerp(
            uprightAssistStartAngle,
            Mathf.Max(uprightAssistStartAngle + 1f, navigationFallAngle),
            tiltAngle);
        Vector3 tiltAngularVelocity = articulationBodies[0].angularVelocity -
            Vector3.Project(articulationBodies[0].angularVelocity, Vector3.up);
        Vector3 assistAcceleration =
            correctionAxis.normalized * uprightAssistStrength * blend -
            tiltAngularVelocity * uprightAssistDamping * blend;
        articulationBodies[0].AddTorque(assistAcceleration, ForceMode.Acceleration);
    }

    void CaptureInPlaceRecoveryPose()
    {
        Vector3 flatForward = Vector3.ProjectOnPlane(body.forward, Vector3.up);
        if (flatForward.sqrMagnitude < 1e-6f)
            flatForward = Vector3.ProjectOnPlane(initialRootRotation * Vector3.forward, Vector3.up);
        recoveryPosition = new Vector3(body.position.x, initialRootPosition.y, body.position.z);
        recoveryRotation = Quaternion.LookRotation(flatForward.normalized, Vector3.up);
        recoverAtCurrentPose = true;
        vr = 0f;
        vd = 0f;
        wr = 0f;
    }

    public void ResetCompetitionEpisode()
    {
        competitionFaultLatched = false;
        competitionRecoveryCount = 0;
        recoverAtCurrentPose = false;
        IsRecovering = false;
        if (competitionMode && !train)
        {
            OnEpisodeBegin();
            for (int i = 0; i < ActionNum; i++)
            {
                ArticulationBody joint = legJoints[i];
                if (joint == null) continue;
                ArticulationDrive drive = joint.xDrive;
                drive.target = stableStanceTargets[i];
                drive.targetVelocity = 0f;
                joint.xDrive = drive;
                legTargetDegrees[i] = stableStanceTargets[i];
                if (joint.dofCount == 1)
                {
                    joint.jointPosition = new ArticulationReducedSpace(
                        stableStanceTargets[i] * Mathf.Deg2Rad);
                    joint.jointVelocity = new ArticulationReducedSpace(0f);
                    joint.jointForce = new ArticulationReducedSpace(0f);
                }
            }
            for (int i = 0; i < initialJointVelocities.Count; i++)
                initialJointVelocities[i] = 0f;
            articulationBodies[0].SetJointVelocities(initialJointVelocities);
            competitionResetGraceUntil = Time.realtimeSinceStartup + 1f;
            return;
        }
        EndEpisode();
    }

    void UpdateKeyboardStyleCommand(
        bool forwardHeld,
        bool reverseHeld,
        bool leftHeld,
        bool rightHeld,
        bool turnLeftHeld,
        bool turnRightHeld,
        float reverseMagnitude)
    {
        const float commandStep = 0.01f;
        if (vd == 0f && wr == 0f)
        {
            if (forwardHeld) vr = Mathf.MoveTowards(vr, 1.2f, commandStep);
            else if (reverseHeld) vr = Mathf.MoveTowards(
                vr, -Mathf.Clamp(reverseMagnitude, 0.4f, 1f), commandStep);
            else vr = Mathf.MoveTowards(vr, 0f, commandStep);
        }
        if (vr == 0f && wr == 0f)
        {
            if (leftHeld) vd = Mathf.MoveTowards(vd, -0.6f, commandStep / 2f);
            else if (rightHeld) vd = Mathf.MoveTowards(vd, 0.6f, commandStep / 2f);
            else vd = Mathf.MoveTowards(vd, 0f, commandStep);
        }
        if (vr == 0f && vd == 0f)
        {
            if (turnLeftHeld) wr = Mathf.MoveTowards(wr, -1.2f, 2f * commandStep);
            else if (turnRightHeld) wr = Mathf.MoveTowards(wr, 1.2f, 2f * commandStep);
            else wr = Mathf.MoveTowards(wr, 0f, commandStep);
        }
    }

    float MotionCommandMagnitude()
    {
        return Mathf.Max(Mathf.Abs(vr), Mathf.Abs(vd), Mathf.Abs(wr));
    }

    void UpdateGaitAmplitude()
    {
        bool wantsToStand = MotionCommandMagnitude() <= standCommandDeadband;
        float targetAmplitude = wantsToStand ? 0f : 40f;
        float blendSeconds = wantsToStand ? gaitStopBlendSeconds : gaitStartBlendSeconds;
        float blendRate = 40f / Mathf.Max(0.05f, blendSeconds);
        gaitAmplitude = Mathf.MoveTowards(
            gaitAmplitude,
            targetAmplitude,
            blendRate * Time.fixedDeltaTime);
    }

    void LogRuntimeGaitTelemetry(Vector3 localVelocity, Vector3 localAngularVelocity)
    {
        if (train || Time.time < nextRuntimeGaitTelemetryTime)
            return;
        if (MotionCommandMagnitude() <= standCommandDeadband &&
            localVelocity.magnitude <= 0.05f)
            return;

        nextRuntimeGaitTelemetryTime = Time.time + 0.25f;
        float actionSumSquares = 0f;
        float actionMaximum = 0f;
        for (int i = 0; i < ActionNum; i++)
        {
            actionSumSquares += filteredPolicyActions[i] * filteredPolicyActions[i];
            actionMaximum = Mathf.Max(actionMaximum, Mathf.Abs(filteredPolicyActions[i]));
        }
        float actionRms = Mathf.Sqrt(actionSumSquares / Mathf.Max(1, ActionNum));
        Debug.Log(
            $"[X02Gait] source={(keyboard ? "keyboard" : automaticReverseHeld ? "auto-S" : "external")}; " +
            $"command=({vr:F3}, {vd:F3}, {wr:F3}); " +
            $"phase={gaitPhaseStep}/{2 * halfCycleSteps}; amplitude={gaitAmplitude:F1}; " +
            $"localVelocity=({localVelocity.x:F3}, {localVelocity.y:F3}, {localVelocity.z:F3}); " +
            $"localAngularVelocity=({localAngularVelocity.x:F3}, {localAngularVelocity.y:F3}, {localAngularVelocity.z:F3}); " +
            $"tilt=({NormalizeAngleDegrees(body.eulerAngles[0]):F1}, {NormalizeAngleDegrees(body.eulerAngles[2]):F1}); " +
            $"policyActionRms={actionRms:F3}; policyActionMax={actionMaximum:F3}.",
            this);
    }

    void RandomizeFriction()
    {
        if (colliders == null || colliders.Length == 0) return;
        var minFriction = Mathf.Min(frictionRange.x, frictionRange.y);
        var maxFriction = Mathf.Max(frictionRange.x, frictionRange.y);
        var frictionValue = Random.Range(minFriction, maxFriction);
        foreach (var col in colliders)
        {
            if (col == null) continue;
            var mat = new PhysicMaterial
            {
                dynamicFriction = frictionValue,
                staticFriction = frictionValue,
                frictionCombine = PhysicMaterialCombine.Multiply
            };
            col.material = mat;
        }
    }

    void RandomizeBaseMass()
    {
        var minDelta = Mathf.Min(baseMassDeltaRange.x, baseMassDeltaRange.y);
        var maxDelta = Mathf.Max(baseMassDeltaRange.x, baseMassDeltaRange.y);
        var delta = Random.Range(minDelta, maxDelta);
        articulationBodies[0].mass = Mathf.Max(0.1f, baseMass + delta);
    }

    void HandleRandomPush()
    {
        if (pushIntervalSeconds <= 0f || maxPushVelocity <= 0f) return;
        pushTimer += Time.fixedDeltaTime;
        if (pushTimer < pushIntervalSeconds) return;
        pushTimer = 0f;
        var dir2D = Random.insideUnitCircle;
        if (dir2D == Vector2.zero) return;
        dir2D.Normalize();
        var magnitude = Random.Range(1f, maxPushVelocity);
        var pushVelocity = new Vector3(dir2D.x, 0f, dir2D.y) * magnitude;
        articulationBodies[0].AddForce(pushVelocity, ForceMode.VelocityChange);
    }

    Vector3 ApplyVectorNoise(Vector3 value, float magnitude)
    {
        if (!addNoise || magnitude <= 0f) return value;
        return new Vector3(
            ApplyNoise(value.x, magnitude),
            ApplyNoise(value.y, magnitude),
            ApplyNoise(value.z, magnitude));
    }

    float ApplyNoise(float value, float magnitude)
    {
        if (!addNoise || magnitude <= 0f) return value;
        return value + Random.Range(-magnitude, magnitude);
    }

}
