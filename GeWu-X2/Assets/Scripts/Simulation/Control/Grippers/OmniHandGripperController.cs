using System;
using System.Collections.Generic;
using UnityEngine;
using NavigationSimulation;

/// <summary>
/// Treats each five-finger OmniHand as one logical two-jaw gripper:
/// the thumb is one jaw and the other four fingers form the opposing jaw.
/// All physical finger ArticulationBody drives are still commanded explicitly.
/// </summary>
public sealed class OmniHandGripperController : MonoBehaviour
{
    [Serializable]
    public sealed class HandJoints
    {
        [HideInInspector] public string prefix;

        [Header("Thumb")]
        public ArticulationBody thumbRoll;
        public ArticulationBody thumbAbad;
        public ArticulationBody thumbMcp;
        public ArticulationBody thumbPip;
        public ArticulationBody thumbDip;

        [Header("Index")]
        public ArticulationBody indexAbad;
        public ArticulationBody indexPip;
        public ArticulationBody indexDip;

        [Header("Middle")]
        public ArticulationBody middlePip;
        public ArticulationBody middleDip;

        [Header("Ring")]
        public ArticulationBody ringAbad;
        public ArticulationBody ringPip;
        public ArticulationBody ringDip;

        [Header("Pinky")]
        public ArticulationBody pinkyAbad;
        public ArticulationBody pinkyPip;
        public ArticulationBody pinkyDip;

        [Header("OmniPicker two-finger gripper")]
        public ArticulationBody pickerNarrowJaw;
        public ArticulationBody pickerWideJaw;

        public bool HasPrimaryJoints =>
            thumbMcp != null &&
            indexPip != null &&
            middlePip != null &&
            ringPip != null &&
            pinkyPip != null;

        public bool HasOmniPicker => pickerNarrowJaw != null && pickerWideJaw != null;
        public bool IsBound => HasPrimaryJoints || HasOmniPicker;
    }

    [Header("Robot")]
    [Tooltip("Optional robot root. If empty, exact joint names are searched in the active scene.")]
    public Transform robotRoot;
    public HandJoints leftHand = new HandJoints { prefix = "L" };
    public HandJoints rightHand = new HandJoints { prefix = "R" };

    [Header("Logical gripper state")]
    [Range(0f, 1f)] public float leftClosure;
    [Range(0f, 1f)] public float rightClosure;
    [Min(0.05f)] public float closureSpeedPerSecond = 1.25f;
    public bool initializeOpenOnStart = true;
    [Tooltip("Linkage-compatible OmniPicker working opening; kept below the 57.3 degree articulation limit.")]
    [Range(20f, 57.29578f)] public float omniPickerOpenDegrees = 57.29578f;

    public float OmniPickerOpenDegrees => omniPickerOpenDegrees;

    [Header("Power-grasp angles")]
    [Range(0f, 90f)] public float fingerPipClosedDegrees = 70f;
    [Range(0.5f, 1.3f)] public float fingerDipToPipRatio = 1.097f;
    [Range(0f, 49f)] public float thumbMcpClosedDegrees = 35f;
    [Range(0.5f, 1.5f)] public float thumbPipToMcpRatio = 1.33f;
    [Range(0.5f, 1.5f)] public float thumbDipToMcpRatio = 1.30f;
    [Range(0f, 50f)] public float thumbRollOppositionDegrees = 25f;
    [Range(0f, 100f)] public float thumbAbadOppositionDegrees = 60f;

    [Header("Finger drive")]
    [Min(0f)] public float driveStiffness = 80f;
    [Min(0f)] public float driveDamping = 4f;
    [Min(0f)] public float driveForceLimit = 33.5f;

    [Header("Contact preload (finite joint drives)")]
    public bool enableClawContactHold = true;
    [Min(0f)] public float contactPreloadDegrees = 4f;
    [Min(0f)] public float contactTargetSpeedDegrees = 10f;
    [Min(0f)] public float contactStiffness = 40f;
    [Min(0f)] public float contactDamping = 6f;

    [Header("Manual test")]
    public bool enableManualTest = false;
    public KeyCode openRightKey = KeyCode.O;
    public KeyCode closeRightKey = KeyCode.P;
    public KeyCode openLeftKey = KeyCode.K;
    public KeyCode closeLeftKey = KeyCode.L;
    public KeyCode openBothKey = KeyCode.B;
    public KeyCode closeBothKey = KeyCode.N;

    public float LeftTargetClosure { get; private set; }
    public float RightTargetClosure { get; private set; }
    public bool IsBound => leftHand.IsBound || rightHand.IsBound;
    public bool BothHandsBound => leftHand.IsBound && rightHand.IsBound;

    sealed class HandMotion
    {
        public bool Configured;
        public float Speed, Acceleration, Deceleration, Torque, Velocity;
        public double[] JointTargets;
        public bool SeparateJaws;
        public float NarrowClosure, WideClosure, NarrowVelocity, WideVelocity;
        public readonly ClawContactHold Contact = new ClawContactHold();
    }

    readonly HandMotion leftMotion = new HandMotion();
    readonly HandMotion rightMotion = new HandMotion();

    internal ClawContactHold ContactHold(bool right) => (right ? rightMotion : leftMotion).Contact;

    public void RequestContactHold(bool right, float opening)
    {
        if (!enableClawContactHold) return;
        ClawContactHold contact = ContactHold(right);
        bool wasHolding = contact.Holding;
        contact.Command(opening);
        if (wasHolding && !contact.Holding)
            ResumeMeasuredClawMotion(right);
    }

    void ResumeMeasuredClawMotion(bool right)
    {
        HandJoints hand = right ? rightHand : leftHand;
        if (!hand.HasOmniPicker || hand.pickerNarrowJaw.dofCount != 1 ||
            hand.pickerWideJaw.dofCount != 1) return;
        HandMotion motion = right ? rightMotion : leftMotion;
        float limit = Mathf.Max(1f, omniPickerOpenDegrees);
        float narrow = Mathf.Abs(hand.pickerNarrowJaw.jointPosition[0]) * Mathf.Rad2Deg;
        float wide = Mathf.Abs(hand.pickerWideJaw.jointPosition[0]) * Mathf.Rad2Deg;
        motion.NarrowClosure = 1f - Mathf.Clamp01(narrow / limit);
        motion.WideClosure = 1f - Mathf.Clamp01(wide / limit);
        motion.Velocity = motion.NarrowVelocity = motion.WideVelocity = 0;
        motion.SeparateJaws = true;
        // Opening starts at each actual jaw, never at the stale 0.1 scalar goal.
        if (right) rightClosure = (motion.NarrowClosure + motion.WideClosure) * .5f;
        else leftClosure = (motion.NarrowClosure + motion.WideClosure) * .5f;
    }

    public void ResetContactHolds()
    {
        leftMotion.Contact.Reset();
        rightMotion.Contact.Reset();
    }

    public void ObserveClawContact(bool right, Rigidbody body, bool available, float effort)
    {
        HandJoints hand = right ? rightHand : leftHand;
        if (!enableClawContactHold || !hand.HasOmniPicker) return;
        HandMotion motion = right ? rightMotion : leftMotion;
        float targetSpeed = motion.Configured
            ? Mathf.Min(contactTargetSpeedDegrees, motion.Speed * omniPickerOpenDegrees)
            : contactTargetSpeedDegrees;
        ContactHold(right).Observe(body, available && hand.pickerNarrowJaw.dofCount == 1 &&
            hand.pickerWideJaw.dofCount == 1,
            hand.pickerNarrowJaw.dofCount == 1 ? hand.pickerNarrowJaw.jointPosition[0] * Mathf.Rad2Deg : float.NaN,
            hand.pickerWideJaw.dofCount == 1 ? hand.pickerWideJaw.jointPosition[0] * Mathf.Rad2Deg : float.NaN,
            effort, Time.fixedTimeAsDouble, omniPickerOpenDegrees, contactPreloadDegrees,
            targetSpeed);
    }

    public void ConfigureClawDrive(bool right, float speed, float acceleration, float deceleration, float torque)
    {
        HandMotion motion = right ? rightMotion : leftMotion;
        motion.Configured = true;
        motion.Speed = speed;
        motion.Acceleration = acceleration;
        motion.Deceleration = deceleration;
        motion.Torque = torque;
        if (speed == 0) motion.Velocity = motion.NarrowVelocity = motion.WideVelocity = 0;
        motion.JointTargets = null;
    }

    public static ArticulationBody[] ActiveFingerJoints(HandJoints hand) => new[]
    {
        hand.thumbRoll, hand.thumbAbad, hand.thumbMcp, hand.indexAbad, hand.indexPip,
        hand.middlePip, hand.ringAbad, hand.ringPip, hand.pinkyAbad, hand.pinkyPip
    };

    public void SetFingerTargets(bool right, double[] radians)
    {
        ContactHold(right).Reset();
        (right ? rightMotion : leftMotion).JointTargets = (double[])radians.Clone();
    }

    float AdvanceClosure(float current, float target, HandMotion motion, ref float velocity)
    {
        if (!motion.Configured)
            return Mathf.MoveTowards(current, target, closureSpeedPerSecond * Time.fixedDeltaTime);
        float remaining = target - current;
        float wanted = Mathf.Sign(remaining) * Mathf.Min(motion.Speed,
            Mathf.Sqrt(2f * motion.Deceleration * Mathf.Abs(remaining)));
        float acceleration = Mathf.Abs(wanted) < Mathf.Abs(velocity)
            ? motion.Deceleration : motion.Acceleration;
        velocity = Mathf.MoveTowards(velocity, wanted, acceleration * Time.fixedDeltaTime);
        float step = velocity * Time.fixedDeltaTime;
        if (Mathf.Abs(step) >= Mathf.Abs(remaining))
        {
            velocity = 0;
            return target;
        }
        return Mathf.Clamp01(current + step);
    }

    bool _bindingLogged;
    bool _bindingFailureLogged;
    float _nextBindRetryTime;
    bool _leftOmniPickerJawOverride;
    bool _rightOmniPickerJawOverride;
    float _leftNarrowJawTargetDegrees;
    float _leftWideJawTargetDegrees;
    float _rightNarrowJawTargetDegrees;
    float _rightWideJawTargetDegrees;
    [SerializeField, HideInInspector] int keyConfigurationVersion;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    internal static void EnsureControllerExists()
    {
        if (FindFirstObjectByType<OmniHandGripperController>() != null)
            return;

        X02LocomotionAgent agent = FindFirstObjectByType<X02LocomotionAgent>();
        GameObject host = agent != null ? agent.gameObject : null;

        if (host == null)
        {
            Debug.LogWarning("[ElderCareGripper] No X02 robot was found; gripper controller was not created.");
            return;
        }

        OmniHandGripperController controller = host.AddComponent<OmniHandGripperController>();
        if (agent != null)
            controller.robotRoot = agent.transform;
        controller.AutoBindJoints();
        Debug.Log($"[ElderCareGripper] Runtime controller attached to {host.name}.", controller);
    }

    void Awake()
    {
        if (keyConfigurationVersion < 2)
        {
            openBothKey = KeyCode.B;
            closeBothKey = KeyCode.N;
            keyConfigurationVersion = 2;
        }
        Debug.Log("[ElderCareGripper] Controller is active.", this);
        AutoBindJoints();
    }

    void Start()
    {
        string[] arguments = Environment.GetCommandLineArgs();
        if (Array.IndexOf(arguments, "--disable-claw-contact-hold") >= 0)
            enableClawContactHold = false;
        contactPreloadDegrees = ReadFiniteArgument(arguments, "--claw-hold-preload-deg", contactPreloadDegrees);
        contactStiffness = ReadFiniteArgument(arguments, "--claw-hold-stiffness", contactStiffness);
        contactDamping = ReadFiniteArgument(arguments, "--claw-hold-damping", contactDamping);
        AutoBindJoints();
        if (initializeOpenOnStart)
        {
            // The automatic task uses the right arm. Keep the unused left
            // gripper closed and open only the active right gripper.
            OpenRight(true);
            LeftTargetClosure = 1f;
            leftClosure = 1f;
            ApplyHandPose(leftHand, 1f, false);
        }
        else
        {
            LeftTargetClosure = leftClosure;
            RightTargetClosure = rightClosure;
            ApplyHandPose(leftHand, leftClosure, false);
            ApplyHandPose(rightHand, rightClosure, true);
        }
    }

    void Update()
    {
        if (!enableManualTest)
            return;

        if (Input.GetKeyDown(openRightKey))
        {
            Debug.Log($"[ElderCareGripper] {openRightKey}: opening right hand; bound={rightHand.IsBound}.", this);
            OpenRight();
        }
        if (Input.GetKeyDown(closeRightKey))
        {
            Debug.Log($"[ElderCareGripper] {closeRightKey}: closing right hand; bound={rightHand.IsBound}.", this);
            CloseRight();
        }
        if (Input.GetKeyDown(openLeftKey))
        {
            Debug.Log($"[ElderCareGripper] {openLeftKey}: opening left hand; bound={leftHand.IsBound}.", this);
            OpenLeft();
        }
        if (Input.GetKeyDown(closeLeftKey))
        {
            Debug.Log($"[ElderCareGripper] {closeLeftKey}: closing left hand; bound={leftHand.IsBound}.", this);
            CloseLeft();
        }
        if (Input.GetKeyDown(openBothKey))
        {
            Debug.Log($"[ElderCareGripper] {openBothKey}: opening both hands; bound={BothHandsBound}.", this);
            OpenBoth();
        }
        if (Input.GetKeyDown(closeBothKey))
        {
            Debug.Log($"[ElderCareGripper] {closeBothKey}: closing both hands; bound={BothHandsBound}.", this);
            CloseBoth();
        }
    }

    void FixedUpdate()
    {
        if (!BothHandsBound && Time.time >= _nextBindRetryTime)
        {
            _nextBindRetryTime = Time.time + 1f;
            AutoBindJoints();
        }
        leftClosure = AdvanceClosure(leftClosure, LeftTargetClosure, leftMotion, ref leftMotion.Velocity);
        rightClosure = AdvanceClosure(rightClosure, RightTargetClosure, rightMotion, ref rightMotion.Velocity);

        ApplyHandPose(leftHand, leftClosure, false);
        ApplyHandPose(rightHand, rightClosure, true);
    }

    public void OpenLeft(bool immediate = false)
    {
        if (leftMotion.Contact.Holding) ResumeMeasuredClawMotion(false);
        leftMotion.Contact.Reset();
        leftMotion.JointTargets = null;
        if (immediate) { leftMotion.Configured = false; leftMotion.Velocity = 0; }
        ClearOmniPickerJawTargetOverride(false);
        LeftTargetClosure = 0f;
        if (immediate)
        {
            leftMotion.SeparateJaws = false;
            leftClosure = 0f;
            ApplyHandPose(leftHand, 0f, false);
        }
    }

    public void CloseLeft()
    {
        ClearOmniPickerJawTargetOverride(false);
        SetLeftClosure(1f);
    }

    public void OpenRight(bool immediate = false)
    {
        if (rightMotion.Contact.Holding) ResumeMeasuredClawMotion(true);
        rightMotion.Contact.Reset();
        rightMotion.JointTargets = null;
        if (immediate) { rightMotion.Configured = false; rightMotion.Velocity = 0; }
        ClearOmniPickerJawTargetOverride(true);
        RightTargetClosure = 0f;
        if (immediate)
        {
            rightMotion.SeparateJaws = false;
            rightClosure = 0f;
            ApplyHandPose(rightHand, 0f, true);
        }
    }

    public void CloseRight()
    {
        ClearOmniPickerJawTargetOverride(true);
        SetRightClosure(1f);
    }

    public void OpenBoth(bool immediate = false)
    {
        OpenLeft(immediate);
        OpenRight(immediate);
    }

    public void CloseBoth()
    {
        CloseLeft();
        CloseRight();
    }

    public void SetLeftClosure(float closure, bool immediate = false)
    {
        leftMotion.JointTargets = null;
        LeftTargetClosure = Mathf.Clamp01(closure);
        if (immediate)
        {
            leftMotion.SeparateJaws = false;
            leftClosure = LeftTargetClosure;
            ApplyHandPose(leftHand, leftClosure, false);
        }
    }

    public void SetRightClosure(float closure, bool immediate = false)
    {
        rightMotion.JointTargets = null;
        RightTargetClosure = Mathf.Clamp01(closure);
        if (immediate)
        {
            rightMotion.SeparateJaws = false;
            rightClosure = RightTargetClosure;
            ApplyHandPose(rightHand, rightClosure, true);
        }
    }

    /// <summary>
    /// Holds the two OmniPicker jaws at independent physical angles. This is
    /// needed after asymmetric bilateral contact: reducing the two measured
    /// angles to one scalar closure would keep driving one contact face through
    /// the object. Normal Open/Close commands explicitly clear this override.
    /// </summary>
    public void SetOmniPickerJawTargets(
        bool rightSide,
        float narrowDegrees,
        float wideDegrees)
    {
        (rightSide ? rightMotion : leftMotion).SeparateJaws = false;
        if (rightSide)
        {
            _rightOmniPickerJawOverride = true;
            _rightNarrowJawTargetDegrees = narrowDegrees;
            _rightWideJawTargetDegrees = wideDegrees;
            SetDriveTarget(rightHand.pickerNarrowJaw, narrowDegrees);
            SetDriveTarget(rightHand.pickerWideJaw, wideDegrees);
        }
        else
        {
            _leftOmniPickerJawOverride = true;
            _leftNarrowJawTargetDegrees = narrowDegrees;
            _leftWideJawTargetDegrees = wideDegrees;
            SetDriveTarget(leftHand.pickerNarrowJaw, narrowDegrees);
            SetDriveTarget(leftHand.pickerWideJaw, wideDegrees);
        }
    }

    public void ClearOmniPickerJawTargetOverride(bool rightSide)
    {
        // Resume the scalar opening ramp from the physical hold, not from
        // the old fully-closed command. Otherwise opening first squeezes the
        // object to zero aperture before the ramp catches up.
        bool wasOverridden = rightSide ? _rightOmniPickerJawOverride : _leftOmniPickerJawOverride;
        if (wasOverridden)
        {
            HandJoints hand = rightSide ? rightHand : leftHand;
            float narrow = rightSide ? _rightNarrowJawTargetDegrees : _leftNarrowJawTargetDegrees;
            float wide = rightSide ? _rightWideJawTargetDegrees : _leftWideJawTargetDegrees;
            HandMotion motion = rightSide ? rightMotion : leftMotion;
            float limit = Mathf.Max(1f, omniPickerOpenDegrees);
            // Resume each commanded jaw from its own held setpoint. An average
            // aperture would move one side backward before following the new goal.
            motion.NarrowClosure = 1f - Mathf.Clamp01(Mathf.Abs(narrow) / limit);
            motion.WideClosure = 1f - Mathf.Clamp01(Mathf.Abs(wide) / limit);
            motion.Velocity = motion.NarrowVelocity = motion.WideVelocity = 0;
            motion.SeparateJaws = hand.HasOmniPicker;
            if (hand.HasOmniPicker && hand.pickerNarrowJaw.jointPosition.dofCount > 0 &&
                hand.pickerWideJaw.jointPosition.dofCount > 0)
            {
                narrow = hand.pickerNarrowJaw.jointPosition[0] * Mathf.Rad2Deg;
                wide = hand.pickerWideJaw.jointPosition[0] * Mathf.Rad2Deg;
            }
            float closure = 1f - Mathf.Clamp01((Mathf.Abs(narrow) + Mathf.Abs(wide)) /
                (2f * Mathf.Max(1f, omniPickerOpenDegrees)));
            if (rightSide)
                rightClosure = closure;
            else
                leftClosure = closure;
        }
        if (rightSide)
            _rightOmniPickerJawOverride = false;
        else
            _leftOmniPickerJawOverride = false;
    }

    [ContextMenu("Auto Bind OmniHand Joints")]
    public void AutoBindJoints()
    {
        ArticulationBody[] bodies = robotRoot != null
            ? robotRoot.GetComponentsInChildren<ArticulationBody>(true)
            : FindObjectsByType<ArticulationBody>(FindObjectsInactive.Include, FindObjectsSortMode.None);

        BindHand(leftHand, "L", bodies);
        BindHand(rightHand, "R", bodies);

        if (!_bindingLogged && IsBound)
        {
            _bindingLogged = true;
            Debug.Log(
                $"[ElderCareGripper] OmniHand binding ready; " +
                $"left={DescribeHandType(leftHand)}, right={DescribeHandType(rightHand)}. " +
                $"Manual keys: O/P right open/close, K/L left open/close, B/N both open/close.",
                this);
        }
        else if (!_bindingFailureLogged && !IsBound)
        {
            _bindingFailureLogged = true;
            Debug.LogWarning(
                $"[ElderCareGripper] Controller found {bodies.Length} articulation bodies, " +
                $"but no complete OmniHand was matched. Hand-related bodies: {DescribeHandBodies(bodies)}",
                this);
        }
    }

    public void SetRobotRootAndRebind(Transform newRobotRoot)
    {
        robotRoot = newRobotRoot;
        leftHand = new HandJoints { prefix = "L" };
        rightHand = new HandJoints { prefix = "R" };
        _bindingLogged = false;
        _bindingFailureLogged = false;
        AutoBindJoints();
    }

    static string DescribeHandType(HandJoints hand)
    {
        if (hand.HasOmniPicker)
            return "OmniPicker";
        if (hand.HasPrimaryJoints)
            return "OmniHand";
        return "unbound";
    }

    static string DescribeHandBodies(ArticulationBody[] bodies)
    {
        List<string> names = new List<string>();
        foreach (ArticulationBody body in bodies)
        {
            if (body == null)
                continue;

            string lower = body.name.ToLowerInvariant();
            if (lower.Contains("thumb") || lower.Contains("index") ||
                lower.Contains("middle") || lower.Contains("ring") ||
                lower.Contains("pinky") || lower.Contains("finger") ||
                lower.Contains("hand") || lower.Contains("palm"))
                names.Add(body.name);
        }

        return names.Count == 0 ? "<none>" : string.Join(", ", names);
    }

    static void BindHand(HandJoints hand, string prefix, ArticulationBody[] bodies)
    {
        hand.prefix = prefix;
        hand.thumbRoll = FindJoint(hand.thumbRoll, bodies, $"{prefix}_thumb_roll_joint", $"{prefix}_thumb_roll");
        hand.thumbAbad = FindJoint(hand.thumbAbad, bodies, $"{prefix}_thumb_abad_joint", $"{prefix}_thumb_abad");
        hand.thumbMcp = FindJoint(hand.thumbMcp, bodies, $"{prefix}_thumb_mcp_joint", $"{prefix}_thumb_mcp");
        hand.thumbPip = FindJoint(hand.thumbPip, bodies, $"{prefix}_thumb_pip_joint", $"{prefix}_thumb_pip");
        hand.thumbDip = FindJoint(hand.thumbDip, bodies, $"{prefix}_thumb_dip_joint", $"{prefix}_thumb_dip");

        hand.indexAbad = FindJoint(hand.indexAbad, bodies, $"{prefix}_index_abad_joint", $"{prefix}_index_abad");
        hand.indexPip = FindJoint(hand.indexPip, bodies, $"{prefix}_index_pip_joint", $"{prefix}_index_pip");
        hand.indexDip = FindJoint(hand.indexDip, bodies, $"{prefix}_index_dip_joint", $"{prefix}_index_dip");
        hand.middlePip = FindJoint(hand.middlePip, bodies, $"{prefix}_middle_pip_joint", $"{prefix}_middle_pip");
        hand.middleDip = FindJoint(hand.middleDip, bodies, $"{prefix}_middle_dip_joint", $"{prefix}_middle_dip");
        hand.ringAbad = FindJoint(hand.ringAbad, bodies, $"{prefix}_ring_abad_joint", $"{prefix}_ring_abad");
        hand.ringPip = FindJoint(hand.ringPip, bodies, $"{prefix}_ring_pip_joint", $"{prefix}_ring_pip");
        hand.ringDip = FindJoint(hand.ringDip, bodies, $"{prefix}_ring_dip_joint", $"{prefix}_ring_dip");
        hand.pinkyAbad = FindJoint(hand.pinkyAbad, bodies, $"{prefix}_pinky_abad_joint", $"{prefix}_pinky_abad");
        hand.pinkyPip = FindJoint(hand.pinkyPip, bodies, $"{prefix}_pinky_pip_joint", $"{prefix}_pinky_pip");
        hand.pinkyDip = FindJoint(hand.pinkyDip, bodies, $"{prefix}_pinky_dip_joint", $"{prefix}_pinky_dip");

        hand.pickerNarrowJaw = FindJoint(
            hand.pickerNarrowJaw,
            bodies,
            prefix == "L" ? "left_claw_joint" : "right_claw_joint",
            $"{prefix}_hand_narrow1_Link");
        hand.pickerWideJaw = FindJoint(
            hand.pickerWideJaw,
            bodies,
            $"{prefix}_hand_wide1_joint",
            $"{prefix}_hand_wide1_Link");

        ConfigureOmniPickerWideJaw(hand.pickerWideJaw, prefix);
    }

    static void ConfigureOmniPickerWideJaw(ArticulationBody wideJaw, string prefix)
    {
        if (wideJaw == null)
            return;

        bool changedType = wideJaw.jointType != ArticulationJointType.RevoluteJoint;
        if (changedType)
            wideJaw.jointType = ArticulationJointType.RevoluteJoint;

        wideJaw.twistLock = ArticulationDofLock.LimitedMotion;
        wideJaw.swingYLock = ArticulationDofLock.LockedMotion;
        wideJaw.swingZLock = ArticulationDofLock.LockedMotion;

        ArticulationDrive drive = wideJaw.xDrive;
        drive.lowerLimit = 0f;
        drive.upperLimit = 57.29578f;
        if (drive.stiffness <= 0f)
            drive.stiffness = 80f;
        if (drive.damping <= 0f)
            drive.damping = 4f;
        if (drive.forceLimit <= 0f)
            drive.forceLimit = 33.5f;
        wideJaw.xDrive = drive;

        if (changedType)
        {
            Debug.Log(
                $"[ElderCareGripper] Restored {prefix} wide1 mimic joint as a revolute Unity articulation.",
                wideJaw);
        }
    }

    static ArticulationBody FindJoint(
        ArticulationBody current,
        ArticulationBody[] bodies,
        params string[] acceptedNames)
    {
        if (current != null)
            return current;

        foreach (ArticulationBody body in bodies)
        {
            if (body == null)
                continue;

            foreach (string acceptedName in acceptedNames)
            {
                if (body.name.Equals(acceptedName, StringComparison.OrdinalIgnoreCase))
                    return body;
            }
        }
        return null;
    }

    void ApplyHandPose(HandJoints hand, float closure, bool rightSide)
    {
        closure = Mathf.Clamp01(closure);
        HandMotion motion = rightSide ? rightMotion : leftMotion;
        if (!hand.HasOmniPicker && motion.JointTargets != null)
        {
            ArticulationBody[] active = ActiveFingerJoints(hand);
            for (int index = 0; index < active.Length; index++)
                SetDriveTarget(active[index], (float)motion.JointTargets[index] * Mathf.Rad2Deg);
            SetDriveTarget(hand.thumbPip, (float)motion.JointTargets[2] * Mathf.Rad2Deg * thumbPipToMcpRatio);
            SetDriveTarget(hand.thumbDip, (float)motion.JointTargets[2] * Mathf.Rad2Deg * thumbDipToMcpRatio);
            SetDriveTarget(hand.indexDip, (float)motion.JointTargets[4] * Mathf.Rad2Deg * fingerDipToPipRatio);
            SetDriveTarget(hand.middleDip, (float)motion.JointTargets[5] * Mathf.Rad2Deg * fingerDipToPipRatio);
            SetDriveTarget(hand.ringDip, (float)motion.JointTargets[7] * Mathf.Rad2Deg * fingerDipToPipRatio);
            SetDriveTarget(hand.pinkyDip, (float)motion.JointTargets[9] * Mathf.Rad2Deg * fingerDipToPipRatio);
            return;
        }

        if (hand.HasOmniPicker)
        {
            bool independentJawHold = rightSide
                ? _rightOmniPickerJawOverride
                : _leftOmniPickerJawOverride;
            if (independentJawHold)
            {
                float narrowTarget = rightSide
                    ? _rightNarrowJawTargetDegrees
                    : _leftNarrowJawTargetDegrees;
                float wideTarget = rightSide
                    ? _rightWideJawTargetDegrees
                    : _leftWideJawTargetDegrees;
                SetDriveTarget(hand.pickerNarrowJaw, narrowTarget);
                SetDriveTarget(hand.pickerWideJaw, wideTarget);
                return;
            }
            if (enableClawContactHold && motion.Contact.Holding)
            {
                SetDriveTarget(hand.pickerNarrowJaw, motion.Contact.NarrowTarget);
                SetDriveTarget(hand.pickerWideJaw, motion.Contact.WideTarget);
                return;
            }
            if (motion.SeparateJaws)
            {
                float target = rightSide ? RightTargetClosure : LeftTargetClosure;
                motion.NarrowClosure = AdvanceClosure(motion.NarrowClosure, target, motion, ref motion.NarrowVelocity);
                motion.WideClosure = AdvanceClosure(motion.WideClosure, target, motion, ref motion.WideVelocity);
                float limit = Mathf.Clamp(omniPickerOpenDegrees, 20f, 57.29578f);
                SetDriveTarget(hand.pickerNarrowJaw, -limit * (1f - motion.NarrowClosure));
                SetDriveTarget(hand.pickerWideJaw, limit * (1f - motion.WideClosure));
                if (motion.NarrowClosure == target && motion.WideClosure == target)
                    motion.SeparateJaws = false;
                return;
            }

            // Live scene validation: 0/0 degrees is physically closed and the
            // mirrored negative/positive motion opens the jaws. Use a working
            // opening below the 57.3 degree articulation endpoint so the
            // four-bar hinge remains visually paired.
            float opening = 1f - closure;
            float openDegrees = Mathf.Clamp(omniPickerOpenDegrees, 20f, 57.29578f);
            SetDriveTarget(hand.pickerNarrowJaw, -openDegrees * opening);
            SetDriveTarget(hand.pickerWideJaw, openDegrees * opening);
            return;
        }

        float mirror = rightSide ? 1f : -1f;
        float fingerPip = fingerPipClosedDegrees * closure;
        float fingerDip = fingerPip * fingerDipToPipRatio;
        float thumbMcp = mirror * thumbMcpClosedDegrees * closure;

        SetDriveTarget(hand.thumbRoll, mirror * thumbRollOppositionDegrees * closure);
        SetDriveTarget(hand.thumbAbad, -mirror * thumbAbadOppositionDegrees * closure);
        SetDriveTarget(hand.thumbMcp, thumbMcp);
        SetDriveTarget(hand.thumbPip, thumbMcp * thumbPipToMcpRatio);
        SetDriveTarget(hand.thumbDip, thumbMcp * thumbDipToMcpRatio);

        SetDriveTarget(hand.indexAbad, 0f);
        SetDriveTarget(hand.indexPip, fingerPip);
        SetDriveTarget(hand.indexDip, fingerDip);
        SetDriveTarget(hand.middlePip, fingerPip);
        SetDriveTarget(hand.middleDip, fingerDip);
        SetDriveTarget(hand.ringAbad, 0f);
        SetDriveTarget(hand.ringPip, fingerPip);
        SetDriveTarget(hand.ringDip, fingerDip);
        SetDriveTarget(hand.pinkyAbad, 0f);
        SetDriveTarget(hand.pinkyPip, fingerPip);
        SetDriveTarget(hand.pinkyDip, fingerDip);
    }

    void SetDriveTarget(ArticulationBody joint, float requestedDegrees)
    {
        if (joint == null || joint.jointType != ArticulationJointType.RevoluteJoint)
            return;

        ArticulationDrive drive = joint.xDrive;
        float target = requestedDegrees;
        if (drive.upperLimit > drive.lowerLimit)
            target = Mathf.Clamp(target, drive.lowerLimit, drive.upperLimit);
        drive.target = target;
        drive.stiffness = driveStiffness;
        drive.damping = driveDamping;
        drive.forceLimit = driveForceLimit;
        if (leftMotion.Configured && (joint == leftHand.pickerNarrowJaw || joint == leftHand.pickerWideJaw))
            drive.forceLimit = leftMotion.Torque;
        if (rightMotion.Configured && (joint == rightHand.pickerNarrowJaw || joint == rightHand.pickerWideJaw))
            drive.forceLimit = rightMotion.Torque;
        bool contactHold = enableClawContactHold &&
            ((joint == leftHand.pickerNarrowJaw || joint == leftHand.pickerWideJaw) &&
                leftMotion.Contact.Holding && !_leftOmniPickerJawOverride ||
             (joint == rightHand.pickerNarrowJaw || joint == rightHand.pickerWideJaw) &&
                rightMotion.Contact.Holding && !_rightOmniPickerJawOverride);
        if (contactHold)
        {
            drive.stiffness = contactStiffness;
            drive.damping = contactDamping;
        }
        joint.xDrive = drive;
    }

    static float ReadFiniteArgument(string[] arguments, string name, float fallback)
    {
        int index = Array.IndexOf(arguments, name);
        return index >= 0 && index + 1 < arguments.Length &&
            float.TryParse(arguments[index + 1], System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture, out float value) &&
            !float.IsNaN(value) && !float.IsInfinity(value) && value >= 0f ? value : fallback;
    }
}
