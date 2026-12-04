using System;
using System.Reflection;
using NUnit.Framework;

public class AimdkMotionTests
{
    static Type StateType => Type.GetType("NavigationSimulation.AimdkControlState, Assembly-CSharp", true);
    static Type ModeType => Type.GetType("NavigationSimulation.AimdkMotionState, Assembly-CSharp", true);
    static object Call(object instance, string name, params object[] args) =>
        instance.GetType().GetMethod(name).Invoke(instance, args);
    static object Field(object instance, string name) => instance.GetType().GetField(name).GetValue(instance);
    static void Set(object instance, string name, object value) => instance.GetType().GetField(name).SetValue(instance, value);
    static string Selected(object state) => (string)Field(state.GetType().GetProperty("CurrentInputSource").GetValue(state), "name");
    static double Forward(object state, double time) => ((ValueTuple<double, double, double>)
        Call(state, "Sample", time, double.PositiveInfinity)).Item1;

    static bool Receive(object state, string source, double forward, double at)
    {
        Type type = Type.GetType("RosMessageTypes.Aimdk.McLocomotionVelocityMsg, Assembly-CSharp", true);
        object message = Activator.CreateInstance(type);
        Set(message, "source", source);
        Set(message, "forward_velocity", forward);
        object stamp = Field(Field(message, "header"), "stamp");
        Set(stamp, "sec", (int)at);
        Set(stamp, "nanosec", (uint)((at - Math.Floor(at)) * 1e9));
        return (bool)Call(state, "Receive", message, at, at, .5);
    }

    static object Sources()
    {
        object state = Activator.CreateInstance(StateType);
        Assert.IsTrue((bool)Call(state, "Configure", 1001, "sdk_low", 20, 1000));
        Assert.IsTrue((bool)Call(state, "Configure", 1001, "sdk_high", 80, 1000));
        Assert.IsTrue((bool)Call(state, "Configure", 1001, "sdk_peer", 20, 1000));
        return state;
    }

    [Test]
    public void ZeroStopsFromAnyRegisteredSourceWithoutClaimingOrRenewingOwnership()
    {
        object state = Sources();
        Assert.IsTrue(Receive(state, "sdk_low", 0, 10));
        Assert.AreEqual("", Selected(state));
        Assert.IsTrue(Receive(state, "sdk_high", .2, 10.1));
        Assert.IsTrue(Receive(state, "sdk_low", 0, 10.9));
        Assert.AreEqual("sdk_high", Selected(state));
        Assert.AreEqual(0, Forward(state, 10.9));
        Assert.IsTrue(Receive(state, "sdk_low", .1, 11.11));
        Assert.AreEqual("sdk_low", Selected(state));
    }

    [Test]
    public void OnlyHigherPriorityOrExpiredOwnershipAdmitsANewNonzeroCommand()
    {
        object state = Sources();
        Assert.IsTrue(Receive(state, "sdk_low", .1, 10));
        Assert.IsFalse(Receive(state, "sdk_peer", .3, 10.1));
        Assert.AreEqual(.1, Forward(state, 10.1));
        Assert.IsTrue(Receive(state, "sdk_high", .2, 10.2));
        Assert.IsFalse(Receive(state, "sdk_low", .4, 10.3));
        Assert.AreEqual(0, Forward(state, 11.21));
        Assert.AreEqual("sdk_high", Selected(state));
        Assert.IsTrue(Receive(state, "sdk_low", .1, 11.3));
    }

    [TestCase("linkswarm")]
    [TestCase("rc")]
    [TestCase("app_proxy")]
    [TestCase("vr")]
    [TestCase("interaction")]
    [TestCase("pnc")]
    public void SystemSourcesCannotBeChangedOrUsedByExternalClients(string name)
    {
        object state = Sources();
        foreach (int action in new[] { 1001, 1002, 1003, 2001, 2002 })
            Assert.IsFalse((bool)Call(state, "Configure", action, name, 100, 1000));
        Assert.IsFalse(Receive(state, name, .1, 10));
    }

    [Test]
    public void SourceConfigurationRejectsInvalidValuesAndDisablingStopsMotion()
    {
        object state = Sources();
        Assert.IsFalse((bool)Call(state, "Configure", 1001, "sdk_low", 20, 1000));
        Assert.IsFalse((bool)Call(state, "Configure", 1001, "", 20, 1000));
        Assert.IsFalse((bool)Call(state, "Configure", 1001, "sdk_bad", 101, 1000));
        Assert.IsFalse((bool)Call(state, "Configure", 1001, "sdk_bad", 20, 0));
        Assert.IsFalse((bool)Call(state, "Configure", 1002, "sdk_missing", 20, 1000));
        Receive(state, "sdk_low", .1, 10);
        Assert.IsTrue((bool)Call(state, "Configure", 2002, "sdk_low", 0, 0));
        Assert.AreEqual(0, Forward(state, 10.1));
        Assert.IsFalse(Receive(state, "sdk_low", .1, 10.1));
        Assert.IsTrue((bool)Call(state, "Configure", 2001, "sdk_low", 0, 0));
        Assert.IsTrue(Receive(state, "sdk_low", .2, 10.2));
        Assert.IsTrue((bool)Call(state, "Configure", 1003, "sdk_low", 0, 0));
        Assert.AreEqual("", Selected(state));
    }

    [TestCase("", "STAND_DEFAULT", true, true, false, 2)]
    [TestCase("sdk_test", "invented", true, true, false, 3)]
    [TestCase("sdk_test", "HEAD_ONLY", true, true, true, 8)]
    [TestCase("sdk_test", "JOINT_DEFAULT", true, false, false, 4)]
    [TestCase("sdk_test", "STAND_DEFAULT", false, true, false, 7)]
    [TestCase("sdk_test", "PASSIVE_DEFAULT", false, false, true, 0)]
    [TestCase("sdk_test", "DAMPING_DEFAULT", false, false, true, 0)]
    public void ModeAdmissionUsesDocumentedRejectionCodes(
        string source, string mode, bool ready, bool upright, bool moving, int expected)
    {
        object state = Activator.CreateInstance(ModeType);
        Assert.AreEqual(expected, Call(state, "SetAction", source, mode, ready, upright, moving));
    }

    [Test]
    public void SafetyProtectionIsSeparateFromInputPriorityAndSafeModesRemainAvailable()
    {
        object state = Activator.CreateInstance(ModeType);
        Call(state, "Protect");
        Assert.AreEqual(6, Call(state, "SetAction", "sdk_high", "STAND_DEFAULT", true, true, false));
        Assert.AreEqual(0, Call(state, "SetAction", "sdk_low", "PASSIVE_DEFAULT", true, false, true));
        Assert.AreEqual(false, ModeType.GetProperty("Secure").GetValue(state));
        Assert.AreEqual(10, Call(state, "SetAction", "sdk_test", "HEAD_ONLY", true, true, false));
        Assert.AreEqual(0, Call(state, "SetAction", "sdk_test", "STAND_DEFAULT", true, true, false));
        Assert.AreEqual(0, Call(state, "SetAction", "sdk_test", "HEAD_ONLY", true, true, false));
    }

    [TestCase("Failed", false, "STAND_DEFAULT", 0)]
    [TestCase("Paused", false, "STAND_DEFAULT", 0)]
    [TestCase("Stopped", false, "STAND_DEFAULT", 0)]
    [TestCase("Failed", true, "STAND_DEFAULT", 6)]
    [TestCase("Failed", false, "LOCOMOTION_DEFAULT", 6)]
    [TestCase("Failed", false, "UPPERBODY_REMOTE_SPLIT", 6)]
    [TestCase("Failed", false, "JOINT_DEFAULT", 6)]
    [TestCase("Failed", true, "DAMPING_DEFAULT", 0)]
    public void TerminalStandingStopCannotRestoreTaskMotionOrOverrideEmergencyProtection(
        string lifecycle, bool emergency, string action, int expected)
    {
        const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
        var robot = new UnityEngine.GameObject("Physical stopped robot");
        var host = new UnityEngine.GameObject("Inactive terminal control fixture");
        host.SetActive(false);
        var root = robot.AddComponent<UnityEngine.ArticulationBody>();
        robot.transform.position = UnityEngine.Vector3.up * .7f;
        try
        {
            Type runtimeType = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
            Type controllerType = Type.GetType("NavigationSimulation.AimdkMotionController, Assembly-CSharp", true);
            Type limbsType = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
            Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Type gripperType = Type.GetType("OmniHandGripperController, Assembly-CSharp", true);
            object runtime = host.AddComponent(runtimeType);
            object controller = host.AddComponent(controllerType);
            object limbs = host.AddComponent(limbsType);
            object gait = host.AddComponent(gaitType);
            object grippers = robot.AddComponent(gripperType);
            UnityEngine.ArticulationBody joint = null;
            foreach (string side in new[] { "leftHand", "rightHand" })
                foreach (string jaw in new[] { "pickerNarrowJaw", "pickerWideJaw" })
                {
                    var child = new UnityEngine.GameObject(side + jaw);
                    child.transform.SetParent(robot.transform);
                    joint = child.AddComponent<UnityEngine.ArticulationBody>();
                    joint.jointType = UnityEngine.ArticulationJointType.RevoluteJoint;
                    joint.twistLock = UnityEngine.ArticulationDofLock.LimitedMotion;
                    object hand = Field(grippers, side);
                    Set(hand, jaw, joint);
                }
            var arms = (UnityEngine.ArticulationBody[])limbsType.GetField("joints", flags).GetValue(limbs);
            for (int i = 0; i < arms.Length; i++) arms[i] = joint;
            limbsType.GetField("grippers", flags).SetValue(limbs, grippers);
            runtimeType.GetField("<State>k__BackingField", flags).SetValue(runtime,
                Enum.Parse(runtimeType.GetNestedType("RuntimeState"), lifecycle));
            runtimeType.GetField("<RequiresPassiveStop>k__BackingField", flags).SetValue(runtime, emergency);
            foreach (var entry in new[] { ("runtime", runtime), ("limbs", limbs), ("gait", gait), ("root", (object)root) })
                controllerType.GetField(entry.Item1, flags).SetValue(controller, entry.Item2);
            controllerType.GetField("initialUp", flags).SetValue(controller, UnityEngine.Vector3.up);
            controllerType.GetField("initialHeight", flags).SetValue(controller, .7f);
            Type requestType = Type.GetType("RosMessageTypes.Aimdk.SetMcActionRequest, Assembly-CSharp", true);
            object request = Activator.CreateInstance(requestType);
            Set(request, "source", "sdk_cleanup");
            Set(Field(request, "command"), "action_desc", action);
            object reply = controllerType.GetMethod("SetAction", flags).Invoke(controller, new[] { request });
            Assert.AreEqual((long)expected, Field(Field(Field(reply, "response"), "header"), "code"));
            Assert.IsFalse((bool)controllerType.GetProperty("AllowsActuation").GetValue(controller));
            Assert.IsFalse((bool)controllerType.GetProperty("BaseCommandsEnabled").GetValue(controller));
            Assert.IsFalse((bool)controllerType.GetProperty("DirectHandCommandsEnabled").GetValue(controller));
            Assert.IsFalse(root.immovable);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(robot);
        }
    }

    [Test]
    public void UpperBodyModeKeepsLocomotionAvailableWithoutLosingItsJointControlMode()
    {
        object state = Activator.CreateInstance(ModeType);
        Assert.AreEqual(0, Call(state, "SetAction", "sdk_test", "UPPERBODY_REMOTE_SPLIT", true, true, false));
        Assert.IsTrue((bool)ModeType.GetProperty("SupportsWalking").GetValue(state));
        Call(state, "ObserveWalking", true);
        Assert.AreEqual("UPPERBODY_REMOTE_SPLIT", ModeType.GetProperty("Action").GetValue(state));
        Call(state, "ObserveWalking", false);
        Assert.AreEqual("UPPERBODY_REMOTE_SPLIT", ModeType.GetProperty("Action").GetValue(state));
    }

    [TestCase(0, 0u, 100d, true)]
    [TestCase(100, 0u, 100.199d, true)]
    [TestCase(100, 0u, 100.201d, false)]
    [TestCase(100, 201000000u, 100d, false)]
    [TestCase(100, 1000000000u, 100d, false)]
    [TestCase(-1, 0u, 100d, false)]
    public void UpperBodyTimestampEnforcesTwoHundredMillisecondsAndZeroUsesArrival(
        int seconds, uint nanoseconds, double now, bool expected)
    {
        Assert.AreEqual(expected, ModeType.GetMethod("Fresh").Invoke(null, new object[] { nanoseconds, seconds, now }));
    }

    [Test]
    public void MissingJointHardwareReturnsAimdkFailureWithTheOfficialGroupShape()
    {
        var root = new UnityEngine.GameObject("MissingJointFeedback");
        try
        {
            Type limbsType = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
            object limbs = root.AddComponent(limbsType);
            object reply = Call(limbs, "ReadAllJointStates");
            Assert.AreEqual(2, ((Array)Field(reply, "head_joints")).Length);
            Assert.AreEqual(14, ((Array)Field(reply, "arm_joints")).Length);
            Assert.AreEqual(3, ((Array)Field(reply, "waist_joints")).Length);
            Assert.AreEqual(12, ((Array)Field(reply, "leg_joints")).Length);
            object response = Field(reply, "reponse");
            Assert.AreEqual(1L, Field(Field(response, "header"), "code"));
            Assert.AreEqual(2, Field(Field(response, "status"), "value"));
            object firstArm = ((Array)Field(reply, "arm_joints")).GetValue(0);
            Assert.AreEqual((ushort)1, Field(firstArm, "error_code"));
            Assert.IsTrue(double.IsNaN((double)Field(firstArm, "position")));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [Test]
    public void RepeatedStandardJointPublicationPreservesItsRealMeasurementTime()
    {
        var root = new UnityEngine.GameObject("JointPublicationSample");
        try
        {
            Type limbsType = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
            object limbs = root.AddComponent(limbsType);
            Type messageType = Type.GetType("RosMessageTypes.Aimdk.JointStateArrayMsg, Assembly-CSharp", true);
            object sample = Activator.CreateInstance(messageType);
            object measured = Field(Field(sample, "header"), "meas_stamp");
            Set(measured, "sec", 123);
            Set(measured, "nanosec", 456u);
            MethodInfo packet = limbsType.GetMethod("JointPacket", BindingFlags.Instance | BindingFlags.NonPublic);
            object first = packet.Invoke(limbs, new[] { sample });
            object second = packet.Invoke(limbs, new[] { sample });
            Assert.AreEqual(123, Field(Field(Field(first, "header"), "meas_stamp"), "sec"));
            Assert.AreEqual(456u, Field(Field(Field(second, "header"), "meas_stamp"), "nanosec"));
            Assert.AreNotEqual(Field(Field(first, "header"), "sequence"), Field(Field(second, "header"), "sequence"));
            Assert.AreNotSame(Field(sample, "header"), Field(first, "header"));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [Test]
    public void JointPublicationRequiresANewPhysicalSampleAndNeverReplaysMissedPeriods()
    {
        Type limbsType = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
        Type messageType = Type.GetType("RosMessageTypes.Aimdk.JointStateArrayMsg, Assembly-CSharp", true);
        object sample = Activator.CreateInstance(messageType);
        object duplicate = Activator.CreateInstance(messageType);
        Set(Field(Field(sample, "header"), "meas_stamp"), "sec", 123);
        Set(Field(Field(duplicate, "header"), "meas_stamp"), "sec", 123);
        MethodInfo due = limbsType.GetMethod("JointSampleDue", BindingFlags.Static | BindingFlags.NonPublic);
        Assert.IsTrue((bool)due.Invoke(null, new object[] { sample, null, 10d, 0d }));
        Assert.IsFalse((bool)due.Invoke(null, new object[] { duplicate, sample, 100d, 10d }));
        Set(Field(Field(duplicate, "header"), "meas_stamp"), "nanosec", 1u);
        Assert.IsFalse((bool)due.Invoke(null, new object[] { duplicate, sample, 10d, 10.002d }));
        Assert.IsTrue((bool)due.Invoke(null, new object[] { duplicate, sample, 10.002d, 10.002d }));
        Assert.IsFalse((bool)due.Invoke(null, new object[] { null, sample, 100d, 0d }));
    }
}
