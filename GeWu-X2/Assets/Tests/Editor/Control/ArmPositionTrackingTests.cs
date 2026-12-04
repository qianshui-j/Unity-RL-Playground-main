using System;
using System.Collections;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class ArmPositionTrackingTests
{
    static readonly Type ControllerType = Type.GetType(
        "NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
    static readonly MethodInfo AdvanceMethod = ControllerType.GetMethod(
        "AdvanceArmTrackingBias", BindingFlags.Static | BindingFlags.NonPublic);

    static float Advance(float bias, float requested, float measured,
        float lower = -2f, float upper = 2f, float seconds = .02f)
    {
        return (float)AdvanceMethod.Invoke(null,
            new object[] { bias, requested, measured, lower, upper, seconds });
    }

    [TestCase(0f, -.1f, .0012f)]
    [TestCase(0f, .1f, -.0012f)]
    [TestCase(0f, 0f, 0f)]
    [TestCase(0f, .001f, 0f)]
    public void FeedbackCorrectsOnlyMeasuredPositionError(float requested, float measured, float expected)
    {
        Assert.That(Advance(0f, requested, measured), Is.EqualTo(expected).Within(.000001f));
    }

    [TestCase(.15f, -1f, .15f)]
    [TestCase(-.15f, 1f, -.15f)]
    [TestCase(.1499f, -1f, .15f)]
    public void BiasCannotWindUpBeyondTheFixedBound(float bias, float measured, float expected)
    {
        Assert.That(Advance(bias, 0f, measured), Is.EqualTo(expected).Within(.000001f));
    }

    [TestCase(1f, .9f, .1f, .1012f)]
    [TestCase(-1f, -.9f, -.1f, -.1012f)]
    [TestCase(.95f, 0f, .15f, .15f)]
    [TestCase(-.95f, 0f, -.15f, -.15f)]
    public void BoundedMotorFeedbackIsNotClippedByTheRequestedJointLimit(
        float requested, float measured, float bias, float expected)
    {
        Assert.That(Advance(bias, requested, measured, -1f, 1f),
            Is.EqualTo(expected).Within(.000001f));
    }

    [TestCase(float.NaN)]
    [TestCase(float.PositiveInfinity)]
    [TestCase(float.NegativeInfinity)]
    public void InvalidFeedbackCannotProduceAnInvalidDrive(float invalid)
    {
        Assert.That(Advance(.1f, 0f, invalid), Is.Zero);
        Assert.That(Advance(.1f, invalid, 0f), Is.Zero);
        Assert.That(Advance(invalid, 0f, 0f), Is.Zero);
    }

    [TestCase(0f)]
    [TestCase(-.02f)]
    [TestCase(float.NaN)]
    public void InvalidPhysicsStepCannotAdvanceTheController(float seconds)
    {
        Assert.That(Advance(.1f, 0f, -.1f, seconds: seconds), Is.Zero);
    }

    [Test]
    public void ALongFrameCannotCreateACommandJump()
    {
        Assert.That(Advance(0f, 0f, -1f, seconds: 1f), Is.EqualTo(.0012f).Within(.000001f));
    }

    [Test]
    public void RepeatedFeedbackRemovesStaticLoadErrorWithoutChangingTheRequestedPosition()
    {
        float requested = .4f;
        float bias = 0f;
        float measured = requested - .08f;
        for (int step = 0; step < 400; step++)
        {
            bias = Advance(bias, requested, measured);
            measured = requested + bias - .08f;
        }
        Assert.That(Mathf.Abs(requested - measured), Is.LessThan(.0021f));
        Assert.That(Mathf.Abs(bias), Is.LessThan(.15f));
    }

    [Test]
    public void FeedbackSupportsARequestedPoseNearTheActualMechanicalLimit()
    {
        float requested = .538f;
        float bias = 0f;
        float measured = requested - .1f;
        for (int step = 0; step < 400; step++)
        {
            bias = Advance(bias, requested, measured, -.558f, .558f);
            measured = Mathf.Clamp(requested + bias - .1f, -.558f, .558f);
        }
        Assert.That(Mathf.Abs(requested - measured), Is.LessThan(.0021f));
        Assert.That(measured, Is.InRange(-.558f, .558f));
        Assert.That(Mathf.Abs(bias), Is.LessThan(.15f));
    }

    [Test]
    public void StopClearsFeedbackMemoryAndHoldsActualJoints()
    {
        GameObject host = new GameObject("tracking controller");
        host.SetActive(false);
        try
        {
            Component controller = host.AddComponent(ControllerType);
            float[] biases = (float[])ControllerType.GetField("armTrackingBias",
                BindingFlags.Instance | BindingFlags.NonPublic).GetValue(controller);
            bool[] received = (bool[])ControllerType.GetField("armTargetReceived",
                BindingFlags.Instance | BindingFlags.NonPublic).GetValue(controller);
            biases[7] = .1f;
            received[7] = true;
            ControllerType.GetMethod("ClearCommands").Invoke(controller, new object[] { false });
            Assert.That(biases, Is.All.Zero);
            Assert.That(received, Is.All.False);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    static ArticulationBody Revolute(Transform parent, string name)
    {
        var child = new GameObject(name);
        child.transform.SetParent(parent);
        var body = child.AddComponent<ArticulationBody>();
        body.jointType = ArticulationJointType.RevoluteJoint;
        body.twistLock = ArticulationDofLock.LimitedMotion;
        return body;
    }

    [TestCase(125f, 9f, 65f)]
    [TestCase(500f, 40f, 200f)]
    public void PositionOnlyUpperBodyCommandsUseTheConfiguredHalDrive(
        float stiffness, float damping, float force)
    {
        var host = new GameObject("upper body drive");
        host.AddComponent<ArticulationBody>();
        const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
        try
        {
            ArticulationBody arm = Revolute(host.transform, "test arm");
            Component controller = host.AddComponent(ControllerType);
            ControllerType.GetField("defaultStiffness").SetValue(controller, stiffness);
            ControllerType.GetField("defaultDamping").SetValue(controller, damping);
            ControllerType.GetField("maximumForce").SetValue(controller, force);
            ((IDictionary)ControllerType.GetField("jointIndex", flags).GetValue(controller))
                ["left_shoulder_pitch_joint"] = 0;
            ((ArticulationBody[])ControllerType.GetField("joints", flags).GetValue(controller))[0] = arm;
            Type gripperType = Type.GetType("OmniHandGripperController, Assembly-CSharp", true);
            Component grippers = host.AddComponent(gripperType);
            foreach (string side in new[] { "leftHand", "rightHand" })
            {
                object hand = gripperType.GetField(side).GetValue(grippers);
                foreach (string jaw in new[] { "pickerNarrowJaw", "pickerWideJaw" })
                    hand.GetType().GetField(jaw).SetValue(hand, Revolute(host.transform, side + jaw));
            }
            ControllerType.GetField("grippers", flags).SetValue(controller, grippers);
            Type messageType = Type.GetType("RosMessageTypes.Aimdk.UpperBodyCommandArrayMsg, Assembly-CSharp", true);
            object command = Activator.CreateInstance(messageType);
            messageType.GetField("hand_sub_mode").SetValue(command, (byte)1);
            messageType.GetField("hand_pos").SetValue(command, new double[] { 1, 1 });
            ((double[])messageType.GetField("arm_pos").GetValue(command))[0] = .2;
            Assert.IsTrue((bool)ControllerType.GetMethod("ApplyUpperBody")
                .Invoke(controller, new object[] { command, false }));
            Assert.AreEqual(stiffness, arm.xDrive.stiffness);
            Assert.AreEqual(damping, arm.xDrive.damping);
            Assert.AreEqual(force, arm.xDrive.forceLimit);
            Assert.That(arm.xDrive.target, Is.EqualTo(.2f * Mathf.Rad2Deg).Within(1e-5));
            float[] biases = (float[])ControllerType.GetField("armTrackingBias", flags).GetValue(controller);
            biases[0] = .08f;
            ControllerType.GetMethod("ApplyUpperBody").Invoke(controller, new object[] { command, false });
            Assert.That(arm.xDrive.target, Is.EqualTo(.28f * Mathf.Rad2Deg).Within(1e-5),
                "Repeating a stationary setpoint must retain static-load compensation.");
            ((double[])messageType.GetField("arm_pos").GetValue(command))[0] = .3;
            ControllerType.GetMethod("ApplyUpperBody").Invoke(controller, new object[] { command, false });
            Assert.That(arm.xDrive.target, Is.EqualTo(.38f * Mathf.Rad2Deg).Within(1e-5),
                "Existing static-load compensation must remain continuous across targets.");
            Type jointCommandType = Type.GetType("RosMessageTypes.Aimdk.JointCommandMsg, Assembly-CSharp", true);
            object explicitCommand = Activator.CreateInstance(jointCommandType);
            jointCommandType.GetField("name").SetValue(explicitCommand, "left_shoulder_pitch_joint");
            jointCommandType.GetField("position").SetValue(explicitCommand, .1);
            jointCommandType.GetField("stiffness").SetValue(explicitCommand, 17.0);
            jointCommandType.GetField("damping").SetValue(explicitCommand, 3.0);
            jointCommandType.GetField("effort").SetValue(explicitCommand, 40.0);
            Array commands = Array.CreateInstance(jointCommandType, 1);
            commands.SetValue(explicitCommand, 0);
            ControllerType.GetMethod("ApplyArmCommands", flags).Invoke(controller, new object[] { commands });
            Assert.AreEqual(17f, arm.xDrive.stiffness, "Explicit HAL gains must still take precedence.");
            Assert.AreEqual(3f, arm.xDrive.damping);
            Assert.AreEqual(40f, arm.xDrive.forceLimit);
            Array.Clear(biases, 0, biases.Length);
            Type motionType = Type.GetType("NavigationSimulation.AimdkMotionController, Assembly-CSharp", true);
            Component motion = host.AddComponent(motionType);
            object state = motionType.GetField("state", flags).GetValue(motion);
            Assert.AreEqual(0, state.GetType().GetMethod("SetAction").Invoke(state,
                new object[] { "sdk_test", "UPPERBODY_REMOTE_SPLIT", true, true, false }));
            motionType.GetField("lastUpper", flags).SetValue(motion, Time.realtimeSinceStartupAsDouble);
            ControllerType.GetField("motion", flags).SetValue(controller, motion);
            Assert.IsTrue((bool)motionType.GetProperty("UpperBodyStreaming").GetValue(motion));
            ((double[])messageType.GetField("arm_pos").GetValue(command))[0] = .2;
            ControllerType.GetMethod("ApplyUpperBody").Invoke(controller, new object[] { command, false });
            MethodInfo track = ControllerType.GetMethod("UpdateArmPositionTracking", flags);
            track.Invoke(controller, new object[] { null });
            Assert.That(biases[0], Is.Zero, "Motion toward a new target is not static-load error.");
            var changed = (double[])ControllerType.GetField("armTargetChangedAt", flags).GetValue(controller);
            changed[0] = double.NegativeInfinity;
            ControllerType.GetMethod("ApplyUpperBody").Invoke(controller, new object[] { command, false });
            track.Invoke(controller, new object[] { null });
            Assert.Greater(biases[0], 0f, "A repeated stationary target must still compensate load.");
            motionType.GetField("lastUpper", flags).SetValue(motion, double.NegativeInfinity);
            ControllerType.GetField("lastArmCommandTime", flags).SetValue(controller, double.NegativeInfinity);
            Assert.IsFalse((bool)motionType.GetProperty("UpperBodyStreaming").GetValue(motion));
            ControllerType.GetMethod("FixedUpdate", flags).Invoke(controller, null);
            Assert.IsFalse((bool)ControllerType.GetField("armTimedOut", flags).GetValue(controller),
                "A finite SDK position trajectory must keep its admitted goal in upper-body mode.");
            Assert.Greater(arm.xDrive.target, .2f * Mathf.Rad2Deg);
            ControllerType.GetMethod("ClearCommands").Invoke(controller, new object[] { false });
            Assert.IsTrue((bool)ControllerType.GetField("armTimedOut", flags).GetValue(controller));
            Assert.That(arm.xDrive.target, Is.EqualTo(arm.jointPosition[0] * Mathf.Rad2Deg).Within(1e-5),
                "Explicit stop must still hold the measured pose.");
            ControllerType.GetMethod("FixedUpdate", flags).Invoke(controller, null);
            Assert.That(arm.xDrive.target, Is.EqualTo(arm.jointPosition[0] * Mathf.Rad2Deg).Within(1e-5),
                "An old position goal must not resume after an explicit stop.");
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }
}
