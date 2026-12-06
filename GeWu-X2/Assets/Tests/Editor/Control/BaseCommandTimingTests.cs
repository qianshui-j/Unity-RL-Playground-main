using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

public class BaseCommandTimingTests
{
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;

    [TestCase(true, 28, false, 0f)]
    [TestCase(true, 58, false, 0f)]
    [TestCase(true, 0, true, 0f)]
    [TestCase(false, 28, true, 0f)]
    [TestCase(true, 0, false, -0.3f)]
    [TestCase(true, 30, true, -0.3f)]
    [TestCase(true, 30, false, 0.3f)]
    [TestCase(true, 0, true, 0.3f)]
    public void ExplicitNavigationStopSelectsSupportWithoutChangingTheGait(
        bool fullCycle, int phase, bool expectedHold, float previousLateral)
    {
        GameObject host = new GameObject("Navigation support stop test");
        host.SetActive(false);
        host.AddComponent<ArticulationBody>();
        Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component gait = host.AddComponent(gaitType);
        Component receiver = host.AddComponent(type);
        try
        {
            gaitType.GetField("competitionMode").SetValue(gait, true);
            gaitType.GetField("halfCycleSteps", Private).SetValue(gait, 30);
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, phase);
            gaitType.GetField("vr").SetValue(gait, 0.1f);
            type.GetField("locomotionAgent").SetValue(receiver, gait);
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);
            type.GetField("fullCycleNavigationStop").SetValue(receiver, fullCycle);
            type.GetField("rosLateralVelocity", Private).SetValue(receiver, previousLateral);
            object control = type.GetField("control", Private).GetValue(receiver);
            control.GetType().GetMethod("Configure").Invoke(control, new object[] { 1001, "test", 10, 10000 });
            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            object message = Activator.CreateInstance(messageType);
            messageType.GetField("source").SetValue(message, "test");
            object header = messageType.GetField("header").GetValue(message);
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            header.GetType().GetField("stamp").SetValue(header, now);
            double rosNow = Convert.ToDouble(now.GetType().GetField("sec").GetValue(now)) +
                Convert.ToDouble(now.GetType().GetField("nanosec").GetValue(now)) * 1e-9;
            messageType.GetField("forward_velocity").SetValue(message, 0.1d);
            Assert.IsTrue((bool)control.GetType().GetMethod("Receive").Invoke(control,
                new object[] { message, Time.realtimeSinceStartupAsDouble, rosNow, 0.5d }));
            messageType.GetField("forward_velocity").SetValue(message, 0d);
            Assert.IsTrue((bool)control.GetType().GetMethod("Receive").Invoke(control,
                new object[] { message, Time.realtimeSinceStartupAsDouble, rosNow, 0.5d }));
            type.GetMethod("FixedUpdate", Private).Invoke(receiver, null);
            Assert.AreEqual(expectedHold, gaitType.GetField("stationaryHold", Private).GetValue(gait));
            Assert.AreEqual(0f, gaitType.GetField("vr").GetValue(gait));
            Assert.AreEqual(phase, gaitType.GetProperty("CurrentGaitPhase").GetValue(gait));
            // Revocation zeros the command immediately, but keeps physical
            // balance until the gait can safely complete its own parking stop.
            gaitType.GetField("stationaryHold", Private).SetValue(gait, false);
            type.GetMethod("StopLocomotion", Private).Invoke(receiver, null);
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            Assert.IsTrue((bool)gaitType.GetField("stationaryStopRequested", Private).GetValue(gait));
            Assert.AreEqual(0f, gaitType.GetField("vr").GetValue(gait));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [TestCase(1.2f, 0f, 0f, 1.2f, 0f, 0f, false)]
    [TestCase(-1f, 0f, 0f, -1f, 0f, 0f, false)]
    [TestCase(1.3f, 0f, 0f, 1.2f, 0f, 0f, true)]
    [TestCase(-1.1f, 0f, 0f, -1f, 0f, 0f, true)]
    [TestCase(0f, 1f, 0f, 0f, 1f, 0f, false)]
    [TestCase(0f, -1f, 0f, 0f, -1f, 0f, false)]
    [TestCase(0f, 1.1f, 0f, 0f, 1f, 0f, true)]
    [TestCase(0f, -1.1f, 0f, 0f, -1f, 0f, true)]
    [TestCase(0f, 0f, 1f, 0f, 0f, 1f, false)]
    [TestCase(0f, 0f, -1f, 0f, 0f, -1f, false)]
    [TestCase(0f, 0f, 1.1f, 0f, 0f, 1f, true)]
    [TestCase(0f, 0f, -1.1f, 0f, 0f, -1f, true)]
    [TestCase(1.2f, -1f, 1f, 1.2f, -1f, 1f, false)]
    [TestCase(0.6f, 0.3f, 0.8f, 0.6f, 0.3f, 0.8f, false)]
    [TestCase(0.08f, 0.03f, 0.02f, 0.08f, 0.03f, 0.02f, false)]
    public void TargetVelocityUsesAsymmetricForwardAndFullLateralAngularBounds(
        float requestedForward, float requestedLateral, float requestedAngular,
        float expectedForward, float expectedLateral, float expectedAngular, bool unsafeExpected)
    {
        GameObject host = new GameObject("Navigation speed envelope test");
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component receiver = host.AddComponent(type);
        try
        {
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);
            object control = type.GetField("control", Private).GetValue(receiver);
            control.GetType().GetMethod("Configure").Invoke(
                control, new object[] { 1001, "test", 10, 10000 });
            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            object message = Activator.CreateInstance(messageType);
            messageType.GetField("source").SetValue(message, "test");
            messageType.GetField("forward_velocity").SetValue(message, (double)requestedForward);
            messageType.GetField("lateral_velocity").SetValue(message, (double)requestedLateral);
            messageType.GetField("angular_velocity").SetValue(message, (double)requestedAngular);
            object header = messageType.GetField("header").GetValue(message);
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod(
                "Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            header.GetType().GetField("stamp").SetValue(header, now);
            receive.Invoke(receiver, new[] { message });
            if (unsafeExpected)
            {
                LogAssert.Expect(LogType.Warning,
                    $"[BaseSafety] Hard command: velocity=({requestedForward:F3}, " +
                    $"{requestedLateral:F3}, {requestedAngular:F3}), hardAcceleration=False.");
            }
            MethodInfo tick = type.GetMethod("FixedUpdate", Private);
            int steps = Mathf.CeilToInt(3f / Time.fixedDeltaTime) + 1;
            for (int index = 0; index < steps; index++)
                tick.Invoke(receiver, null);
            Vector3 applied = (Vector3)type.GetProperty("RequestedMotion").GetValue(receiver);
            Assert.That(applied.x, Is.EqualTo(expectedForward).Within(1e-5f));
            Assert.That(applied.y, Is.EqualTo(expectedLateral).Within(1e-5f));
            Assert.That(applied.z, Is.EqualTo(expectedAngular).Within(1e-5f));
            Assert.AreEqual(unsafeExpected,
                type.GetProperty("PersistentUnsafeCommand").GetValue(receiver));
            float unsafeSeconds = (float)type.GetProperty("UnsafeCommandSeconds").GetValue(receiver);
            Assert.AreEqual(unsafeExpected, unsafeSeconds > 0f);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void BuildSceneUsesNewBoundsAndPreservesItsExistingGaitDeadband()
    {
        const string path = "Assets/Scenes/ElderCareSimulation.unity";
        var scene = UnityEngine.SceneManagement.SceneManager.GetSceneByPath(path);
        bool opened = !scene.isLoaded;
        if (opened)
            scene = UnityEditor.SceneManagement.EditorSceneManager.OpenScene(
                path, UnityEditor.SceneManagement.OpenSceneMode.Additive);
        Type receiverType = Type.GetType(
            "NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        try
        {
            Component receiver = null;
            foreach (GameObject root in scene.GetRootGameObjects())
            {
                receiver = root.GetComponentInChildren(receiverType, true);
                if (receiver != null) break;
            }
            Assert.IsNotNull(receiver);
            Assert.AreEqual(1.2f, receiverType.GetField("maxForwardSpeed").GetValue(receiver));
            Assert.AreEqual(1f, receiverType.GetField("maxReverseSpeed").GetValue(receiver));
            Assert.AreEqual(1f, receiverType.GetField("maxLateralSpeed").GetValue(receiver));
            Assert.AreEqual(1f, receiverType.GetField("maxAngularSpeed").GetValue(receiver));
            object gait = receiverType.GetField("locomotionAgent").GetValue(receiver);
            Assert.IsNotNull(gait);
            Assert.AreEqual(0.01f, gait.GetType().GetField("standCommandDeadband").GetValue(gait));
        }
        finally
        {
            if (opened) UnityEditor.SceneManagement.EditorSceneManager.CloseScene(scene, true);
        }
    }

    [TestCase(0.04, false)]
    [TestCase(0.40, true)]
    public void BatchedDeliveryUsesSourceIntervalAndStillRejectsUnsafeAcceleration(double change, bool unsafeExpected)
    {
        GameObject host = new GameObject("Command timing test");
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component receiver = host.AddComponent(type);
        try
        {
            object control = type.GetField("control", Private).GetValue(receiver);
            control.GetType().GetMethod("Configure").Invoke(control, new object[] { 1001, "test", 10, 500 });
            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            Type timeType = now.GetType();
            double seconds = Convert.ToDouble(timeType.GetField("sec").GetValue(now)) +
                Convert.ToDouble(timeType.GetField("nanosec").GetValue(now)) * 1e-9;
            for (int i = 0; i < 2; i++)
            {
                object message = Activator.CreateInstance(messageType);
                messageType.GetField("source").SetValue(message, "test");
                messageType.GetField("angular_velocity").SetValue(message, i == 0 ? 0.0 : change);
                object header = messageType.GetField("header").GetValue(message);
                object stamp = header.GetType().GetField("stamp").GetValue(header);
                double sent = seconds - 0.2 + i * 0.1;
                timeType.GetField("sec").SetValue(stamp, (int)Math.Floor(sent));
                timeType.GetField("nanosec").SetValue(stamp, (uint)((sent - Math.Floor(sent)) * 1e9));
                receive.Invoke(receiver, new[] { message });
            }
            Assert.IsTrue((bool)type.GetField("hasPreviousReceivedCommand", Private).GetValue(receiver));
            Assert.AreEqual(unsafeExpected, type.GetField("receivedHardAccelerationUnsafe", Private).GetValue(receiver));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [TestCase(0.3f, 0f, 0f, 15, 0, 30)]
    [TestCase(0f, 0f, 0.3f, 15, 0, 30)]
    [TestCase(0f, -0.3f, 0f, 15, 30, 0)]
    [TestCase(0f, 0.3f, 0f, 15, 0, 30)]
    public void ExplicitStopClearsVelocityCacheAcrossEarlyReturnAndSourceExpiration(
        float forward, float lateral, float angular,
        int initialPhase, int expectedSupportPhase, int oppositeSupportPhase)
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject host = new GameObject("Explicit stop expiry regression test");
        host.SetActive(false);
        host.AddComponent<ArticulationBody>();
        Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component gait = host.AddComponent(gaitType);
        Component receiver = host.AddComponent(type);
        try
        {
            gaitType.GetField("competitionMode").SetValue(gait, true);
            gaitType.GetField("halfCycleSteps", Private).SetValue(gait, 30);
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, initialPhase);
            type.GetField("locomotionAgent").SetValue(receiver, gait);
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);
            type.GetField("fullCycleNavigationStop").SetValue(receiver, true);
            type.GetField("directionalLateralSupportStop").SetValue(receiver, true);

            object control = type.GetField("control", Private).GetValue(receiver);
            MethodInfo configure = control.GetType().GetMethod("Configure");
            MethodInfo controlReceive = control.GetType().GetMethod("Receive");
            MethodInfo hasActive = control.GetType().GetMethod("HasActiveCommand");
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1001, "test", 10, 1000 }));

            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            double rosNow = Convert.ToDouble(now.GetType().GetField("sec").GetValue(now)) +
                Convert.ToDouble(now.GetType().GetField("nanosec").GetValue(now)) * 1e-9;

            object message = CreateVelocityMessage(messageType, "test", rosNow - 0.2, forward, lateral, angular);
            double motionWallTime = Time.realtimeSinceStartupAsDouble - 0.5;
            Assert.IsTrue((bool)controlReceive.Invoke(control, new object[] { message, motionWallTime, rosNow, 0.5d }));

            MethodInfo tick = type.GetMethod("FixedUpdate", Private);
            int rampSteps = Mathf.CeilToInt(0.15f / Time.fixedDeltaTime) + 1;
            for (int i = 0; i < rampSteps; i++)
                tick.Invoke(receiver, null);

            Vector3 movingCache = (Vector3)type.GetProperty("RequestedMotion").GetValue(receiver);
            Assert.That(movingCache.magnitude, Is.GreaterThan(0.02f));
            Assert.That(
                Mathf.Max(
                    Mathf.Abs((float)gaitType.GetField("vr").GetValue(gait)),
                    Mathf.Abs((float)gaitType.GetField("vd").GetValue(gait)),
                    Mathf.Abs((float)gaitType.GetField("wr").GetValue(gait))),
                Is.GreaterThan(0.02f));

            // Send valid zero while the input source is still active; the phase
            // is not yet at the required support boundary so FixedUpdate returns early.
            object stopMessage = CreateVelocityMessage(messageType, "test", rosNow - 0.1, 0d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { stopMessage, Time.realtimeSinceStartupAsDouble, rosNow, 0.5d }));
            Assert.IsTrue((bool)hasActive.Invoke(control,
                new object[] { Time.realtimeSinceStartupAsDouble, double.PositiveInfinity }));

            tick.Invoke(receiver, null);
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);

            // Expire the input source during the support-phase wait without refreshing it.
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1002, "test", 10, 100 }));
            Assert.IsFalse((bool)hasActive.Invoke(control,
                new object[] { Time.realtimeSinceStartupAsDouble, double.PositiveInfinity }));

            int[] waitPhases = new[]
            {
                initialPhase,
                (initialPhase + 5) % 60,
                oppositeSupportPhase,
                (expectedSupportPhase + 58) % 60
            };
            foreach (int phase in waitPhases)
            {
                gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, phase);
                for (int step = 0; step < 3; step++)
                {
                    tick.Invoke(receiver, null);
                    Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait),
                        $"Should not settle early at phase {phase}.");
                    AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
                }
            }

            // Reaching the recorded support phase settles the gait even after source expiry.
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, expectedSupportPhase);
            tick.Invoke(receiver, null);
            Assert.IsTrue((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);

            for (int step = 0; step < 3; step++)
            {
                tick.Invoke(receiver, null);
                Assert.IsTrue((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
                AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
            }

            // A new valid non-zero command resumes motion normally.
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1002, "test", 10, 10000 }));
            object resumeMessage = CreateVelocityMessage(messageType, "test", rosNow, 0.2d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { resumeMessage, Time.realtimeSinceStartupAsDouble, rosNow, 0.5d }));

            int resumeSteps = Mathf.CeilToInt(0.1f / Time.fixedDeltaTime) + 1;
            for (int i = 0; i < resumeSteps; i++)
                tick.Invoke(receiver, null);

            Vector3 resumedCache = (Vector3)type.GetProperty("RequestedMotion").GetValue(receiver);
            Assert.That(resumedCache.x, Is.GreaterThan(0.01f));
            Assert.That((float)gaitType.GetField("vr").GetValue(gait), Is.GreaterThan(0.01f));
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void ExplicitStopWaitingForPhysicalParkingKeepsZeroAfterSourceExpiration()
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject root = new GameObject("Physical stop root");
        GameObject host = new GameObject("Physical stop expiry test");
        host.SetActive(false);
        ArticulationBody body = root.AddComponent<ArticulationBody>();
        Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component gait = host.AddComponent(gaitType);
        Component receiver = host.AddComponent(type);
        try
        {
            gaitType.GetField("body", Private).SetValue(gait, root.transform);
            gaitType.GetField("articulationBodies", Private).SetValue(gait, new[] { body });
            gaitType.GetField("competitionMode").SetValue(gait, true);
            gaitType.GetField("freezeStationaryRoot").SetValue(gait, false);
            gaitType.GetField("halfCycleSteps", Private).SetValue(gait, 30);
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, 0);
            gaitType.GetField("gaitAmplitude", Private).SetValue(gait, 40f);
            type.GetField("locomotionAgent").SetValue(receiver, gait);
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);
            type.GetField("fullCycleNavigationStop").SetValue(receiver, true);

            object control = type.GetField("control", Private).GetValue(receiver);
            MethodInfo configure = control.GetType().GetMethod("Configure");
            MethodInfo controlReceive = control.GetType().GetMethod("Receive");
            MethodInfo hasActive = control.GetType().GetMethod("HasActiveCommand");
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1001, "test", 10, 1000 }));

            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            double rosNow = Convert.ToDouble(now.GetType().GetField("sec").GetValue(now)) +
                Convert.ToDouble(now.GetType().GetField("nanosec").GetValue(now)) * 1e-9;

            object moveMessage = CreateVelocityMessage(messageType, "test", rosNow - 0.2, 0.3d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { moveMessage, Time.realtimeSinceStartupAsDouble - 0.5, rosNow, 0.5d }));

            MethodInfo tick = type.GetMethod("FixedUpdate", Private);
            int rampSteps = Mathf.CeilToInt(0.15f / Time.fixedDeltaTime) + 1;
            for (int i = 0; i < rampSteps; i++)
                tick.Invoke(receiver, null);

            object stopMessage = CreateVelocityMessage(messageType, "test", rosNow - 0.1, 0d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { stopMessage, Time.realtimeSinceStartupAsDouble, rosNow, 0.5d }));

            // At phase 0, SettleGaitAtSupportPhase still returns false while gaitAmplitude > 1.
            tick.Invoke(receiver, null);
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);

            // Source expires before physical settling completes.
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1002, "test", 10, 100 }));
            Assert.IsFalse((bool)hasActive.Invoke(control,
                new object[] { Time.realtimeSinceStartupAsDouble, double.PositiveInfinity }));

            for (int step = 0; step < 5; step++)
            {
                tick.Invoke(receiver, null);
                Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
                AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
            }

            // Once amplitude and physical velocity settle, parking completes cleanly.
            gaitType.GetField("gaitAmplitude", Private).SetValue(gait, 0f);
            body.velocity = Vector3.zero;
            body.angularVelocity = Vector3.zero;
            tick.Invoke(receiver, null);
            Assert.IsTrue((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(root);
        }
    }

    [Test]
    public void SourceExpirationWithoutExplicitStopPreservesDecelerationRamp()
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject host = new GameObject("Timeout deceleration preservation test");
        host.SetActive(false);
        host.AddComponent<ArticulationBody>();
        Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component gait = host.AddComponent(gaitType);
        Component receiver = host.AddComponent(type);
        try
        {
            gaitType.GetField("competitionMode").SetValue(gait, true);
            gaitType.GetField("halfCycleSteps", Private).SetValue(gait, 30);
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, 15);
            type.GetField("locomotionAgent").SetValue(receiver, gait);
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);

            object control = type.GetField("control", Private).GetValue(receiver);
            MethodInfo configure = control.GetType().GetMethod("Configure");
            MethodInfo controlReceive = control.GetType().GetMethod("Receive");
            MethodInfo hasActive = control.GetType().GetMethod("HasActiveCommand");
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1001, "test", 10, 1000 }));

            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            double rosNow = Convert.ToDouble(now.GetType().GetField("sec").GetValue(now)) +
                Convert.ToDouble(now.GetType().GetField("nanosec").GetValue(now)) * 1e-9;

            object moveMessage = CreateVelocityMessage(messageType, "test", rosNow - 0.1, 0.4d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { moveMessage, Time.realtimeSinceStartupAsDouble - 0.5, rosNow, 0.5d }));

            MethodInfo tick = type.GetMethod("FixedUpdate", Private);
            int rampSteps = Mathf.CeilToInt(0.3f / Time.fixedDeltaTime) + 1;
            for (int i = 0; i < rampSteps; i++)
                tick.Invoke(receiver, null);

            float speedBeforeTimeout = ((Vector3)type.GetProperty("RequestedMotion").GetValue(receiver)).x;
            float maxForwardAcc = (float)type.GetField("maxForwardAcceleration").GetValue(receiver);
            Assert.That(speedBeforeTimeout, Is.GreaterThan(0.1f));

            // Lose the input source during normal walking without sending an explicit zero.
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1002, "test", 10, 100 }));
            Assert.IsFalse((bool)hasActive.Invoke(control,
                new object[] { Time.realtimeSinceStartupAsDouble, double.PositiveInfinity }));

            tick.Invoke(receiver, null);
            float expectedNext = Mathf.MoveTowards(
                speedBeforeTimeout, 0f, maxForwardAcc * Time.fixedDeltaTime);
            Assert.That(expectedNext, Is.GreaterThan(0.01f));
            Assert.That(((Vector3)type.GetProperty("RequestedMotion").GetValue(receiver)).x,
                Is.EqualTo(expectedNext).Within(1e-5f));
            Assert.That((float)gaitType.GetField("vr").GetValue(gait),
                Is.EqualTo(expectedNext).Within(1e-5f));
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));

            int stopSteps = Mathf.CeilToInt(speedBeforeTimeout / (maxForwardAcc * Time.fixedDeltaTime)) + 2;
            for (int i = 0; i < stopSteps; i++)
                tick.Invoke(receiver, null);

            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void ValidZeroAcceptedViaReceiveVelocityRightAfterExpiryStillStopsImmediately()
    {
        float initialStep = Time.fixedDeltaTime;
        GameObject receiverHost = new GameObject("ReceiveVelocity stop receiver");
        GameObject gaitHost = new GameObject("ReceiveVelocity stop gait");
        gaitHost.SetActive(false);
        gaitHost.AddComponent<ArticulationBody>();
        Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
        Type type = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Component gait = gaitHost.AddComponent(gaitType);
        Component receiver = receiverHost.AddComponent(type);
        try
        {
            gaitType.GetField("competitionMode").SetValue(gait, true);
            gaitType.GetField("halfCycleSteps", Private).SetValue(gait, 30);
            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, 15);
            type.GetField("locomotionAgent").SetValue(receiver, gait);
            type.GetField("sensorInitializationHoldSeconds").SetValue(receiver, 0f);
            type.GetField("fullCycleNavigationStop").SetValue(receiver, true);

            object control = type.GetField("control", Private).GetValue(receiver);
            MethodInfo configure = control.GetType().GetMethod("Configure");
            MethodInfo controlReceive = control.GetType().GetMethod("Receive");
            MethodInfo hasActive = control.GetType().GetMethod("HasActiveCommand");
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1001, "test", 10, 1000 }));

            MethodInfo receive = type.GetMethod("ReceiveVelocity", Private);
            Type messageType = receive.GetParameters()[0].ParameterType;
            Type clockType = Type.GetType("NavigationSimulation.RosTime, Assembly-CSharp", true);
            object now = clockType.GetMethod("Now", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
            double rosNow = Convert.ToDouble(now.GetType().GetField("sec").GetValue(now)) +
                Convert.ToDouble(now.GetType().GetField("nanosec").GetValue(now)) * 1e-9;

            object moveMessage = CreateVelocityMessage(messageType, "test", rosNow - 0.1, 0.3d, 0d, 0d);
            Assert.IsTrue((bool)controlReceive.Invoke(control,
                new object[] { moveMessage, Time.realtimeSinceStartupAsDouble - 0.5, rosNow, 0.5d }));

            MethodInfo tick = type.GetMethod("FixedUpdate", Private);
            int rampSteps = Mathf.CeilToInt(0.15f / Time.fixedDeltaTime) + 1;
            for (int i = 0; i < rampSteps; i++)
                tick.Invoke(receiver, null);
            Assert.That(((Vector3)type.GetProperty("RequestedMotion").GetValue(receiver)).x, Is.GreaterThan(0.02f));

            // Source expires right before FixedUpdate, while ReceiveVelocity accepts a valid zero.
            Assert.IsTrue((bool)configure.Invoke(control, new object[] { 1002, "test", 10, 100 }));
            Assert.IsFalse((bool)hasActive.Invoke(control,
                new object[] { Time.realtimeSinceStartupAsDouble, double.PositiveInfinity }));

            object stopMessage = CreateVelocityMessage(messageType, "test", rosNow, 0d, 0d, 0d);
            receive.Invoke(receiver, new[] { stopMessage });

            tick.Invoke(receiver, null);
            Assert.IsFalse((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);

            gaitType.GetField("gaitPhaseStep", Private).SetValue(gait, 0);
            tick.Invoke(receiver, null);
            Assert.IsTrue((bool)gaitType.GetField("stationaryHold", Private).GetValue(gait));
            AssertZeroCacheAndGaitInput(type, receiver, gaitType, gait);
        }
        finally
        {
            Time.fixedDeltaTime = initialStep;
            UnityEngine.Object.DestroyImmediate(receiverHost);
            UnityEngine.Object.DestroyImmediate(gaitHost);
        }
    }

    static object CreateVelocityMessage(
        Type messageType, string source, double rosSeconds,
        double forward, double lateral, double angular)
    {
        object message = Activator.CreateInstance(messageType);
        messageType.GetField("source").SetValue(message, source);
        messageType.GetField("forward_velocity").SetValue(message, forward);
        messageType.GetField("lateral_velocity").SetValue(message, lateral);
        messageType.GetField("angular_velocity").SetValue(message, angular);
        object header = messageType.GetField("header").GetValue(message);
        object stamp = header.GetType().GetField("stamp").GetValue(header);
        int sec = (int)Math.Floor(rosSeconds);
        uint nanosec = (uint)Math.Max(0d, Math.Round((rosSeconds - sec) * 1e9));
        if (nanosec >= 1000000000u)
        {
            sec += 1;
            nanosec -= 1000000000u;
        }
        stamp.GetType().GetField("sec").SetValue(stamp, sec);
        stamp.GetType().GetField("nanosec").SetValue(stamp, nanosec);
        return message;
    }

    static void AssertZeroCacheAndGaitInput(
        Type receiverType, Component receiver, Type gaitType, Component gait)
    {
        Assert.AreEqual(Vector3.zero, (Vector3)receiverType.GetProperty("RequestedMotion").GetValue(receiver));
        Assert.AreEqual(0f, (float)receiverType.GetField("rosLinearVelocity", Private).GetValue(receiver));
        Assert.AreEqual(0f, (float)receiverType.GetField("rosLateralVelocity", Private).GetValue(receiver));
        Assert.AreEqual(0f, (float)receiverType.GetField("rosAngularVelocity", Private).GetValue(receiver));
        Assert.AreEqual(0f, (float)gaitType.GetField("vr").GetValue(gait));
        Assert.AreEqual(0f, (float)gaitType.GetField("vd").GetValue(gait));
        Assert.AreEqual(0f, (float)gaitType.GetField("wr").GetValue(gait));
    }
}
