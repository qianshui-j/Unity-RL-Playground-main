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
}
