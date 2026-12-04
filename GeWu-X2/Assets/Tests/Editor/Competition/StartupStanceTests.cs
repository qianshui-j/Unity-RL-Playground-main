using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class StartupStanceTests
{
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.Static | BindingFlags.NonPublic;

    [TestCase(0f, 0f, 0f, 0f, true)]
    [TestCase(0.019f, 0.049f, 4f, 0.04f, true)]
    [TestCase(0.0005f, 0.001f, 0.13f, 0.025f, true)]
    [TestCase(0.0005f, 0.001f, 0.13f, 0.055f, false)]
    [TestCase(0.02f, 0f, 0f, 0f, false)]
    [TestCase(0f, 0.05f, 0f, 0f, false)]
    [TestCase(0f, 0f, 5f, 0f, false)]
    [TestCase(0f, 0f, 0f, 0.05f, false)]
    [TestCase(float.NaN, 0f, 0f, 0f, false)]
    [TestCase(0f, 0f, 0f, float.PositiveInfinity, false)]
    public void UnityOwnsTheStableRootAdmission(
        float speed, float angularSpeed, float tilt, float heightDrop, bool expected)
    {
        Type type = Type.GetType(
            "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        bool actual = (bool)type.GetMethod("StableRoot", Private).Invoke(null,
            new object[] { Vector3.forward * speed, Vector3.up * angularSpeed, tilt, heightDrop });
        Assert.That(actual, Is.EqualTo(expected));
    }

    [Test]
    public void StartupAndResetDoNotPublishReadyBeforePhysicsSettles()
    {
        GameObject host = new GameObject("Startup stance test");
        host.SetActive(false);
        try
        {
            Type type = Type.GetType(
                "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
            Component runtime = host.AddComponent(type);
            Assert.That(type.GetProperty("State").GetValue(runtime).ToString(), Is.EqualTo("Resetting"));
            MethodInfo reset = type.GetMethod("ResetEpisode", Private);
            object request = Activator.CreateInstance(reset.GetParameters()[0].ParameterType);
            reset.Invoke(runtime, new[] { request });
            Assert.That(type.GetProperty("State").GetValue(runtime).ToString(), Is.EqualTo("Resetting"));
            type.GetMethod("FixedUpdate", Private).Invoke(runtime, null);
            Assert.That(type.GetProperty("State").GetValue(runtime).ToString(), Is.EqualTo("Resetting"));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void StartRejectsAReadyLabelWithoutAStablePhysicalRobot()
    {
        GameObject host = new GameObject("Start admission test");
        host.SetActive(false);
        try
        {
            Type type = Type.GetType(
                "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
            Component runtime = host.AddComponent(type);
            type.GetField("<State>k__BackingField", Private).SetValue(runtime,
                Enum.Parse(type.GetNestedType("RuntimeState"), "Ready"));
            MethodInfo start = type.GetMethod("StartEpisode", Private);
            object request = Activator.CreateInstance(start.GetParameters()[0].ParameterType);
            object response = start.Invoke(runtime, new[] { request });
            Assert.That((bool)response.GetType().GetField("success").GetValue(response), Is.False);
            Assert.That(type.GetProperty("State").GetValue(runtime).ToString(), Is.EqualTo("Ready"));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void ResetHeightUsesTheStandingPoseInsteadOfThePreviousCollapsedTransform()
    {
        GameObject host = new GameObject("Reset height test");
        host.SetActive(false);
        host.transform.position = new Vector3(0f, 0.2f, 0f);
        try
        {
            Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
            Component gait = host.AddComponent(gaitType);
            gaitType.GetField("initialRootPosition", Private).SetValue(gait, new Vector3(0f, 0.7f, 0f));
            Type modeType = Type.GetType("NavigationSimulation.AimdkMotionController, Assembly-CSharp", true);
            Component mode = host.AddComponent(modeType);
            modeType.GetField("gait", Private).SetValue(mode, gait);
            modeType.GetField("root", Private).SetValue(mode, host.AddComponent<ArticulationBody>());
            modeType.GetMethod("ResetForEpisode").Invoke(mode, null);
            Assert.That((float)modeType.GetField("initialHeight", Private).GetValue(mode), Is.EqualTo(0.7f));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [TestCase(0f)]
    [TestCase(70f)]
    public void DiagnosticYawUsesTheStoredStandingRotation(float initialYaw)
    {
        Type type = Type.GetType(
            "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        Quaternion rotation = (Quaternion)type.GetMethod("BenchResetRotation", Private).Invoke(
            null, new object[] { Quaternion.Euler(0f, initialYaw, 0f), 1.2d });
        Vector3 forward = rotation * Vector3.forward;
        Assert.That(Mathf.Atan2(-forward.x, forward.z), Is.EqualTo(1.2f).Within(0.00001f));
        Assert.That(Vector3.Angle(rotation * Vector3.up, Vector3.up), Is.LessThan(0.001f));
    }
}
