using System;
using System.Reflection;
using NUnit.Framework;

public class NavigationArmPoseTests
{
    static readonly Type Controller = Type.GetType(
        "NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);

    static float Swing(float forward, float lateral, float amplitude, int phase) =>
        (float)Controller.GetMethod("NavigationSwing").Invoke(null,
            new object[] { forward, lateral, amplitude, phase });

    [Test]
    public void StationaryAndSettledGaitHaveNoArmSwing()
    {
        for (int phase = 0; phase <= 60; phase++)
        {
            Assert.That(Swing(0f, 0f, 40f, phase), Is.Zero);
            Assert.That(Swing(.2f, 0f, 0f, phase), Is.Zero);
        }
    }

    [Test]
    public void LocomotionNeverAddsAShoulderSwing()
    {
        for (int phase = 0; phase <= 100; phase++)
            foreach (float forward in new[] { -.2f, 0f, .1f, .2f })
                Assert.That(Swing(forward, .1f, 40f, phase), Is.Zero);
    }

    [Test]
    public void StoppingControlClearsNativeArmTrackingBeforeNextOwner()
    {
        var root = new UnityEngine.GameObject("Navigation arm cancellation");
        root.SetActive(false);
        try
        {
            var component = root.AddComponent(Controller);
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            Controller.GetField("armTimedOut", flags).SetValue(component, false);
            Controller.GetMethod("ClearCommands").Invoke(component, new object[] { false });
            Assert.That(Controller.GetField("armTimedOut", flags).GetValue(component), Is.True);
        }
        finally { UnityEngine.Object.DestroyImmediate(root); }
    }
}
