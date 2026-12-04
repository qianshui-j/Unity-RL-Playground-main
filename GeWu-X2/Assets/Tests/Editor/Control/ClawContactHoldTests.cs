using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class ClawContactHoldTests
{
    static readonly Type Type = System.Type.GetType(
        "NavigationSimulation.ClawContactHold, Assembly-CSharp", true);
    object hold;
    object body;

    [SetUp]
    public void SetUp()
    {
        hold = Activator.CreateInstance(Type, true);
        body = new object();
        Command(.1f);
    }

    void Command(float opening) => Type.GetMethod("Command").Invoke(hold, new object[] { opening });
    T Read<T>(string property) => (T)Type.GetProperty(property).GetValue(hold);
    void Observe(double time, object contact, float narrow = -24f, float wide = 10f,
        float effort = .9f, bool available = true, float targetSpeed = 10f) =>
        Type.GetMethod("Observe").Invoke(hold,
            new object[] { contact, available, narrow, wide, effort, time, 45f, 2f, targetSpeed });
    void Establish()
    {
        for (int i = 0; i <= 120; i++) Observe(1 + i * .005, body);
        Assert.IsTrue(Read<bool>("Holding"));
    }

    [Test]
    public void AsymmetricContactsKeepIndependentFixedPreloadReferences()
    {
        Establish();
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-22f).Within(.001));
        Assert.That(Read<float>("WideTarget"), Is.EqualTo(8f).Within(.001));
        Assert.IsTrue(Read<bool>("Ready"));
        Observe(1.605, body, -29f, 5f);
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-22f).Within(.001));
        Assert.That(Read<float>("WideTarget"), Is.EqualTo(8f).Within(.001));
        Assert.IsFalse(Read<bool>("Ready"));
    }

    [Test]
    public void RepeatedClosePacketsDoNotResetOrRelatchADriftingObject()
    {
        Establish();
        for (int i = 1; i <= 30; i++)
        {
            Command(.1f);
            Observe(1.6 + i * .005, body, -30f, 6f);
        }
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-22f).Within(.001));
        Assert.That(Read<float>("WideTarget"), Is.EqualTo(8f).Within(.001));
    }

    [Test]
    public void GradualOpeningCannotAccumulateInsideTheRepeatedCommandTolerance()
    {
        Establish();
        Command(.101f);
        Assert.IsTrue(Read<bool>("Holding"));
        Command(.102f);
        Command(.103f);
        Assert.IsFalse(Read<bool>("Holding"));
        Assert.IsFalse(Read<bool>("Ready"));
    }

    [TestCase(false)]
    [TestCase(true)]
    public void MissingOrDifferentBodyStopsChasingAndLatchesFault(bool different)
    {
        Establish();
        object contact = different ? new object() : null;
        Observe(1.61, contact);
        Assert.IsFalse(Read<bool>("Ready"));
        Observe(1.72, contact);
        Assert.IsTrue(Read<bool>("Fault"));
        Command(.1f);
        Observe(1.73, body);
        Assert.IsTrue(Read<bool>("Fault"));
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-22f).Within(.001));
    }

    [Test]
    public void ExplicitReleaseExitsHoldAndResetRemovesOldContact()
    {
        Establish();
        Command(.8f);
        Assert.IsFalse(Read<bool>("Holding"));
        Observe(1.7, body);
        Assert.IsFalse(Read<bool>("Holding"));
        Type.GetMethod("Reset").Invoke(hold, null);
        Assert.IsFalse(Read<bool>("Requested"));
        Assert.IsNull(Read<object>("Body"));
    }

    [TestCase(0f)]
    [TestCase(.01f)]
    public void ContactWithoutLoadNeverEntersHold(float effort)
    {
        for (int i = 0; i < 100; i++) Observe(1 + i * .005, body, effort: effort);
        Assert.IsFalse(Read<bool>("Holding"));
    }

    [Test]
    public void ZeroCommandSpeedCannotAdvancePreloadOrReportReady()
    {
        for (int i = 0; i < 200; i++) Observe(1 + i * .005, body, targetSpeed: 0f);
        Assert.IsTrue(Read<bool>("Holding"));
        Assert.IsFalse(Read<bool>("Ready"));
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-24f).Within(.001));
        Assert.That(Read<float>("WideTarget"), Is.EqualTo(10f).Within(.001));
    }

    [Test]
    public void InvalidSensorOrMeasurementCannotPublishReady()
    {
        Establish();
        Observe(1.61, body, available: false);
        Assert.IsTrue(Read<bool>("Fault"));
        Assert.IsFalse(Read<bool>("Ready"));
    }

    [Test]
    public void DuplicatePhysicalTimeCannotAdvancePreloadAndClockResetClearsIt()
    {
        Establish();
        Observe(1.6, body, -30f, 20f);
        Assert.IsTrue(Read<bool>("Ready"));
        Observe(.5, body);
        Assert.IsFalse(Read<bool>("Requested"));
        Assert.IsFalse(Read<bool>("Holding"));
    }

    [Test]
    public void EachJawPreloadRespectsRequestedOpeningAndDoesNotOpenAnOverclosedJaw()
    {
        for (int i = 0; i <= 120; i++) Observe(1 + i * .005, body, -5f, 3f);
        Assert.IsFalse(Read<bool>("Holding")); // Mean is already at the requested aperture.
        for (int i = 121; i <= 260; i++) Observe(1 + i * .005, body, -24f, 3f);
        Assert.That(Read<float>("WideTarget"), Is.EqualTo(3f).Within(.001));
        Assert.That(Read<float>("NarrowTarget"), Is.EqualTo(-22f).Within(.001));
    }

    [Test]
    public void ReleaseFromIndependentHoldOpensEachJawFromItsActualAngleWithFiniteTorque()
    {
        var root = new GameObject("Contact hold release articulation");
        try
        {
            root.AddComponent<ArticulationBody>().immovable = true;
            var type = System.Type.GetType("OmniHandGripperController, Assembly-CSharp", true);
            var controller = root.AddComponent(type);
            type.GetField("omniPickerOpenDegrees").SetValue(controller, 45f);
            object hand = type.GetField("rightHand").GetValue(controller);
            var jaws = new ArticulationBody[2];
            for (int i = 0; i < 2; i++)
            {
                var jaw = new GameObject(i == 0 ? "release narrow" : "release wide");
                jaw.transform.SetParent(root.transform);
                jaws[i] = jaw.AddComponent<ArticulationBody>();
                jaws[i].jointType = ArticulationJointType.RevoluteJoint;
                jointsField(i).SetValue(hand, jaws[i]);
            }
            jaws[0].jointPosition = new ArticulationReducedSpace(-24f * Mathf.Deg2Rad);
            jaws[1].jointPosition = new ArticulationReducedSpace(10f * Mathf.Deg2Rad);
            hold = type.GetMethod("ContactHold", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(controller, new object[] { true });
            Command(.1f);
            Establish();
            type.GetMethod("ConfigureClawDrive").Invoke(controller, new object[] { true, 3f, 12f, 12f, 1.4f });
            type.GetMethod("RequestContactHold").Invoke(controller, new object[] { true, .8f });
            type.GetMethod("SetRightClosure").Invoke(controller, new object[] { .2f, false });
            type.GetMethod("ApplyHandPose", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(controller, new object[] { hand, .2f, true });
            Assert.IsFalse(Read<bool>("Holding"));
            Assert.That(jaws[0].xDrive.target, Is.LessThanOrEqualTo(-24f));
            Assert.That(jaws[1].xDrive.target, Is.GreaterThanOrEqualTo(10f));
            Assert.That(jaws[0].xDrive.forceLimit, Is.EqualTo(1.4f).Within(.0001f));
            Assert.That(jaws[1].xDrive.forceLimit, Is.EqualTo(1.4f).Within(.0001f));

            FieldInfo jointsField(int index) => hand.GetType().GetField(
                index == 0 ? "pickerNarrowJaw" : "pickerWideJaw");
        }
        finally { UnityEngine.Object.DestroyImmediate(root); }
    }
}
