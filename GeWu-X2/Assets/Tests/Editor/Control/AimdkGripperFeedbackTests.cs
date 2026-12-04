using System;
using System.Collections;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class AimdkGripperFeedbackTests
{
    static Type Runtime(string name) => Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
    GameObject robot, item;
    Component narrow, wide;
    Collider narrowPad, widePad, shape;
    Rigidbody body;

    [SetUp]
    public void SetUp()
    {
        robot = new GameObject("SDK contact test robot");
        item = GameObject.CreatePrimitive(PrimitiveType.Cube);
        item.name = "Object without a competition target";
        item.transform.localScale = Vector3.one * .04f;
        body = item.AddComponent<Rigidbody>();
        shape = item.GetComponent<Collider>();
        narrow = Pad("L_hand_narrow3_Link", -.025f, out narrowPad);
        wide = Pad("L_hand_wide3_Link", .025f, out widePad);
        Physics.SyncTransforms();
        Evidence(narrow, narrowPad, shape, Vector3.left * .02f, Vector3.left);
        Evidence(wide, widePad, shape, Vector3.right * .02f, Vector3.right);
    }

    Component Pad(string name, float x, out Collider collider)
    {
        GameObject pad = GameObject.CreatePrimitive(PrimitiveType.Cube);
        pad.name = name;
        pad.transform.SetParent(robot.transform);
        pad.transform.localScale = new Vector3(.01f, .04f, .04f);
        pad.transform.localPosition = Vector3.right * x;
        collider = pad.GetComponent<Collider>();
        return (Component)Runtime("GripperJawContactSensor").GetMethod("Bind",
            BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, new object[] { pad.transform, robot.transform });
    }

    void Evidence(Component sensor, Collider pad, Collider other, Vector3 point, Vector3 normal)
    {
        Type type = sensor.GetType();
        type.GetField("sampledFixedTime", Private).SetValue(sensor, Time.fixedTimeAsDouble);
        var seeds = (IDictionary)type.GetField("contactSeeds", Private).GetValue(sensor);
        var normals = (IDictionary)type.GetField("contactNormals", Private).GetValue(sensor);
        seeds.Clear();
        normals.Clear();
        seeds.Add((pad, other), point);
        normals.Add((pad, other), sensor.transform.InverseTransformDirection(normal));
    }

    Rigidbody Observed() => (Rigidbody)narrow.GetType().GetMethod("OpposingBody", Private)
        .Invoke(narrow, new object[] { wide, null });

    [Test]
    public void OpposedContactsIdentifyBodyWithoutCompetitionTargetAndReuseSensors()
    {
        Assert.AreSame(body, Observed());
        object rebound = Runtime("GripperJawContactSensor").GetMethod("Bind",
            BindingFlags.Static | BindingFlags.NonPublic).Invoke(null,
                new object[] { narrow.transform, robot.transform });
        Assert.AreSame(narrow, rebound);
        Assert.AreEqual(1, narrow.GetComponents(Runtime("GripperJawContactSensor")).Length);
    }

    [Test]
    public void ContactsOnDifferentObjectsCannotBecomeACommonGrip()
    {
        var other = GameObject.CreatePrimitive(PrimitiveType.Cube);
        try
        {
            other.transform.localScale = Vector3.one * .04f;
            other.AddComponent<Rigidbody>();
            Physics.SyncTransforms();
            Evidence(wide, widePad, other.GetComponent<Collider>(), Vector3.right * .02f, Vector3.right);
            Assert.IsNull(Observed());
        }
        finally { UnityEngine.Object.DestroyImmediate(other); }
    }

    [Test]
    public void CompoundShapesOfTheSameBodyCanProvideOpposedContacts()
    {
        GameObject extra = GameObject.CreatePrimitive(PrimitiveType.Cube);
        extra.transform.SetParent(item.transform);
        extra.transform.localPosition = Vector3.zero;
        extra.transform.localScale = Vector3.one;
        Physics.SyncTransforms();
        Evidence(wide, widePad, extra.GetComponent<Collider>(), Vector3.right * .02f, Vector3.right);
        Assert.AreSame(body, Observed());
    }

    [TestCase("gap")]
    [TestCase("penetration")]
    [TestCase("normal")]
    [TestCase("stale")]
    [TestCase("truncated")]
    [TestCase("disabled")]
    public void InvalidCurrentGeometryOrContactEvidenceCannotConfirmGrip(string condition)
    {
        switch (condition)
        {
            case "gap": wide.transform.position += Vector3.right * .004f; break;
            case "penetration": narrow.transform.position += Vector3.right * .015f; break;
            case "normal": Evidence(wide, widePad, shape, Vector3.right * .02f, Vector3.left); break;
            case "stale": wide.GetType().GetField("sampledFixedTime", Private)
                .SetValue(wide, Time.fixedTime - 2 * Time.fixedDeltaTime); break;
            case "truncated": wide.GetType().GetField("truncated", Private).SetValue(wide, true); break;
            case "disabled": ((Behaviour)wide).enabled = false; break;
        }
        Physics.SyncTransforms();
        Assert.IsNull(Observed());
    }

    static object NewGrip() => Activator.CreateInstance(Runtime("ClawGripObservation"), true);
    static void Observe(object grip, Rigidbody current, double now, bool opening = false) =>
        grip.GetType().GetMethod("Observe").Invoke(grip, new object[] { current, now, .5d, opening });
    static bool Dropped(object grip) => (bool)grip.GetType().GetProperty("Dropped").GetValue(grip);

    [TestCase(.2f, .8f, .2d, 3d)]
    [TestCase(.8f, .2f, .2d, 3d)]
    [TestCase(.2761301f, .2761309f, .005d, .00016d)]
    [TestCase(.4f, .4f, .005d, 0d)]
    public void LogicalClawSpeedAgreesWithTheMeasuredOpeningTravel(
        float first, float second, double seconds, double expected)
    {
        object travel = Activator.CreateInstance(Runtime("ClawTravelObservation"), true);
        MethodInfo sample = travel.GetType().GetMethod("Sample");
        Assert.AreEqual(0d, sample.Invoke(travel, new object[] { first, 1d }));
        double speed = (double)sample.Invoke(travel, new object[] { second, 1d + seconds });
        Assert.That(speed, Is.EqualTo(expected).Within(.00002d));
    }

    [Test]
    public void RepeatedPhysicalSampleAndResetCannotFabricateAnotherVelocity()
    {
        object travel = Activator.CreateInstance(Runtime("ClawTravelObservation"), true);
        MethodInfo sample = travel.GetType().GetMethod("Sample");
        sample.Invoke(travel, new object[] { .2f, 1d });
        double speed = (double)sample.Invoke(travel, new object[] { .4f, 1.1d });
        Assert.AreEqual(speed, sample.Invoke(travel, new object[] { .4f, 1.1d }));
        travel.GetType().GetMethod("Reset").Invoke(travel, null);
        Assert.AreEqual(0d, sample.Invoke(travel, new object[] { .9f, 2d }));
        Assert.AreEqual(0d, sample.Invoke(travel, new object[] { .1f, .5d }));
    }

    [Test]
    public void InvalidFeedbackDiscardsOnlyThatHandsOldStagnationAndTravelHistory()
    {
        Type type = Runtime("AimdkArmHandController");
        Component controller = robot.AddComponent(type);
        type.GetField("grippers", Private).SetValue(controller, null);
        var progress = (float[])type.GetField("handProgressAt", Private).GetValue(controller);
        progress[0] = 1f;
        progress[1] = 9f;
        var travel = (Array)type.GetField("handTravel", Private).GetValue(controller);
        object left = travel.GetValue(0);
        left.GetType().GetMethod("Sample").Invoke(left, new object[] { .2f, 1d });
        left.GetType().GetMethod("Sample").Invoke(left, new object[] { .4f, 1.1d });
        type.GetMethod("FeedbackHandType", Private).Invoke(controller, new object[] { false });
        Assert.AreEqual(-1f, progress[0], "Recovery must establish a fresh stagnation interval.");
        Assert.AreEqual(9f, progress[1], "The other hand must retain its independent history.");
        Assert.AreEqual(0d, left.GetType().GetMethod("Sample").Invoke(left, new object[] { .9f, 2d }));
    }

    [Test]
    public void SensorFailureClearsGripInsteadOfReportingObjectDropAndCanRecover()
    {
        Type type = Runtime("AimdkArmHandController");
        Component controller = robot.AddComponent(type);
        object grip = ((Array)type.GetField("handGrips", Private).GetValue(controller)).GetValue(0);
        MethodInfo available = type.GetMethod("HandContactAvailable", Private);
        Assert.IsTrue((bool)available.Invoke(controller, new object[] { false }));
        Observe(grip, body, 0);
        ((Behaviour)wide).enabled = false;
        Assert.IsFalse((bool)available.Invoke(controller, new object[] { false }));
        Assert.IsFalse((bool)grip.GetType().GetProperty("HasGrip").GetValue(grip));
        Assert.IsFalse(Dropped(grip));
        ((Behaviour)wide).enabled = true;
        Assert.IsTrue((bool)available.Invoke(controller, new object[] { false }));
    }

    [Test]
    public void DestroyedPadRebindsToItsReplacementWithoutTheDiagnosticPublisher()
    {
        Type type = Runtime("AimdkArmHandController");
        Component controller = robot.AddComponent(type);
        UnityEngine.Object.DestroyImmediate(narrow.gameObject);
        narrow = Pad("L_hand_narrow3_Link", -.025f, out narrowPad);
        type.GetField("nextHandContactBind", Private).SetValue(controller, 0d);
        Assert.IsTrue((bool)type.GetMethod("HandContactAvailable", Private)
            .Invoke(controller, new object[] { false }));
        Assert.AreSame(narrow, ((Array)type.GetField("handContactSensors", Private)
            .GetValue(controller)).GetValue(0));
    }

    [Test]
    public void ReplacingAColliderOnTheSamePadRefreshesTheExistingSensor()
    {
        Type type = Runtime("AimdkArmHandController");
        Component controller = robot.AddComponent(type);
        UnityEngine.Object.DestroyImmediate(narrowPad);
        narrowPad = narrow.gameObject.AddComponent<BoxCollider>();
        type.GetField("nextHandContactBind", Private).SetValue(controller, 0d);
        Assert.IsTrue((bool)type.GetMethod("HandContactAvailable", Private)
            .Invoke(controller, new object[] { false }));
        Assert.AreSame(narrowPad, narrow.GetType().GetField("sensingCollider").GetValue(narrow));
        Assert.AreSame(narrow, ((Array)type.GetField("handContactSensors", Private)
            .GetValue(controller)).GetValue(0));
    }

    [Test]
    public void DropRequiresPriorGripAndContinuousLossAndStaysLatchedUntilCommand()
    {
        object grip = NewGrip();
        Observe(grip, null, 0);
        Observe(grip, null, 10);
        Assert.IsFalse(Dropped(grip));
        Observe(grip, body, 11);
        Observe(grip, null, 12);
        Observe(grip, null, 12.49);
        Assert.IsFalse(Dropped(grip));
        Observe(grip, body, 12.5);
        Observe(grip, null, 13);
        grip.GetType().GetMethod("Command").Invoke(grip, new object[] { false });
        Observe(grip, null, 13.5);
        Assert.IsTrue(Dropped(grip));
        Observe(grip, body, 14);
        Assert.IsTrue(Dropped(grip));
        grip.GetType().GetMethod("Command").Invoke(grip, new object[] { false });
        Assert.IsFalse(Dropped(grip));
    }

    [Test]
    public void CommandedReleaseResetAndTheOtherHandDoNotGenerateADrop()
    {
        object left = NewGrip(), right = NewGrip();
        Observe(left, body, 0);
        Observe(right, body, 0);
        left.GetType().GetMethod("Command").Invoke(left, new object[] { true });
        Observe(left, body, 1, true);
        Observe(left, null, 2);
        Observe(right, body, 2);
        Assert.IsFalse(Dropped(left));
        Assert.IsFalse(Dropped(right));
        Observe(right, null, 3);
        Observe(right, null, 3.5);
        Assert.IsTrue(Dropped(right));
        Assert.IsFalse(Dropped(left));
        right.GetType().GetMethod("Reset").Invoke(right, null);
        Assert.IsFalse(Dropped(right));
        Assert.IsNull(right.GetType().GetProperty("Body").GetValue(right));
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(robot);
        UnityEngine.Object.DestroyImmediate(item);
    }
}
