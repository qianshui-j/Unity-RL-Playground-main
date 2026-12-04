using System;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class FrictionGraspTests
{
    [Test]
    public void StoppedContactRetainsClosingDemandWithinTwoDegreesAndEmptyHandFreezes()
    {
        Type type = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
        MethodInfo method = type.GetMethod("BoundedStoppedJawTarget");
        float Target(float measured, float previous, float preload, bool narrowSide) =>
            (float)method.Invoke(null, new object[] { measured, previous, preload, narrowSide });
        Assert.That(Target(-32.59f, -27f, .5f, true), Is.EqualTo(-30.59f).Within(.001f));
        Assert.That(Target(27.88f, 27f, .5f, false), Is.EqualTo(27f).Within(.001f));
        Assert.That(Target(-32.59f, 0f, 0f, true), Is.EqualTo(-32.59f).Within(.001f));
        Assert.That(Target(27.88f, 0f, 0f, false), Is.EqualTo(27.88f).Within(.001f));
        Assert.That(Target(-.2f, 0f, .5f, true), Is.EqualTo(0f));
    }

    GameObject host;
    GameObject item;
    GameObject gripper;
    GameObject narrow;
    GameObject wide;
    Component controller;
    Component target;
    Type controllerType;
    HashSet<Collider> contacts;
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("Friction grasp test");
        host.SetActive(false);
        controllerType = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
        controller = host.AddComponent(controllerType);
        controllerType.GetField("grippers", Private).SetValue(controller,
            host.AddComponent(Type.GetType("OmniHandGripperController, Assembly-CSharp", true)));
        gripper = new GameObject("Physical gripper");
        controllerType.GetField("rightGripperBase", Private).SetValue(controller, gripper.transform);
        item = GameObject.CreatePrimitive(PrimitiveType.Cube);
        item.transform.localScale = Vector3.one * 0.04f;
        Type targetType = Type.GetType("ElderCareTargetItem, Assembly-CSharp", true);
        target = item.AddComponent(targetType);
        if (item.GetComponent<Rigidbody>() == null)
            item.AddComponent<Rigidbody>();
        contacts = (HashSet<Collider>)targetType.GetField("_physicalContacts", Private).GetValue(target);
        narrow = Finger("R_hand_narrow3_Link", -0.025f);
        wide = Finger("R_hand_wide3_Link", 0.025f);
        Physics.SyncTransforms();
    }

    GameObject Finger(string name, float x)
    {
        GameObject finger = GameObject.CreatePrimitive(PrimitiveType.Cube);
        finger.name = name;
        finger.transform.SetParent(gripper.transform);
        finger.transform.localScale = new Vector3(0.01f, 0.04f, 0.04f);
        finger.transform.localPosition = new Vector3(x, 0f, 0f);
        return finger;
    }

    bool Holding() => (bool)controllerType.GetMethod("IsHoldingTarget")
        .Invoke(controller, new object[] { target });

    object HandGrip() => ((Array)controllerType.GetField("handGrips", Private).GetValue(controller)).GetValue(1);
    bool HandDropped() => (bool)HandGrip().GetType().GetProperty("Dropped").GetValue(HandGrip());

    [TestCase(true, 0d, 0d, 1d, false, 0)]
    [TestCase(true, .2d, .1d, 1d, false, 1)]
    [TestCase(false, .2d, .5d, 1d, false, 1)]
    [TestCase(false, 0d, 0d, 1d, false, 1)]
    [TestCase(false, 0d, .5d, .25d, false, 1)]
    [TestCase(false, 0d, .5d, .251d, false, 2)]
    [TestCase(false, 0d, .049d, 1d, false, 1)]
    [TestCase(false, 0d, .05d, 1d, false, 2)]
    [TestCase(true, 0d, 0d, 0d, true, 3)]
    public void ClawStateRequiresMotionLoadAndPersistentStagnation(
        bool reached, double speed, double effort, double stagnant, bool dropped, int expected)
    {
        Assert.AreEqual(expected, controllerType.GetMethod("ClawState", BindingFlags.Static | BindingFlags.NonPublic)
            .Invoke(null, new object[] { reached, speed, effort, stagnant, dropped }));
    }

    [Test]
    public void DisablingHandFeedbackDiscardsOldSamplesAndDropEvidence()
    {
        Type sampleType = Type.GetType("RosMessageTypes.Aimdk.HandStateArrayMsg, Assembly-CSharp", true);
        controllerType.GetField("handSample", Private).SetValue(controller, Activator.CreateInstance(sampleType));
        controllerType.GetField("nextHandPublish", Private).SetValue(controller, 100d);
        HandGrip().GetType().GetProperty("Dropped").SetValue(HandGrip(), true);
        controllerType.GetMethod("OnDisable", Private).Invoke(controller, null);
        Assert.IsNull(controllerType.GetField("handSample", Private).GetValue(controller));
        Assert.AreEqual(0d, controllerType.GetField("nextHandPublish", Private).GetValue(controller));
        Assert.IsFalse(HandDropped());
    }

    [Test]
    public void BriefContactLossKeepsHoldingEvidenceUntilGraceExpires()
    {
        contacts.Add(narrow.GetComponent<Collider>());
        contacts.Add(wide.GetComponent<Collider>());
        controllerType.GetMethod("TryCaptureTarget", Private).Invoke(controller, new object[] { true });
        Assert.IsTrue(Holding());
        contacts.Remove(wide.GetComponent<Collider>());
        controllerType.GetMethod("FixedUpdate", Private).Invoke(controller, null);
        Assert.IsTrue(Holding());
        controllerType.GetField("contactLossGraceSeconds").SetValue(controller, 0f);
        controllerType.GetMethod("FixedUpdate", Private).Invoke(controller, null);
        Assert.IsFalse(Holding());
        Assert.IsFalse(HandDropped(), "Competition target evidence does not fabricate generic hand contact feedback.");
        Assert.IsEmpty(item.GetComponents<Joint>());
    }

    [Test]
    public void DeeplyIntersectingFingersCannotCountAsHolding()
    {
        narrow.transform.localPosition = Vector3.left * .01f;
        wide.transform.localPosition = Vector3.right * .01f;
        Physics.SyncTransforms();
        contacts.Add(narrow.GetComponent<Collider>());
        contacts.Add(wide.GetComponent<Collider>());
        controllerType.GetMethod("TryCaptureTarget", Private).Invoke(controller, new object[] { true });
        Assert.IsFalse(Holding());
        Assert.IsFalse(HandDropped());
    }

    [Test]
    public void CenterSeededClosestPointsNeedConvergenceForTiltedPadAndTallTarget()
    {
        GameObject cylinder = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        GameObject pad = GameObject.CreatePrimitive(PrimitiveType.Cube);
        GameObject opposite = null;
        try
        {
            cylinder.transform.localScale = new Vector3(.08f, .10f, .08f);
            UnityEngine.Object.DestroyImmediate(cylinder.GetComponent<Collider>());
            MeshCollider shape = cylinder.AddComponent<MeshCollider>();
            shape.sharedMesh = cylinder.GetComponent<MeshFilter>().sharedMesh;
            shape.convex = true;
            Vector3 normal = new Vector3(.95f, .30f, 0f).normalized;
            float support = float.NegativeInfinity;
            foreach (Vector3 vertex in shape.sharedMesh.vertices)
                support = Mathf.Max(support, Vector3.Dot(normal, cylinder.transform.TransformPoint(vertex)));
            pad.transform.rotation = Quaternion.FromToRotation(Vector3.right, normal);
            pad.transform.localScale = new Vector3(.005f, .5f, .2f);
            pad.transform.position = normal * (support + .0025f + .0002f);
            Physics.SyncTransforms();
            Collider surface = pad.GetComponent<Collider>();
            Vector3 point = shape.bounds.center;
            float earlyGap = 0f, finalGap = 0f;
            for (int i = 0; i < 128; i++)
            {
                Vector3 first = surface.ClosestPoint(point);
                point = shape.ClosestPoint(first);
                finalGap = Vector3.Distance(first, point);
                if (i == 3) earlyGap = finalGap;
            }
            Assert.Greater(earlyGap, .003f, "four projections overestimate a known near contact");
            Assert.That(finalGap, Is.EqualTo(.0002f).Within(.0002f));
            Type sensorType = Type.GetType("NavigationSimulation.GripperJawContactSensor, Assembly-CSharp", true);
            MethodInfo measurement = sensorType.GetMethod("MeasureSurfaceGap");
            float sensorGap = (float)measurement.Invoke(null, new object[] { surface, shape, shape.bounds.center });
            Assert.That(sensorGap, Is.EqualTo(.0002f).Within(.0002f));
            MethodInfo probe = sensorType.GetMethod("ProbeSurfaceGap");
            Assert.That((float)probe.Invoke(null, new object[] { surface, shape, shape.bounds.center }),
                Is.EqualTo(.0002f).Within(.0002f));
            pad.transform.position -= normal * .0004f;
            Physics.SyncTransforms();
            Assert.That((float)probe.Invoke(null, new object[] { surface, shape, shape.bounds.center }),
                Is.EqualTo(0f).Within(.00001f));
            pad.transform.position += normal * .0004f;
            pad.transform.position += normal * .01f;
            Physics.SyncTransforms();
            Assert.Greater((float)measurement.Invoke(null, new object[] { surface, shape, shape.bounds.center }), .009f);
            Assert.Greater((float)probe.Invoke(null, new object[] { surface, shape, shape.bounds.center }), .009f);
            pad.transform.position -= normal * .01f;
            Physics.SyncTransforms();
            // Exercise the production geometry gate with the same original
            // one-millimetre acceptance limit, on both sides of the object.
            narrow.GetComponent<Collider>().enabled = false;
            wide.GetComponent<Collider>().enabled = false;
            pad.name = "narrow3";
            pad.transform.SetParent(gripper.transform, true);
            opposite = UnityEngine.Object.Instantiate(pad, gripper.transform);
            opposite.name = "wide3";
            opposite.transform.position = -pad.transform.position;
            Physics.SyncTransforms();
            MethodInfo geometry = controllerType.GetMethod("HasBilateralPhysicalContact",
                BindingFlags.Static | BindingFlags.NonPublic);
            object[] arguments = { gripper.transform, cylinder.transform, .001f,
                0f, 0f, Vector3.zero, Vector3.zero };
            Assert.IsTrue((bool)geometry.Invoke(null, arguments));
            pad.transform.position += normal * .004f;
            opposite.transform.position -= normal * .004f;
            Physics.SyncTransforms();
            Assert.IsFalse((bool)geometry.Invoke(null, arguments), "a real four-millimetre gap remains rejected");
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(pad);
            if (opposite != null) UnityEngine.Object.DestroyImmediate(opposite);
            UnityEngine.Object.DestroyImmediate(cylinder);
        }
    }

    [Test]
    public void NearParallelJawContactUsesThePhysicalManifoldSeedAndRemeasuresCurrentGeometry()
    {
        GameObject cylinder = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        try
        {
            UnityEngine.Object.DestroyImmediate(item.GetComponent<Collider>());
            var shape = item.AddComponent<MeshCollider>();
            shape.sharedMesh = cylinder.GetComponent<MeshFilter>().sharedMesh;
            shape.convex = true;
            item.transform.localScale = new Vector3(.08f, .10f, .08f);
            Vector3 normal = new Vector3(1f, .01f, 0f).normalized;
            Vector3 witness = Vector3.zero;
            float support = float.NegativeInfinity;
            foreach (Vector3 vertex in shape.sharedMesh.vertices)
            {
                Vector3 point = item.transform.TransformPoint(vertex);
                float projection = Vector3.Dot(normal, point);
                if (projection > support)
                {
                    support = projection;
                    witness = point;
                }
            }
            foreach (GameObject pad in new[] { narrow, wide })
            {
                pad.transform.rotation = Quaternion.FromToRotation(Vector3.right, normal);
                pad.transform.localScale = new Vector3(.005f, .5f, .2f);
                pad.transform.position = normal * (support + .0025f + .0002f) *
                    (pad == narrow ? 1f : -1f);
                contacts.Add(pad.GetComponent<Collider>());
            }
            Physics.SyncTransforms();
            MethodInfo geometry = controllerType.GetMethod("HasBilateralPhysicalContact",
                BindingFlags.Static | BindingFlags.NonPublic);
            bool Touching() => (bool)geometry.Invoke(null, new object[]
                { gripper.transform, item.transform, .001f, 0f, 0f, Vector3.zero, Vector3.zero });
            Assert.IsFalse(Touching(), "The centre seed overestimates the known 0.2 mm gap.");
            Type sensorType = Type.GetType("NavigationSimulation.GripperJawContactSensor, Assembly-CSharp", true);
            var sensors = new List<Component>();
            foreach (GameObject pad in new[] { narrow, wide })
            {
                Component sensor = pad.AddComponent(sensorType);
                sensors.Add(sensor);
                sensorType.GetField("sensingCollider").SetValue(sensor, pad.GetComponent<Collider>());
                sensorType.GetField("sampledFixedTime", Private).SetValue(sensor, Time.fixedTimeAsDouble);
                var values = (Dictionary<(Collider, Collider), Vector3>)
                    sensorType.GetField("contactSeeds", Private).GetValue(sensor);
                values.Add((pad.GetComponent<Collider>(), shape), pad == narrow ? witness : -witness);
            }
            Assert.IsTrue(Touching(), "Real contact seeds must resolve the near-parallel geometry at the original tolerance.");
            foreach (Component sensor in sensors)
                sensorType.GetField("sampledFixedTime", Private).SetValue(sensor, Time.fixedTimeAsDouble - 2 * Time.fixedDeltaTime);
            Assert.IsFalse(Touching(), "Contact seeds expire after the preceding physics step.");
            foreach (Component sensor in sensors)
                sensorType.GetField("sampledFixedTime", Private).SetValue(sensor, Time.fixedTimeAsDouble);
            controllerType.GetMethod("TryCaptureTarget", Private).Invoke(controller, new object[] { true });
            Assert.IsTrue(Holding());
            narrow.transform.position += normal * .004f;
            wide.transform.position -= normal * .004f;
            Physics.SyncTransforms();
            Assert.IsFalse(Touching(), "A cached contact point must not reuse a distance from an earlier pose.");
            Assert.IsEmpty(item.GetComponents<Joint>());
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(cylinder);
        }
    }

    [Test]
    public void ReleaseDoesNotTeleportFreezeOrAttachObject()
    {
        Rigidbody body = item.GetComponent<Rigidbody>();
        body.velocity = new Vector3(0.2f, -0.3f, 0.1f);
        body.angularVelocity = Vector3.up;
        Vector3 position = body.position;
        controllerType.GetField("heldTarget", Private).SetValue(controller, target);
        controllerType.GetMethod("ReleaseHeldTarget", Private).Invoke(controller, null);
        Assert.AreEqual(position, body.position);
        Assert.AreEqual(new Vector3(0.2f, -0.3f, 0.1f), body.velocity);
        Assert.AreEqual(Vector3.up, body.angularVelocity);
        Assert.IsFalse(body.isKinematic);
        Assert.IsTrue(body.useGravity);
        Assert.IsEmpty(item.GetComponents<Joint>());
        Assert.IsFalse(Holding());
    }

    [Test]
    public void EmptyOtherHandCannotOverwriteNearJawContactError()
    {
        var record = controllerType.GetMethod("RecordContactGeometry", Private);
        record.Invoke(controller, new object[] { .002f, 0f, Vector3.right * .002f, Vector3.zero });
        record.Invoke(controller, new object[] { .4f, .42f, Vector3.left, Vector3.left });
        Assert.AreEqual(.002f, controllerType.GetProperty("LastNarrowContactDistance").GetValue(controller));
        Assert.AreEqual(Vector3.right * .002f,
            controllerType.GetProperty("LastNarrowContactOffset").GetValue(controller));
    }

    [Test]
    public void PausingPreservesGripRequestForContactReacquisition()
    {
        controllerType.GetField("rightCaptureRequested", Private).SetValue(controller, true);
        controllerType.GetMethod("ClearCommands").Invoke(controller, new object[] { false });
        Assert.IsTrue((bool)controllerType.GetField("rightCaptureRequested", Private).GetValue(controller));
        controllerType.GetMethod("ClearCommands").Invoke(controller, new object[] { true });
        Assert.IsFalse((bool)controllerType.GetField("rightCaptureRequested", Private).GetValue(controller));
    }

    [Test]
    public void HalfOpenAimdkCommandDoesNotBecomeFullyOpen()
    {
        Type gripperType = Type.GetType("OmniHandGripperController, Assembly-CSharp", true);
        Component hand = (Component)controllerType.GetField("grippers", Private).GetValue(controller);
        controllerType.GetField("grippers", Private).SetValue(controller, hand);
        host.AddComponent<ArticulationBody>();
        gripper.transform.SetParent(host.transform);
        var narrowBody = narrow.AddComponent<ArticulationBody>();
        var wideBody = wide.AddComponent<ArticulationBody>();
        foreach (var body in new[] { narrowBody, wideBody })
        {
            body.jointType = ArticulationJointType.RevoluteJoint;
            body.twistLock = ArticulationDofLock.LimitedMotion;
        }
        object rightHand = gripperType.GetField("rightHand").GetValue(hand);
        rightHand.GetType().GetField("pickerNarrowJaw").SetValue(rightHand, narrowBody);
        rightHand.GetType().GetField("pickerWideJaw").SetValue(rightHand, wideBody);
        host.SetActive(true);
        Physics.SyncTransforms();
        controllerType.GetField("grippers", Private).SetValue(controller, hand);
        Assert.AreEqual(1, narrowBody.dofCount);
        Assert.AreEqual(1, wideBody.dofCount);
        // A normal opening command must release the compliant finger hold.
        gripperType.GetField("_rightOmniPickerJawOverride", Private).SetValue(hand, true);
        MethodInfo apply = controllerType.GetMethod("ApplyHandCommands", Private);
        Type commandType = apply.GetParameters()[0].ParameterType.GetElementType();
        object command = Activator.CreateInstance(commandType);
        commandType.GetField("name").SetValue(command, "right_hand");
        commandType.GetField("position").SetValue(command, 0.5);
        commandType.GetField("effort").SetValue(command, 1.0);
        Array commands = Array.CreateInstance(commandType, 1);
        commands.SetValue(command, 0);
        Assert.IsTrue((bool)apply.Invoke(controller, new object[] { commands, true, (byte)2 }));
        Assert.AreEqual(0.5f, gripperType.GetProperty("RightTargetClosure").GetValue(hand));
        Assert.IsFalse((bool)gripperType.GetField("_rightOmniPickerJawOverride", Private).GetValue(hand));
        object motion = gripperType.GetField("rightMotion", Private).GetValue(hand);
        Assert.AreEqual(1.4f, (float)motion.GetType().GetField("Torque").GetValue(motion), 0.0001f);
    }

    [Test]
    public void OpeningResumesFromTheHeldApertureInsteadOfSqueezingShutFirst()
    {
        Component hand = (Component)controllerType.GetField("grippers", Private).GetValue(controller);
        Type type = hand.GetType();
        type.GetField("omniPickerOpenDegrees").SetValue(hand, 45f);
        type.GetField("_rightOmniPickerJawOverride", Private).SetValue(hand, true);
        type.GetField("_rightNarrowJawTargetDegrees", Private).SetValue(hand, -15f);
        type.GetField("_rightWideJawTargetDegrees", Private).SetValue(hand, 15f);
        type.GetField("rightClosure").SetValue(hand, 1f);
        type.GetMethod("OpenRight").Invoke(hand, new object[] { false });
        Assert.AreEqual(2f / 3f, (float)type.GetField("rightClosure").GetValue(hand), 0.0001f);
        Assert.AreEqual(0f, type.GetProperty("RightTargetClosure").GetValue(hand));
    }

    [TestCase(false, .9f)]
    [TestCase(true, .9f)]
    [TestCase(false, .1f)]
    [TestCase(true, .1f)]
    public void ResumingScalarCommandFromAsymmetricHoldMovesEachJawTowardItsGoal(
        bool rightSide, float targetClosure)
    {
        Component hand = (Component)controllerType.GetField("grippers", Private).GetValue(controller);
        Type type = hand.GetType();
        host.AddComponent<ArticulationBody>();
        gripper.transform.SetParent(host.transform);
        ArticulationBody Jaw(GameObject value, bool isNarrow)
        {
            var body = value.AddComponent<ArticulationBody>();
            body.jointType = ArticulationJointType.RevoluteJoint;
            body.twistLock = ArticulationDofLock.LimitedMotion;
            var drive = body.xDrive;
            drive.lowerLimit = isNarrow ? -57.3f : 0f;
            drive.upperLimit = isNarrow ? 0f : 57.3f;
            body.xDrive = drive;
            return body;
        }
        ArticulationBody narrowBody = Jaw(narrow, true), wideBody = Jaw(wide, false);
        foreach (string side in new[] { "leftHand", "rightHand" })
        {
            object joints = type.GetField(side).GetValue(hand);
            bool selected = (side == "rightHand") == rightSide;
            foreach (var entry in new[] { ("pickerNarrowJaw", true), ("pickerWideJaw", false) })
            {
                var other = new GameObject(side + entry.Item1);
                other.transform.SetParent(host.transform);
                joints.GetType().GetField(entry.Item1).SetValue(joints,
                    selected ? (entry.Item2 ? narrowBody : wideBody) : Jaw(other, entry.Item2));
            }
        }
        host.SetActive(true);
        Physics.SyncTransforms();
        narrowBody.jointPosition = new ArticulationReducedSpace(-29.29f * Mathf.Deg2Rad);
        wideBody.jointPosition = new ArticulationReducedSpace(18.01f * Mathf.Deg2Rad);
        type.GetField("omniPickerOpenDegrees").SetValue(hand, 45f);
        type.GetMethod("ConfigureClawDrive").Invoke(hand, new object[] { rightSide, 3f, 12f, 12f, 1.4f });
        type.GetMethod("SetOmniPickerJawTargets").Invoke(hand, new object[] { rightSide, -27.29f, 16.01f });
        type.GetMethod("ClearOmniPickerJawTargetOverride").Invoke(hand, new object[] { rightSide });
        type.GetMethod(rightSide ? "SetRightClosure" : "SetLeftClosure")
            .Invoke(hand, new object[] { targetClosure, false });
        float previousNarrow = 27.29f, previousWide = 16.01f;
        bool closing = targetClosure > .5f;
        float oldStep = Time.fixedDeltaTime;
        Time.fixedDeltaTime = .01f;
        try
        {
            for (int index = 0; index < 400; index++)
            {
                type.GetMethod("FixedUpdate", Private).Invoke(hand, null);
                float nextNarrow = Mathf.Abs(narrowBody.xDrive.target);
                float nextWide = Mathf.Abs(wideBody.xDrive.target);
                Assert.IsTrue(closing ? nextNarrow <= previousNarrow + .001f : nextNarrow >= previousNarrow - .001f,
                    "The narrow jaw must not first move opposite to the resumed command.");
                Assert.IsTrue(closing ? nextWide <= previousWide + .001f : nextWide >= previousWide - .001f,
                    "The wide jaw must not first move opposite to the resumed command.");
                Assert.AreEqual(1.4f, narrowBody.xDrive.forceLimit, .0001f);
                Assert.AreEqual(1.4f, wideBody.xDrive.forceLimit, .0001f);
                previousNarrow = nextNarrow; previousWide = nextWide;
            }
            Assert.AreEqual(45f * (1f - targetClosure), previousNarrow, .001f);
            Assert.AreEqual(45f * (1f - targetClosure), previousWide, .001f);
        }
        finally { Time.fixedDeltaTime = oldStep; }
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(host);
        UnityEngine.Object.DestroyImmediate(gripper);
        UnityEngine.Object.DestroyImmediate(item);
    }
}
