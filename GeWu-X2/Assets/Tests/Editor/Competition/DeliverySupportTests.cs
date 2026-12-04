using System;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class DeliverySupportTests
{
    GameObject host;
    GameObject tray;
    GameObject item;
    Component runtime;
    Component target;
    Type runtimeType;
    HashSet<Collider> contacts;

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("Judge test");
        host.SetActive(false);
        runtimeType = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        runtime = host.AddComponent(runtimeType);
        tray = GameObject.CreatePrimitive(PrimitiveType.Cube);
        tray.transform.localScale = new Vector3(0.3f, 0.02f, 0.2f);
        item = GameObject.CreatePrimitive(PrimitiveType.Cube);
        item.transform.localScale = Vector3.one * 0.04f;
        item.transform.position = new Vector3(0f, 0.03f, 0f);
        Type targetType = Type.GetType("ElderCareTargetItem, Assembly-CSharp", true);
        target = item.AddComponent(targetType);
        contacts = (HashSet<Collider>)targetType.GetField("_supportContacts", BindingFlags.Instance | BindingFlags.NonPublic)
            .GetValue(target);
        runtimeType.GetField("deliveryCenter").SetValue(runtime, tray.transform);
    }

    bool Supported()
    {
        Physics.SyncTransforms();
        return (bool)runtimeType.GetMethod("IsSupportedByDelivery", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(runtime, new object[] { target });
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(host);
        UnityEngine.Object.DestroyImmediate(item);
        UnityEngine.Object.DestroyImmediate(tray);
    }

    [Test]
    public void OverlappingBoundsWithoutSupportContactDoNotCountAsDelivery()
    {
        Assert.IsFalse(Supported());
    }

    [Test]
    public void VisibleObjectRestingOnTrayWithContactCountsAsSupported()
    {
        contacts.Add(tray.GetComponent<Collider>());
        Assert.IsTrue(Supported());
    }

    [TestCase(0f, 0.08f)]
    [TestCase(0.20f, 0.03f)]
    public void FloatingOrOutsideVisibleObjectDoesNotCountEvenWithStaleContact(float x, float y)
    {
        contacts.Add(tray.GetComponent<Collider>());
        item.transform.position = new Vector3(x, y, 0f);
        Assert.IsFalse(Supported());
    }

    [Test]
    public void InvisibleObjectDoesNotCountAsDelivery()
    {
        contacts.Add(tray.GetComponent<Collider>());
        item.GetComponent<Renderer>().enabled = false;
        Assert.IsFalse(Supported());
    }

    [TestCase(false)]
    [TestCase(true)]
    public void PlacementScoreRequiresReleaseAndCannotStopWithoutStableRobotFeedback(bool release)
    {
        const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
        Type snapshotType = runtimeType.GetNestedType("TargetSnapshot", BindingFlags.NonPublic);
        object snapshot = Activator.CreateInstance(snapshotType);
        snapshotType.GetField("Target").SetValue(snapshot, target);
        Rigidbody body = item.GetComponent<Rigidbody>();
        if (body == null)
            body = item.AddComponent<Rigidbody>();
        snapshotType.GetField("Body").SetValue(snapshot, body);
        snapshotType.GetField("Position").SetValue(snapshot, Vector3.right);
        snapshotType.GetField("LocalUprightAxis").SetValue(snapshot, Vector3.up);
        snapshotType.GetField("Captured").SetValue(snapshot, true);
        snapshotType.GetField("Lifted").SetValue(snapshot, true);
        snapshotType.GetField("ReleaseCommanded").SetValue(snapshot, release);
        var snapshots = (System.Collections.IList)runtimeType.GetField("targets", flags).GetValue(runtime);
        snapshots.Add(snapshot);
        runtimeType.GetField("<ActiveTargetIndex>k__BackingField", flags).SetValue(runtime, 0);
        runtimeType.GetField("<State>k__BackingField", flags).SetValue(runtime,
            Enum.Parse(runtimeType.GetNestedType("RuntimeState"), "Running"));
        runtimeType.GetField("stableDeliverySeconds").SetValue(runtime, 0f);
        contacts.Add(tray.GetComponent<Collider>());
        Physics.SyncTransforms();
        runtimeType.GetMethod("EvaluateJudge", flags).Invoke(runtime, null);
        Assert.AreEqual("Running", runtimeType.GetProperty("State").GetValue(runtime).ToString());
        Assert.AreEqual(release, snapshotType.GetField("PlacementAwarded").GetValue(snapshot));
        CollectionAssert.DoesNotContain(Enum.GetNames(runtimeType.GetNestedType("RuntimeState")), "Finished");
    }
}
