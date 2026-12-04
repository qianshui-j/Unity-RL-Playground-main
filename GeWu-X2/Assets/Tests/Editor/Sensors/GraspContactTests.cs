using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class GraspContactTests
{
    GameObject gripper;
    GameObject target;
    GameObject narrow;
    GameObject wide;

    [SetUp]
    public void SetUp()
    {
        gripper = new GameObject("Gripper");
        target = GameObject.CreatePrimitive(PrimitiveType.Cube);
        target.transform.localScale = Vector3.one * 0.04f;
        narrow = Finger("narrow3", -0.025f);
        wide = Finger("wide3", 0.025f);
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

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(gripper);
        UnityEngine.Object.DestroyImmediate(target);
    }

    bool Touching()
    {
        Physics.SyncTransforms();
        Type controller = Type.GetType("NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);
        object[] arguments = { gripper.transform, target.transform, 0.001f, 0f, 0f, Vector3.zero, Vector3.zero };
        return (bool)controller.GetMethod("HasBilateralPhysicalContact", BindingFlags.Static | BindingFlags.NonPublic)
            .Invoke(null, arguments);
    }

    [Test]
    public void BothJawsTouchingPermitCapture()
    {
        Assert.IsTrue(Touching());
    }

    [Test]
    public void ContactWithOneJawThenTheOtherDoesNotPermitCapture()
    {
        narrow.transform.localPosition = new Vector3(-0.08f, 0f, 0f);
        Assert.IsFalse(Touching());
        narrow.transform.localPosition = new Vector3(-0.025f, 0f, 0f);
        wide.transform.localPosition = new Vector3(0.08f, 0f, 0f);
        Assert.IsFalse(Touching());
    }

    [Test]
    public void VisibleGapDoesNotPermitCapture()
    {
        narrow.transform.localPosition = new Vector3(-0.03f, 0f, 0f);
        wide.transform.localPosition = new Vector3(0.03f, 0f, 0f);
        Assert.IsFalse(Touching());
    }
}
