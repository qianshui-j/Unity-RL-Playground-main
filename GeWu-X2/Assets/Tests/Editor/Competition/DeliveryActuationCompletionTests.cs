using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class DeliveryActuationCompletionTests
{
    static readonly Type ControllerType = Type.GetType(
        "NavigationSimulation.AimdkArmHandController, Assembly-CSharp", true);

    [Test]
    public void IndependentControlCompletionGuardDoesNotChangeTheLegacyController()
    {
        GameObject host = new GameObject("legacy controller");
        host.SetActive(false);
        try
        {
            Component controller = host.AddComponent(ControllerType);
            Assert.That(ControllerType.GetMethod("DeliveryActuationSettled")
                .Invoke(controller, new object[] { null }), Is.True);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [TestCase(false, true, false)]
    [TestCase(false, false, true)]
    [TestCase(true, true, true)]
    public void RepeatedTerminalCleanupDoesNotRebaseAnAlreadyStoppedArm(
        bool walkingActive, bool armAlreadyStopped, bool expected)
    {
        MethodInfo method = ControllerType.GetMethod("ShouldHoldMeasuredArmPose",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.That(method.Invoke(null, new object[] { walkingActive, armAlreadyStopped }),
            Is.EqualTo(expected));
    }

    [TestCase(0.75f, 0.90f, true, true)]
    [TestCase(0.90f, 0.90f, true, false)]
    [TestCase(0.90f, 0.75f, true, false)]
    [TestCase(0.00f, 0.90f, false, false)]
    public void GradualOpeningRecordsReleaseBeforePhysicalContactIsLost(
        float closure, float previousClosure, bool holding, bool expected)
    {
        MethodInfo method = ControllerType.GetMethod("OpeningReleasesHeldTarget",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.That(method.Invoke(null, new object[] { closure, previousClosure, holding }),
            Is.EqualTo(expected));
    }

    [TestCase(true, false, true)]
    [TestCase(false, false, false)]
    [TestCase(true, true, false)]
    public void SinglePhysicalJawContactBlocksCompletionWithoutHeldMetadata(
        bool touching, bool trigger, bool expected)
    {
        GameObject host = new GameObject("controller");
        GameObject target = new GameObject("target");
        host.SetActive(false);
        target.SetActive(false);
        try
        {
            Component controller = host.AddComponent(ControllerType);
            GameObject gripper = new GameObject("gripper");
            gripper.transform.SetParent(host.transform);
            GameObject jaw = new GameObject("R_hand_narrow3_Link");
            jaw.transform.SetParent(gripper.transform);
            Collider collider = jaw.AddComponent<BoxCollider>();
            collider.isTrigger = trigger;
            Type targetType = Type.GetType("ElderCareTargetItem, Assembly-CSharp", true);
            Component item = target.AddComponent(targetType);
            targetType.GetMethod("RecordContactSample", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(item, new object[] { collider, 1d, touching, false });
            ControllerType.GetField("rightGripperBase", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(controller, gripper.transform);
            Assert.That(ControllerType.GetMethod("IsHoldingTarget").Invoke(controller,
                new object[] { item }), Is.False);
            Assert.That(ControllerType.GetMethod("HasTargetJawContact").Invoke(controller,
                new object[] { item }), Is.EqualTo(expected));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(target);
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [TestCase("Paused", "已暂停")]
    [TestCase("Running", "执行中")]
    [TestCase("Ready", "等待任务")]
    [TestCase("Failed", "未通过\n机器人跌倒")]
    public void InterfaceDisplaysLocalFactsWithoutInventingRosCompletion(string state, string expected)
    {
        Type uiType = Type.GetType("NavigationSimulation.CompetitionUiController, Assembly-CSharp", true);
        Type runtimeType = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        MethodInfo method = uiType.GetMethod("JudgeLabel", BindingFlags.Static | BindingFlags.NonPublic);
        object value = Enum.Parse(runtimeType.GetNestedType("RuntimeState"), state);
        Assert.AreEqual(expected, method.Invoke(null, new object[] { value, "机器人跌倒" }));
    }

    [TestCase(0.10, false, true, false, false)]
    [TestCase(0.25, false, true, false, true)]
    [TestCase(2.00, true, true, false, false)]
    [TestCase(2.00, false, false, false, false)]
    [TestCase(2.00, false, true, true, false)]
    [TestCase(double.NaN, false, true, false, false)]
    public void CompletionRequiresQuietCommandsHardwareAndSeparatedJaws(
        double quietSeconds, bool jawContact, bool hardwareReady, bool controlActive, bool expected)
    {
        MethodInfo method = ControllerType.GetMethod("CanCompleteDelivery",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.That(method.Invoke(null,
            new object[] { quietSeconds, 0.25, jawContact, hardwareReady, controlActive }), Is.EqualTo(expected));
    }

}
