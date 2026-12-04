using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class GripperEnvironmentJudgeTests
{
    const BindingFlags Fields = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
    GameObject host, obstacle;
    Component runtime, monitor, velocity;
    Type runtimeType;

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("Robot");
        host.SetActive(false);
        runtimeType = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        runtime = host.AddComponent(runtimeType);
        velocity = host.AddComponent(Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true));
        Set("robotBody", host.AddComponent<ArticulationBody>());
        Set("velocityController", velocity);
        Set("<State>k__BackingField", Enum.Parse(runtimeType.GetNestedType("RuntimeState"), "Running"));
        monitor = host.AddComponent(Type.GetType("NavigationSimulation.CompetitionGripperContactMonitor, Assembly-CSharp", true));
        monitor.GetType().GetField("runtime").SetValue(monitor, runtime);
        monitor.GetType().GetField("robotRoot").SetValue(monitor, host.transform);
        obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
        obstacle.name = "Table";
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(obstacle);
        UnityEngine.Object.DestroyImmediate(host);
    }

    void Set(string name, object value) => runtimeType.GetField(name, Fields).SetValue(runtime, value);
    string State => runtimeType.GetProperty("State").GetValue(runtime).ToString();
    void Contact() => monitor.GetType().GetMethod("EvaluateContact").Invoke(monitor, new object[] { obstacle.GetComponent<Collider>() });
    void Motion() => runtimeType.GetMethod("EvaluateMotionProgress", Fields).Invoke(runtime, null);
    void Command(float forward) => velocity.GetType().GetField("rosLinearVelocity", Fields).SetValue(velocity, forward);

    [Test]
    public void GripperTouchingTableFailsAndRevokesMotionWithoutRemovingLegSupport()
    {
        ((Behaviour)velocity).enabled = true;
        Contact();
        Assert.AreEqual("Failed", State);
        Assert.IsFalse(((Behaviour)velocity).enabled);
        Assert.AreEqual(1, runtimeType.GetField("gripperEnvironmentContactCount", Fields).GetValue(runtime));
        Assert.IsFalse((bool)runtimeType.GetProperty("RequiresPassiveStop").GetValue(runtime));
        StringAssert.Contains("夹爪碰撞环境", runtimeType.GetProperty("Detail").GetValue(runtime).ToString());
    }

    [Test]
    public void LaterEnvironmentContactDoesNotOverwriteAnExistingFailure()
    {
        Contact();
        string detail = runtimeType.GetProperty("Detail").GetValue(runtime).ToString();
        Contact();
        Assert.AreEqual("Failed", State);
        Assert.AreEqual(detail, runtimeType.GetProperty("Detail").GetValue(runtime));
        Assert.AreEqual(1, runtimeType.GetField("gripperEnvironmentContactCount", Fields).GetValue(runtime));
    }

    [TestCase("Running")]
    [TestCase("Failed")]
    public void ExternalWorkflowFailureIsNotAnOperatorLifecycleCommand(string initial)
    {
        Set("<State>k__BackingField", Enum.Parse(runtimeType.GetNestedType("RuntimeState"), initial));
        object response = runtimeType.GetMethod("ExecuteOperatorCommand")
            .Invoke(runtime, new object[] { "failure", 0, 42u });
        Assert.IsFalse((bool)response.GetType().GetField("success").GetValue(response));
        Assert.AreEqual(initial, State);
    }

    [Test]
    public void LocalPracticeViolationScoresWithoutInterruptingContestantControl()
    {
        Type scorerType = Type.GetType("NavigationSimulation.CompetitionPracticeScorer, Assembly-CSharp", true);
        Component scorer = host.AddComponent(scorerType);
        scorerType.GetField("runtime", Fields).SetValue(scorer, runtime);
        scorerType.GetField("<Active>k__BackingField", Fields).SetValue(scorer, true);
        Set("scorer", scorer);
        runtimeType.GetMethod("RecordJudgeViolation").Invoke(runtime,
            new object[] { "workflow_failure", "local practice violation" });
        Assert.AreEqual("Running", State);
        Assert.AreEqual(-10, scorerType.GetProperty("Total").GetValue(scorer));
    }

    [Test]
    public void GraspViolationScoresWithoutInterruptingContestantControl()
    {
        Type scorerType = Type.GetType(
            "NavigationSimulation.CompetitionPracticeScorer, Assembly-CSharp", true);
        Component scorer = host.AddComponent(scorerType);
        scorerType.GetField("runtime", Fields).SetValue(scorer, runtime);
        scorerType.GetField("<Active>k__BackingField", Fields).SetValue(scorer, true);
        Set("scorer", scorer);
        ((Behaviour)velocity).enabled = true;

        runtimeType.GetMethod("RecordJudgeViolation").Invoke(runtime,
            new object[] { "target_slipped", "transient grasp loss" });

        Assert.AreEqual("Running", State);
        Assert.IsTrue(((Behaviour)velocity).enabled);
        Assert.AreEqual(-10, scorerType.GetProperty("Total").GetValue(scorer));
    }

    [Test]
    public void TargetFallingBelowItsTableStopsEvenWithoutConfirmedLift()
    {
        obstacle.SetActive(false);
        Component target = obstacle.AddComponent(
            Type.GetType("ElderCareTargetItem, Assembly-CSharp", true));
        obstacle.SetActive(true);
        Type snapshotType = runtimeType.GetNestedType("TargetSnapshot", BindingFlags.NonPublic);
        object snapshot = Activator.CreateInstance(snapshotType);
        snapshotType.GetField("Target").SetValue(snapshot, target);
        snapshotType.GetField("Position").SetValue(snapshot, obstacle.transform.position);
        snapshotType.GetField("Rotation").SetValue(snapshot, obstacle.transform.rotation);
        snapshotType.GetField("LocalUprightAxis").SetValue(snapshot, Vector3.up);
        snapshotType.GetField("InitialBottom").SetValue(snapshot,
            obstacle.GetComponent<Collider>().bounds.min.y);
        var snapshots = (System.Collections.IList)runtimeType
            .GetField("targets", Fields).GetValue(runtime);
        snapshots.Add(snapshot);
        Set("<ActiveTargetIndex>k__BackingField", 0);

        obstacle.transform.position += Vector3.down * 2f;
        Physics.SyncTransforms();
        runtimeType.GetMethod("EvaluateJudge", Fields).Invoke(runtime, null);

        Assert.AreEqual("Failed", State);
        StringAssert.Contains("target dropped", runtimeType.GetProperty("Detail").GetValue(runtime).ToString());
        Assert.IsFalse((bool)runtimeType.GetProperty("RequiresPassiveStop").GetValue(runtime));
        Assert.IsFalse((bool)snapshotType.GetField("Lifted").GetValue(snapshot));
    }

    [TestCase(0.019973f, false)]
    [TestCase(0.005f, false)]
    [TestCase(0.001f, true)]
    [TestCase(0f, true)]
    [TestCase(-0.002f, true)]
    public void SpeculativeContactGapDoesNotCountAsTouching(float separation, bool expected)
    {
        Type targetType = Type.GetType("ElderCareTargetItem, Assembly-CSharp", true);
        Assert.AreEqual(expected, targetType.GetMethod("IsPhysicalContactSeparation")
            .Invoke(null, new object[] { separation }));
    }

    [TestCase("手臂卡住")]
    [TestCase("夹爪卡住")]
    public void LocalActuatorViolationScoresWithoutStoppingTheRound(string reason)
    {
        Type scorerType = Type.GetType(
            "NavigationSimulation.CompetitionPracticeScorer, Assembly-CSharp", true);
        Component scorer = host.AddComponent(scorerType);
        scorerType.GetField("runtime", Fields).SetValue(scorer, runtime);
        scorerType.GetField("<Active>k__BackingField", Fields).SetValue(scorer, true);
        Set("scorer", scorer);
        runtimeType.GetMethod("RecordJudgeViolation").Invoke(runtime,
            new object[] { "actuator_stall", reason });
        Assert.AreEqual("Running", State);
        Assert.AreEqual(-10, scorerType.GetProperty("Total").GetValue(scorer));
    }

    [Test]
    public void RobotSelfContactDoesNotCountAsTableContact()
    {
        obstacle.transform.SetParent(host.transform);
        Contact();
        Assert.AreEqual("Running", State);
    }

    [Test]
    public void ContactWithGraspableObjectIsAllowed()
    {
        obstacle.SetActive(false);
        obstacle.AddComponent(Type.GetType("ElderCareTargetItem, Assembly-CSharp", true));
        Contact();
        Assert.AreEqual("Running", State);
    }

    [Test]
    public void CommandedWalkingWithoutDisplacementDoesNotEmergencyStop()
    {
        Type scorerType = Type.GetType(
            "NavigationSimulation.CompetitionPracticeScorer, Assembly-CSharp", true);
        Component scorer = host.AddComponent(scorerType);
        scorerType.GetField("runtime", Fields).SetValue(scorer, runtime);
        scorerType.GetField("<Active>k__BackingField", Fields).SetValue(scorer, true);
        Set("scorer", scorer);
        Command(0.15f);
        Motion();
        Set("robotStuckSeconds", 0f);
        Motion();
        Assert.AreEqual("Running", State);
        Assert.AreEqual(-10, scorerType.GetProperty("Total").GetValue(scorer));
    }

    [Test]
    public void StationaryManipulationIsNotStuckWalking()
    {
        Set("robotStuckSeconds", 0f);
        Motion();
        Motion();
        Assert.AreEqual("Running", State);
    }

    [Test]
    public void WalkingProgressResetsStuckTimer()
    {
        Command(0.15f);
        Motion();
        Set("robotStuckSeconds", 0f);
        host.transform.position = Vector3.forward * 0.15f;
        Motion();
        Assert.AreEqual("Running", State);
    }

    [Test]
    public void ImportedModelAxesDoNotTurnHorizontalYawIntoTilt()
    {
        obstacle.SetActive(false);
        Component target = obstacle.AddComponent(Type.GetType("ElderCareTargetItem, Assembly-CSharp", true));
        Type snapshotType = runtimeType.GetNestedType("TargetSnapshot", BindingFlags.NonPublic);
        object snapshot = Activator.CreateInstance(snapshotType);
        Quaternion initial = Quaternion.Euler(90f, 37f, 0f);
        snapshotType.GetField("Target").SetValue(snapshot, target);
        snapshotType.GetField("LocalUprightAxis").SetValue(snapshot, Quaternion.Inverse(initial) * Vector3.up);
        var snapshots = (System.Collections.IList)runtimeType.GetField("targets", Fields).GetValue(runtime);
        snapshots.Add(snapshot);
        obstacle.transform.rotation = Quaternion.Euler(0f, 80f, 0f) * initial;
        runtimeType.GetMethod("EvaluateJudge", Fields).Invoke(runtime, null);
        Assert.That((float)snapshotType.GetField("TiltDegrees").GetValue(snapshot), Is.LessThan(0.1f));
        obstacle.transform.rotation = Quaternion.Euler(60f, 0f, 0f) * initial;
        runtimeType.GetMethod("EvaluateJudge", Fields).Invoke(runtime, null);
        Assert.That((float)snapshotType.GetField("TiltDegrees").GetValue(snapshot), Is.EqualTo(60f).Within(0.1f));
    }
}
