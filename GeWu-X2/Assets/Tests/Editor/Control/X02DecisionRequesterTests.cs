using System;
using System.Reflection;
using NUnit.Framework;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using Unity.Sentis;
using UnityEditor;
using UnityEngine;

public class X02DecisionRequesterTests
{
    private const BindingFlags Private = BindingFlags.NonPublic | BindingFlags.Instance;
    private readonly Type requesterType = Type.GetType(
        "NavigationSimulation.X02DecisionRequester, Assembly-CSharp", true);
    private readonly Type gaitType = Type.GetType("X02LocomotionAgent, Assembly-CSharp", true);
    private GameObject host;
    private Component gait;
    private DecisionRequester requester;
    private BehaviorParameters behavior;
    private bool academyWasInitialized;
    private float initialPhysicsStep;

    [SetUp]
    public void SetUp()
    {
        academyWasInitialized = Academy.IsInitialized;
        initialPhysicsStep = Time.fixedDeltaTime;
        Time.fixedDeltaTime = .01f;
        host = new GameObject("Idle decision test");
        host.SetActive(false);
        gait = host.AddComponent(gaitType);
        requester = (DecisionRequester)host.AddComponent(requesterType);
        behavior = host.GetComponent<BehaviorParameters>();
        behavior.DeterministicInference = true;
        typeof(BehaviorParameters).GetField("m_Model", Private).SetValue(behavior,
            AssetDatabase.LoadAssetAtPath<ModelAsset>("Assets/RobotModel/Policy/X02LocomotionPolicy.onnx"));
        gaitType.GetField("competitionMode").SetValue(gait, true);
        gaitType.GetField("walkingPhysicsStepSeconds").SetValue(gait, .01f);
        gaitType.GetField("stationaryHold", Private).SetValue(gait, true);
        requester.DecisionPeriod = 1;
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(host);
        Time.fixedDeltaTime = initialPhysicsStep;
        if (!academyWasInitialized && Academy.IsInitialized) Academy.Instance.Dispose();
    }

    private bool Request(string method, int step = 0) =>
        (bool)requesterType.GetMethod(method, Private).Invoke(requester,
            new object[] { new DecisionRequester.DecisionRequestContext { AcademyStepCount = step } });

    [TestCase(true)]
    [TestCase(false)]
    public void HoldingSkipsInferenceButKeepsStandingActions(bool freezeRoot)
    {
        gaitType.GetField("freezeStationaryRoot").SetValue(gait, freezeRoot);
        requester.TakeActionsBetweenDecisions = false;
        Assert.That(Request("ShouldRequestDecision"), Is.False);
        Assert.That(Request("ShouldRequestAction"), Is.True);
    }

    [Test]
    public void MovingResumesFreshDecisionsAtTheConfiguredCadence()
    {
        Assert.That(Request("ShouldRequestDecision"), Is.False);
        gaitType.GetMethod("SetLocomotionCommand").Invoke(gait, new object[] { .2f, 0f, 0f });
        Assert.That(Request("ShouldRequestDecision"), Is.True);
        requester.DecisionPeriod = 3;
        requester.DecisionStep = 1;
        Assert.That(Request("ShouldRequestDecision", 0), Is.False);
        Assert.That(Request("ShouldRequestDecision", 1), Is.True);
        Assert.That(Request("ShouldRequestDecision", 2), Is.False);
        requester.TakeActionsBetweenDecisions = false;
        Assert.That(Request("ShouldRequestAction", 0), Is.False);
        Assert.That(Request("ShouldRequestAction", 1), Is.True);
        Assert.That(Request("ShouldRequestAction", 2), Is.False);
    }

    [Test]
    public void TrainingAndStochasticPoliciesRetainNormalDecisions()
    {
        gaitType.GetField("train").SetValue(gait, true);
        Assert.That(Request("ShouldRequestDecision"), Is.True);
        gaitType.GetField("train").SetValue(gait, false);
        behavior.DeterministicInference = false;
        Assert.That(Request("ShouldRequestDecision"), Is.True);
    }

    [Test]
    public void StackedObservationsKeepUpdatingDuringHold()
    {
        behavior.BrainParameters.NumStackedVectorObservations = 2;
        Assert.That(Request("ShouldRequestDecision"), Is.True);
    }

    [TestCase(0f, false, true)]
    [TestCase(4f, false, false)]
    [TestCase(0f, true, false)]
    public void ModelGuardRejectsMemoryOrAdditionalInputs(float memory, bool recurrentInput, bool expected)
    {
        var model = new Model();
        model.inputs.Add(new Model.Input { name = "obs_0", index = 0 });
        if (recurrentInput) model.inputs.Add(new Model.Input { name = "recurrent_in", index = 1 });
        model.outputs.Add(new Model.Output { name = "memory_size", index = 2 });
        model.outputs.Add(new Model.Output { name = "deterministic_continuous_actions", index = 3 });
        var constant = new Constant(2, new TensorShape(1), new[] { memory });
        model.constants.Add(constant);
        try
        {
            bool actual = (bool)requesterType.GetMethod("IsMemorylessPolicy",
                BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, new object[] { model });
            Assert.That(actual, Is.EqualTo(expected));
        }
        finally { constant.weights.Dispose(); }
    }

    [Test]
    public void MissingMemoryDeclarationDoesNotOptIntoSkipping()
    {
        var model = new Model();
        model.inputs.Add(new Model.Input { name = "obs_0", index = 0 });
        Assert.That((bool)requesterType.GetMethod("IsMemorylessPolicy",
            BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, new object[] { model }), Is.False);
    }
}
