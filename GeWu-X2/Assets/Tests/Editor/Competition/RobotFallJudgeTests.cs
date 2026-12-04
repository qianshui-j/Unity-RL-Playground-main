using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class RobotFallJudgeTests
{
    GameObject host;
    GameObject robot;
    Component runtime;
    Type runtimeType;
    const BindingFlags Fields = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("Judge test");
        host.SetActive(false);
        robot = new GameObject("Robot test");
        robot.transform.position = Vector3.up;
        runtimeType = Type.GetType("NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
        runtime = host.AddComponent(runtimeType);
        Set("robotBody", robot.AddComponent<ArticulationBody>());
        Set("initialAgentPosition", Vector3.up);
        Set("<State>k__BackingField", Enum.Parse(runtimeType.GetNestedType("RuntimeState"), "Running"));
    }

    [TearDown]
    public void TearDown()
    {
        UnityEngine.Object.DestroyImmediate(host);
        UnityEngine.Object.DestroyImmediate(robot);
    }

    void Set(string name, object value) => runtimeType.GetField(name, Fields).SetValue(runtime, value);
    void Evaluate() => runtimeType.GetMethod("EvaluateRobotFall", Fields).Invoke(runtime, null);
    string State => runtimeType.GetProperty("State").GetValue(runtime).ToString();

    [Test]
    public void NormalRoundDefaultsToFiveMinutes()
    {
        Assert.AreEqual(300f, runtimeType.GetField("episodeTimeoutSeconds", Fields).GetValue(runtime));
    }

    [TestCase(42f)]
    [TestCase(242f)]
    public void PausedNormalRoundDoesNotExpireThroughThePracticeScorer(float elapsed)
    {
        float now = Time.realtimeSinceStartup;
        Set("episodeStartedAt", now - elapsed);
        Set("episodeTimeoutSeconds", 600f);
        Set("pausedAt", now);
        Set("<State>k__BackingField", Enum.Parse(runtimeType.GetNestedType("RuntimeState"), "Paused"));
        Type scorerType = Type.GetType("NavigationSimulation.CompetitionPracticeScorer, Assembly-CSharp", true);
        Component scorer = host.AddComponent(scorerType);
        scorerType.GetField("runtime", Fields).SetValue(scorer, runtime);
        scorerType.GetField("startedAt", Fields).SetValue(scorer, now - 300f);
        scorerType.GetField("<Active>k__BackingField", Fields).SetValue(scorer, true);
        Set("scorer", scorer);
        Assert.AreEqual(elapsed, (float)scorerType.GetProperty("ElapsedSeconds").GetValue(scorer), .001f);
        runtimeType.GetMethod("Update", Fields).Invoke(runtime, null);
        Assert.AreEqual("Paused", State);
    }

    [Test]
    public void NormalGaitTiltDoesNotFail()
    {
        robot.transform.rotation = Quaternion.Euler(15f, 70f, 15f);
        Set("robotFallStableSeconds", 0f);
        Evaluate();
        Assert.AreEqual("Running", State);
    }

    [Test]
    public void BriefTiltIsFilteredAndRecoveryClearsTimer()
    {
        robot.transform.rotation = Quaternion.Euler(65f, 0f, 0f);
        Evaluate();
        Assert.AreEqual("Running", State);
        robot.transform.rotation = Quaternion.identity;
        Evaluate();
        Assert.AreEqual(-1f, runtimeType.GetField("robotFallStartedAt", Fields).GetValue(runtime));
    }

    [TestCase(true)]
    [TestCase(false)]
    public void SustainedTiltOrCollapsedHeightFails(bool tilt)
    {
        if (tilt)
            robot.transform.rotation = Quaternion.Euler(65f, 0f, 0f);
        else
            robot.transform.position = new Vector3(0f, 0.4f, 0f);
        Set("robotFallStableSeconds", 0f);
        Evaluate();
        Assert.AreEqual("Failed", State);
        Assert.IsTrue((bool)runtimeType.GetProperty("RequiresPassiveStop").GetValue(runtime));
        StringAssert.Contains("机器人跌倒", runtimeType.GetProperty("Detail").GetValue(runtime).ToString());
    }

    [Test]
    public void LaterFailureDoesNotOverwriteFallReason()
    {
        runtimeType.GetMethod("Fail").Invoke(runtime, new object[] { "机器人跌倒" });
        runtimeType.GetMethod("Fail").Invoke(runtime, new object[] { "episode timeout" });
        Assert.AreEqual("机器人跌倒", runtimeType.GetProperty("Detail").GetValue(runtime));
    }
}
