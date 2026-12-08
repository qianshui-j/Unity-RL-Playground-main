using System;
using System.Collections;
using System.Net.WebSockets;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

public class OperatorWebSocketTests
{
    static readonly Type RuntimeType = Type.GetType(
        "NavigationSimulation.CompetitionRuntimeController, Assembly-CSharp", true);
    static readonly Type ServerType = Type.GetType(
        "NavigationSimulation.CompetitionWebSocketServer, Assembly-CSharp", true);
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
    GameObject host;
    Component runtime;
    Component server;

    [Serializable]
    sealed class Response
    {
        public bool success;
        public uint episode_id;
        public string state;
        public string message;
    }

    [SetUp]
    public void SetUp()
    {
        host = new GameObject("operator contract");
        host.SetActive(false);
        runtime = host.AddComponent(RuntimeType);
        server = host.AddComponent(ServerType);
        ServerType.GetField("runtime", Private).SetValue(server, runtime);
    }

    [TearDown]
    public void TearDown()
    {
        ServerType.GetMethod("OnDestroy", Private).Invoke(server, null);
        RuntimeType.GetMethod("OnDestroy", Private).Invoke(runtime, null);
        UnityEngine.Object.DestroyImmediate(host);
        Time.timeScale = 1;
    }

    Response Send(string json) => JsonUtility.FromJson<Response>(
        (string)ServerType.GetMethod("HandleCommand").Invoke(server, new object[] { json }));

    [Test]
    public void StatusWorksWithoutRosAndDoesNotMutateEpisode()
    {
        Response response = Send("{\"command\":\"status\"}");
        Assert.That(response.success, Is.True);
        Assert.That(response.episode_id, Is.EqualTo(1));
        Assert.That(response.state, Is.EqualTo("resetting"));
    }

    [TestCase("{}")]
    [TestCase("[]")]
    [TestCase("invalid")]
    [TestCase("{\"command\":\"reset\"}")]
    [TestCase("{\"command\":\"reset\",\"episode_id\":true}")]
    [TestCase("{\"command\":\"reset\",\"episode_id\":-1}")]
    [TestCase("{\"command\":\"reset\",\"episode_id\":1,\"seed\":4294967296}")]
    [TestCase("{\"command\":\"start\",\"episode_id\":1,\"target_index\":4}")]
    [TestCase("{\"command\":\"start\",\"episode_id\":1,\"target_index\":false}")]
    [TestCase("{\"command\":\"start\",\"episode_id\":1}")]
    [TestCase("{\"command\":\"unknown\",\"episode_id\":1}")]
    public void InvalidCommandsCannotMutateTheEpisode(string json)
    {
        Response response = Send(json);
        Assert.That(response.success, Is.False);
        Assert.That(response.episode_id, Is.EqualTo(1));
        Assert.That(response.state, Is.EqualTo("resetting"));
    }

    [Test]
    public void ResetRejectsStaleEpisodeAndDuplicateRequests()
    {
        SetState("Ready");
        Assert.That(Send("{\"command\":\"reset\",\"episode_id\":0}").success, Is.False);
        Response reset = Send("{\"command\":\"reset\",\"episode_id\":1}");
        Assert.That(reset.success, Is.True);
        Assert.That(reset.episode_id, Is.EqualTo(2));
        Assert.That(Send("{\"command\":\"reset\",\"episode_id\":1}").success, Is.False);
        Assert.That(Send("{\"command\":\"reset\",\"episode_id\":2}").success, Is.False);
    }

    [Test]
    public void PendingPauseCanBeWithdrawnWithoutFreezingAnActiveTrajectory()
    {
        SetState("Running");
        Assert.That(Send("{\"command\":\"pause\",\"episode_id\":1}").success, Is.True);
        Assert.That(RuntimeType.GetProperty("PauseRequested").GetValue(runtime), Is.True);
        Assert.That(Time.timeScale, Is.EqualTo(1));
        Assert.That(Send("{\"command\":\"resume\",\"episode_id\":1}").success, Is.True);
        Assert.That(RuntimeType.GetProperty("PauseRequested").GetValue(runtime), Is.False);
        Assert.That(Send("{\"command\":\"status\"}").state, Is.EqualTo("running"));
    }

    [Test]
    public void ResetWithoutSeedPreservesTheSelectedSeed()
    {
        SetState("Ready");
        Assert.That(Send("{\"command\":\"set_seed\",\"episode_id\":1,\"seed\":77}").success, Is.True);
        Assert.That(Send("{\"command\":\"reset\",\"episode_id\":1}").success, Is.True);
        Assert.That(RuntimeType.GetProperty("Seed").GetValue(runtime), Is.EqualTo(77u));
    }

    [Test]
    public void SetDistractorsTogglesModeInReadyStateAndRejectsInvalidPayloads()
    {
        SetState("Ready");
        Assert.That(Send("{\"command\":\"set_distractors\",\"episode_id\":1}").success, Is.False);
        Assert.That(Send("{\"command\":\"set_distractors\",\"episode_id\":1,\"enabled\":\"yes\"}").success, Is.False);

        string enabledJson = (string)ServerType.GetMethod("HandleCommand")
            .Invoke(server, new object[] { "{\"command\":\"set_distractors\",\"episode_id\":1,\"enabled\":true}" });
        StringAssert.Contains("\"success\":true", enabledJson);
        StringAssert.Contains("\"tabletop_distractors_enabled\":true", enabledJson);

        string disabledJson = (string)ServerType.GetMethod("HandleCommand")
            .Invoke(server, new object[] { "{\"command\":\"set_distractors\",\"episode_id\":1,\"enabled\":false}" });
        StringAssert.Contains("\"success\":true", disabledJson);
        StringAssert.Contains("\"tabletop_distractors_enabled\":false", disabledJson);

        SetState("Running");
        Assert.That(Send("{\"command\":\"set_distractors\",\"episode_id\":1,\"enabled\":true}").success, Is.False);
    }

    [Test]
    public void SeedChangesPlacementReproduciblyWhileFortyTwoKeepsTheBaseline()
    {
        MethodInfo offset = RuntimeType.GetMethod("SeededPlacementOffset",
            BindingFlags.Static | BindingFlags.NonPublic);
        bool changed = false;
        for (int index = 0; index < 4; index++)
        {
            Vector3 baseline = (Vector3)offset.Invoke(null, new object[] { 42u, index });
            Vector3 seven = (Vector3)offset.Invoke(null, new object[] { 7u, index });
            Vector3 sevenAgain = (Vector3)offset.Invoke(null, new object[] { 7u, index });
            Vector3 other = (Vector3)offset.Invoke(null, new object[] { 123u, index });
            Assert.That(baseline, Is.EqualTo(Vector3.zero));
            Assert.That(sevenAgain, Is.EqualTo(seven));
            Assert.That(Mathf.Abs(seven.x), Is.LessThanOrEqualTo(.04f));
            Assert.That(Mathf.Abs(seven.z), Is.LessThanOrEqualTo(.04f));
            changed |= Vector3.Distance(seven, other) > .01f;
        }
        Assert.That(changed, Is.True);
    }

    [Test]
    public void StatusReportsObstacleLayoutValidityAndPositionsWhenCaptured()
    {
        var chair = new GameObject("TestChair");
        try
        {
            chair.transform.SetPositionAndRotation(new Vector3(-1.2f, 0.47f, -0.35f), Quaternion.Euler(0f, 180f, 0f));
            BoxCollider collider = chair.AddComponent<BoxCollider>();
            collider.size = new Vector3(0.45f, 0.50f, 0.52f);
            Type movableType = Type.GetType("NavigationSimulation.MovableObstacleItem, Assembly-CSharp", true);
            Component item = chair.AddComponent(movableType);
            movableType.GetField("obstacleId").SetValue(item, "chair_test");

            Physics.SyncTransforms();
            RuntimeType.GetMethod("CaptureMovableObstacles", Private).Invoke(runtime, null);
            string rawJson = (string)ServerType.GetMethod("HandleCommand")
                .Invoke(server, new object[] { "{\"command\":\"status\"}" });
            StringAssert.Contains("\"obstacle_layout_valid\":true", rawJson);
            StringAssert.Contains("\"obstacle_layout_attempts\":0", rawJson);
            StringAssert.Contains("\"obstacle_positions_unity\":{", rawJson);
            StringAssert.Contains("\"chair_test\":[", rawJson);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(chair);
        }
    }

    [Test]
    public void PendingPauseCannotResumeAnEpisodeThatFailedWhileStopping()
    {
        SetState("Running");
        Assert.That(Send("{\"command\":\"pause\",\"episode_id\":1}").success, Is.True);
        SetState("Failed");
        Assert.That(Send("{\"command\":\"resume\",\"episode_id\":1}").success, Is.False);
        Assert.That(Send("{\"command\":\"status\"}").state, Is.EqualTo("failed"));
    }

    [Test]
    public void LocalCompletionFreezesTimeAndSurvivesUpdatesUntilReset()
    {
        SetState("Running");
        RuntimeType.GetField("episodeStartedAt", Private).SetValue(runtime,
            Time.realtimeSinceStartup - 12f);
        RuntimeType.GetMethod("CompleteDelivery", Private).Invoke(runtime, null);
        Assert.That(Send("{\"command\":\"status\"}").state, Is.EqualTo("stopped"));
        Assert.That(RuntimeType.GetProperty("DeliveryCompleted").GetValue(runtime), Is.True);
        Assert.That(Time.timeScale, Is.Zero);
        float elapsed = (float)RuntimeType.GetProperty("ElapsedTimeSeconds").GetValue(runtime);
        Assert.That(elapsed, Is.GreaterThanOrEqualTo(12f));
        RuntimeType.GetField("episodeTimeoutSeconds").SetValue(runtime, 1f);
        RuntimeType.GetField("episodeStartedAt", Private).SetValue(runtime,
            Time.realtimeSinceStartup - 100f);
        RuntimeType.GetMethod("Update", Private).Invoke(runtime, null);
        Assert.That(RuntimeType.GetProperty("ElapsedTimeSeconds").GetValue(runtime), Is.EqualTo(elapsed));
        Assert.That(Send("{\"command\":\"resume\",\"episode_id\":1}").success, Is.False);
        Assert.That(Send("{\"command\":\"reset\",\"episode_id\":1}").success, Is.True);
        Assert.That(RuntimeType.GetProperty("DeliveryCompleted").GetValue(runtime), Is.False);
        Assert.That(RuntimeType.GetProperty("ElapsedTimeSeconds").GetValue(runtime), Is.EqualTo(0f));
        Assert.That(Time.timeScale, Is.GreaterThan(0f));
    }

    [Test]
    public void DisablingTheEndpointClosesTheListenerAndAllowsReenable()
    {
        ServerType.GetMethod("Start", Private).Invoke(server, null);
        Assert.That(ServerType.GetProperty("IsListening").GetValue(server), Is.True);
        ServerType.GetMethod("OnDisable", Private).Invoke(server, null);
        Assert.That(ServerType.GetProperty("IsListening").GetValue(server), Is.False);
        ServerType.GetMethod("OnEnable", Private).Invoke(server, null);
        Assert.That(ServerType.GetProperty("IsListening").GetValue(server), Is.True);
    }

    [UnityTest]
    public IEnumerator RealWebSocketAcceptsFragmentedJsonAndReturnsStatus()
    {
        ServerType.GetMethod("Start", Private).Invoke(server, null);
        Task<string> response = Task.Run(async () =>
        {
            using (var socket = new ClientWebSocket())
            using (var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(8)))
            {
                await socket.ConnectAsync(new Uri("ws://127.0.0.1:8765/operator/"), timeout.Token);
                byte[] first = Encoding.UTF8.GetBytes("{\"command\":");
                byte[] last = Encoding.UTF8.GetBytes("\"status\"}");
                await socket.SendAsync(new ArraySegment<byte>(first), WebSocketMessageType.Text,
                    false, timeout.Token);
                await socket.SendAsync(new ArraySegment<byte>(last), WebSocketMessageType.Text,
                    true, timeout.Token);
                byte[] buffer = new byte[4096];
                WebSocketReceiveResult received = await socket.ReceiveAsync(
                    new ArraySegment<byte>(buffer), timeout.Token);
                return Encoding.UTF8.GetString(buffer, 0, received.Count);
            }
        });
        double deadline = UnityEditor.EditorApplication.timeSinceStartup + 10;
        while (!response.IsCompleted && UnityEditor.EditorApplication.timeSinceStartup < deadline)
        {
            ServerType.GetMethod("Update", Private).Invoke(server, null);
            yield return null;
        }
        Assert.That(response.IsCompleted, Is.True, "WebSocket exchange timed out");
        Assert.That(response.IsFaulted, Is.False, response.Exception?.ToString());
        Assert.That(JsonUtility.FromJson<Response>(response.Result).success, Is.True);
    }

    void SetState(string value) => RuntimeType.GetProperty("State").SetValue(runtime,
        Enum.Parse(RuntimeType.GetNestedType("RuntimeState"), value));
}
