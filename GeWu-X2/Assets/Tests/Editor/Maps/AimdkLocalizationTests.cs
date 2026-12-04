using System;
using System.Collections;
using System.IO;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class AimdkLocalizationTests
{
    static Type Runtime(string name) => Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);
    static object Call(object target, string name, params object[] args) =>
        target.GetType().GetMethod(name).Invoke(target, args);
    static object Field(object target, string name) => target.GetType().GetField(name).GetValue(target);
    static void Set(object target, string name, object value) => target.GetType().GetField(name).SetValue(target, value);
    static T Property<T>(object target, string name) => (T)target.GetType().GetProperty(name).GetValue(target);
    object map, truth, estimate;

    [SetUp]
    public void SetUp()
    {
        object catalog = Activator.CreateInstance(Runtime("StoredMapCatalog"),
            Path.Combine(Application.streamingAssetsPath, "AimdkMaps"));
        map = Call(catalog, "FindById", 1UL);
        Vector3 point = (Vector3)Call(map, "PixelToMap", 51.0, 26.0);
        truth = Call(map, "WorldPose", new Vector3(-point.y, 0.9f, point.x), Quaternion.identity);
        estimate = Activator.CreateInstance(truth.GetType());
        Set(Field(estimate, "position"), "x", 51.0);
        Set(Field(estimate, "position"), "y", 26.0);
        Set(Field(estimate, "orientation"), "w", 1.0);
    }

    [Test]
    public void InitialEstimateRequiresCommandAndLiveAdmissionWindow()
    {
        object state = Activator.CreateInstance(Runtime("MapLocalization"));
        Assert.IsFalse((bool)Call(state, "Accept", estimate, truth, 100.0));
        Call(state, "Begin", map, 100.0);
        Assert.IsFalse((bool)Call(state, "Accept", estimate, truth, 100.99));
        Assert.AreEqual("waiting_for_pose", Property<string>(state, "State"));
        Assert.IsTrue((bool)Call(state, "Accept", estimate, truth, 101.0));
        Assert.IsTrue(Property<bool>(state, "IsLocated"));
        Assert.IsFalse((bool)Call(state, "Accept", estimate, truth, 102.0));
    }

    [TestCase("outside")]
    [TestCase("nan")]
    [TestCase("height")]
    [TestCase("quaternion")]
    [TestCase("distance")]
    [TestCase("yaw")]
    [TestCase("invalid_truth")]
    public void InvalidInitialEstimateCannotProduceLocalization(string failure)
    {
        object state = Activator.CreateInstance(Runtime("MapLocalization"));
        Call(state, "Begin", map, 100.0);
        if (failure == "outside") Set(Field(estimate, "position"), "x", -1.0);
        if (failure == "nan") Set(Field(estimate, "position"), "x", double.NaN);
        if (failure == "height") Set(Field(estimate, "position"), "z", 1.0);
        if (failure == "quaternion") Set(Field(estimate, "orientation"), "w", 0.0);
        if (failure == "distance") Set(Field(truth, "position"), "x", 10.0);
        if (failure == "yaw")
        {
            Set(Field(estimate, "orientation"), "w", 0.0);
            Set(Field(estimate, "orientation"), "z", 1.0);
        }
        if (failure == "invalid_truth") Set(Field(truth, "position"), "z", double.PositiveInfinity);
        Assert.IsFalse((bool)Call(state, "Accept", estimate, truth, 101.0));
        Assert.AreEqual("failed", Property<string>(state, "State"));
        Assert.IsNotEmpty(Property<string>(state, "Error"));
    }

    [Test]
    public void RepeatSwitchTimeoutResetAndRecoveryRequireFreshInitialEstimate()
    {
        object state = Activator.CreateInstance(Runtime("MapLocalization"));
        Call(state, "Begin", map, 0.0);
        Assert.IsTrue((bool)Call(state, "Accept", estimate, truth, 1.0));
        long generation = Property<long>(state, "Generation");
        Call(state, "Begin", map, 2.0);
        Assert.IsFalse(Property<bool>(state, "IsLocated"));
        Assert.Greater(Property<long>(state, "Generation"), generation);
        Assert.IsFalse((bool)Call(state, "Advance", 17.0));
        Assert.IsTrue((bool)Call(state, "Advance", 17.01));
        Assert.IsFalse((bool)Call(state, "Accept", estimate, truth, 18.0));
        Call(state, "Begin", null, 19.0);
        Assert.AreEqual("failed", Property<string>(state, "State"));
        Assert.IsNull(Property<object>(state, "Map"));
        Call(state, "Reset");
        Assert.AreEqual("idle", Property<string>(state, "State"));
        Call(state, "Begin", map, 20.0);
        Assert.IsTrue((bool)Call(state, "Accept", estimate, truth, 21.0));
    }

    static GameObject Robot()
    {
        var host = new GameObject("Localization test robot");
        host.SetActive(false);
        Transform parent = host.transform;
        Type linkType = Type.GetType("Unity.Robotics.UrdfImporter.UrdfLink, Unity.Robotics.UrdfImporter", true);
        foreach (string link in new[] { "pelvis", "waist_yaw_link", "waist_pitch_link",
            "torso_link", "head_yaw_link", "head_pitch_link" })
        {
            var child = new GameObject(link);
            child.transform.SetParent(parent);
            child.AddComponent(linkType);
            parent = child.transform;
        }
        Find(host, "pelvis").SetPositionAndRotation(new Vector3(-1.725f, 0.7f, 0.525f),
            Quaternion.Euler(12, 30, -7));
        Find(host, "torso_link").SetPositionAndRotation(new Vector3(-1.725f, 0.9f, 0.525f),
            Quaternion.Euler(-15, 0, 9));
        return host;
    }

    static Transform Find(GameObject host, string name) =>
        Array.Find(host.GetComponentsInChildren<Transform>(true), child => child.name == name);

    static Quaternion Rotation(object q) => new Quaternion((float)(double)Field(q, "x"),
        (float)(double)Field(q, "y"), (float)(double)Field(q, "z"), (float)(double)Field(q, "w"));
    static Vector3 Position(object p) => new Vector3((float)(double)Field(p, "x"),
        (float)(double)Field(p, "y"), (float)(double)Field(p, "z"));

    [Test]
    public void RuntimeMechanicalGripperLinksAreIncludedAndVisualDuplicatesAreExcluded()
    {
        GameObject host = Robot();
        try
        {
            var wrist = new GameObject("right_wrist_roll_link");
            wrist.transform.SetParent(Find(host, "torso_link"));
            wrist.AddComponent(Type.GetType("Unity.Robotics.UrdfImporter.UrdfLink, Unity.Robotics.UrdfImporter", true));
            var tool = new GameObject("R_omnipicker_base_link");
            tool.transform.SetParent(wrist.transform);
            var finger = new GameObject("narrow1_Link");
            finger.transform.SetParent(tool.transform);
            finger.AddComponent<ArticulationBody>();
            var segment = new GameObject("R_hand_narrow2_Link");
            segment.transform.SetParent(finger.transform);
            var pad = new GameObject("R_hand_narrow3_Link");
            pad.transform.SetParent(segment.transform);
            new GameObject("narrow2_Link").transform.SetParent(segment.transform);
            var leftTool = new GameObject("L_omnipicker_base_link");
            leftTool.transform.SetParent(Find(host, "torso_link"));
            var leftFinger = new GameObject("narrow1_Link");
            leftFinger.transform.SetParent(leftTool.transform);
            leftFinger.AddComponent<ArticulationBody>();
            new GameObject("narrow1_Link").transform.SetParent(finger.transform);
            var visuals = new GameObject("Visuals");
            visuals.transform.SetParent(wrist.transform);
            new GameObject("R_omnipicker_base_link").transform.SetParent(visuals.transform);
            object frames = Activator.CreateInstance(Runtime("SimulationRobotFrames"), new object[] { host.transform });
            Type timeType = Type.GetType("RosMessageTypes.BuiltinInterfaces.TimeMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
            var byChild = new System.Collections.Generic.Dictionary<string, object>();
            foreach (object frame in (IEnumerable)Call(frames, "CaptureBody", Activator.CreateInstance(timeType)))
                byChild.Add((string)Field(frame, "child_frame_id"), frame);
            Assert.AreEqual("x2_measured/right_wrist_roll_link",
                Field(Field(byChild["x2_measured/R_omnipicker_base_link"], "header"), "frame_id"));
            Assert.AreEqual("x2_measured/R_omnipicker_base_link",
                Field(Field(byChild["x2_measured/R_hand_narrow1_Link"], "header"), "frame_id"));
            Assert.AreEqual("x2_measured/L_omnipicker_base_link",
                Field(Field(byChild["x2_measured/L_hand_narrow1_Link"], "header"), "frame_id"));
            Assert.AreEqual("x2_measured/R_hand_narrow1_Link",
                Field(Field(byChild["x2_measured/R_hand_narrow2_Link"], "header"), "frame_id"));
            Assert.AreEqual("x2_measured/R_hand_narrow2_Link",
                Field(Field(byChild["x2_measured/R_hand_narrow3_Link"], "header"), "frame_id"));
            Assert.AreEqual(13, byChild.Count, "Only mechanical links, not duplicate mesh children, may be added.");
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [Test]
    public void SavedSceneExportsEverySdkMechanicalGripperLink()
    {
        var scene = UnityEditor.SceneManagement.EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        GameObject robot = Array.Find(scene.GetRootGameObjects(), root => Find(root, "torso_link") != null);
        Assert.IsNotNull(robot);
        object frames = Activator.CreateInstance(Runtime("SimulationRobotFrames"), new object[] { robot.transform });
        Type timeType = Type.GetType("RosMessageTypes.BuiltinInterfaces.TimeMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
        var children = new System.Collections.Generic.HashSet<string>();
        foreach (object frame in (IEnumerable)Call(frames, "CaptureBody", Activator.CreateInstance(timeType)))
            Assert.IsTrue(children.Add((string)Field(frame, "child_frame_id")), "A child must have one parent.");
        var urdf = new System.Xml.XmlDocument();
        urdf.Load(Path.Combine(Application.dataPath,
            "../../example/ros2_ws/src/x2_grasp/urdf/x2_ultra_plus_omnipicker_omnipicker.urdf"));
        var links = urdf.SelectNodes("/robot/link[starts-with(@name, 'L_hand_') or starts-with(@name, 'R_hand_')]");
        Assert.AreEqual(20, links.Count);
        foreach (System.Xml.XmlNode link in links)
            Assert.IsTrue(children.Contains("x2_measured/" + link.Attributes["name"].Value),
                "Missing mechanical gripper frame: " + link.Attributes["name"].Value);
    }

    [TestCase(false)]
    [TestCase(true)]
    public void MeasuredTorsoChainReconstructsActualBaseWithoutNavigationFrames(bool registered)
    {
        if (registered)
        {
            string directory = Path.Combine(Application.streamingAssetsPath, "AimdkMaps");
            object definition = JsonUtility.FromJson(File.ReadAllText(Path.Combine(directory, "eldercare.json")),
                Runtime("StoredMapDefinition"));
            Set(definition, "mapFromWorldTranslation", new Vector3(2, -3, 0.4f));
            Set(definition, "mapFromWorldYaw", 0.7f);
            map = Activator.CreateInstance(Runtime("StoredMap"), JsonUtility.ToJson(definition), directory);
        }
        GameObject host = Robot();
        try
        {
            object frames = Activator.CreateInstance(Runtime("SimulationRobotFrames"), new object[] { host.transform });
            Type timeType = Type.GetType("RosMessageTypes.BuiltinInterfaces.TimeMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
            var byChild = new System.Collections.Generic.Dictionary<string, object>();
            foreach (object frame in (IEnumerable)Call(frames, "CaptureBody", Activator.CreateInstance(timeType)))
                byChild.Add((string)Field(frame, "child_frame_id"), frame);
            Transform torso = Find(host, "torso_link"), pelvis = Find(host, "pelvis");
            object torsoPose = Call(map, "WorldPose", torso.position, torso.rotation);
            Vector3 position = Position(Field(torsoPose, "position"));
            Quaternion rotation = Rotation(Field(torsoPose, "orientation"));
            foreach (string link in new[] { "waist_pitch_link", "waist_yaw_link", "pelvis" })
            {
                object transform = Field(byChild["x2_measured/" + link], "transform");
                position += rotation * Position(Field(transform, "translation"));
                rotation *= Rotation(Field(transform, "rotation"));
            }
            object expected = Call(map, "WorldPose", pelvis.position, pelvis.rotation);
            Assert.Less(Vector3.Distance(position, Position(Field(expected, "position"))), 1e-5);
            Assert.Less(Quaternion.Angle(rotation, Rotation(Field(expected, "orientation"))), 0.01);
            object baseTransform = Field(byChild["base_link"], "transform");
            Assert.Less(Position(Field(baseTransform, "translation")).magnitude, 1e-6);
            Assert.Less(Quaternion.Angle(Rotation(Field(baseTransform, "rotation")), Quaternion.identity), 0.01);
            Assert.AreEqual("x2_measured/pelvis", Field(Field(byChild["base_link"], "header"), "frame_id"));
            Assert.That(position.z, Is.GreaterThan(0.5), "Base height must not be projected to the floor.");
            Assert.IsFalse(byChild.ContainsKey("nav_base_link"));
            Assert.IsFalse(byChild.ContainsKey("x2_measured/nav_base"));
            Assert.AreNotEqual("base_link", Field(Field(byChild["x2_measured/pelvis"], "header"), "frame_id"));
        }
        finally { UnityEngine.Object.DestroyImmediate(host); }
    }

    [Test]
    public void PhysicsTickPublishesFreshTorsoPoseWithoutWaitingForRenderUpdate()
    {
        GameObject host = Robot();
        Type connectionType = Type.GetType("X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        Component existing = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component, ros = null;
        try
        {
            Component publisher = host.AddComponent(Runtime("AimdkLocalizationPublisher"));
            Call(publisher, "EnsureTransportRegistered");
            ros = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
            Call(Property<object>(publisher, "Localization"), "Begin", map, Time.realtimeSinceStartupAsDouble - 2);
            Call(publisher, "ReceiveInitialPose", estimate);
            Type type = publisher.GetType();
            Type timeType = Type.GetType("RosMessageTypes.BuiltinInterfaces.TimeMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
            object previous = Activator.CreateInstance(timeType);
            Set(previous, "sec", -1);
            type.GetField("previousStamp", BindingFlags.Instance | BindingFlags.NonPublic).SetValue(publisher, previous);
            type.GetField("nextPublish", BindingFlags.Instance | BindingFlags.NonPublic)
                .SetValue(publisher, Time.realtimeSinceStartupAsDouble - .01);
            Transform torso = Find(host, "torso_link");
            torso.SetPositionAndRotation(new Vector3(-1.6f, .95f, .6f), Quaternion.Euler(7, 22, -5));
            MethodInfo tick = type.GetMethod("FixedUpdate", BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.IsNotNull(tick, "Localization must also sample between physics steps under render load.");
            tick.Invoke(publisher, null);
            object sender = Property<object>(Call(ros, "GetTopic", "/slam/lidar_odom"), "MessageSender");
            var args = new object[] { null };
            Assert.IsTrue((bool)sender.GetType().GetMethod("PeekNextMessageToSend").Invoke(sender, args));
            object actual = Field(Field(args[0], "pose"), "pose");
            object expected = Call(map, "WorldPose", torso.position, torso.rotation);
            Assert.Less(Vector3.Distance(Position(Field(actual, "position")), Position(Field(expected, "position"))), 1e-6);
            Assert.Less(Quaternion.Angle(Rotation(Field(actual, "orientation")), Rotation(Field(expected, "orientation"))), .01);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existing == null && ros != null) UnityEngine.Object.DestroyImmediate(ros.gameObject);
        }
    }

    [Test]
    public void PublisherIsAbsentBeforeLocalizationAndResetCannotReplayOldOutput()
    {
        GameObject host = Robot();
        Type connectionType = Type.GetType("X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        Component existing = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component, ros = null;
        try
        {
            Component publisher = host.AddComponent(Runtime("AimdkLocalizationPublisher"));
            Call(publisher, "EnsureTransportRegistered");
            ros = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
            object command = Call(ros, "GetTopic", "/integrated_command");
            Assert.IsTrue(Property<bool>(command, "IsSubscriberReliable"));
            Assert.IsTrue(Property<bool>(command, "IsSubscriberLatched"));
            Assert.AreEqual(1, Property<int>(command, "SubscriberDepth"));
            Assert.IsNull(Call(ros, "GetTopic", "/slam/lidar_odom"));
            object state = Property<object>(publisher, "Localization");
            Call(state, "Begin", map, Time.realtimeSinceStartupAsDouble - 2);
            Call(publisher, "ReceiveInitialPose", estimate);
            object topic = Call(ros, "GetTopic", "/slam/lidar_odom");
            Assert.IsTrue(Property<bool>(topic, "IsPublisher"));
            Assert.IsTrue(Property<bool>(topic, "IsPublisherReliable"));
            Assert.IsTrue(Property<bool>(topic, "IsPublisherLatched"));
            object sender = Property<object>(topic, "MessageSender");
            Type timeType = Type.GetType("RosMessageTypes.BuiltinInterfaces.TimeMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
            object stamp = Activator.CreateInstance(timeType);
            Set(stamp, "sec", 100);
            object tfTopic = Call(ros, "GetTopic", "/tf");
            object tfSender = Property<object>(tfTopic, "MessageSender");
            var queue = (ICollection)tfSender.GetType().GetField("m_OutgoingMessages",
                BindingFlags.Instance | BindingFlags.NonPublic).GetValue(tfSender);
            Call(publisher, "PublishBodyTransforms", stamp);
            int count = queue.Count;
            Call(publisher, "PublishBodyTransforms", stamp);
            Assert.AreEqual(count, queue.Count, "A repeated sample timestamp must not republish TF.");
            Assert.Greater(count, 0);
            Call(publisher, "ResetLocalization");
            Assert.IsFalse(Property<bool>(topic, "IsPublisher"));
            Call(sender, "PrepareLatchMessage");
            var args = new object[] { null };
            Assert.IsFalse((bool)sender.GetType().GetMethod("PeekNextMessageToSend").Invoke(sender, args));
            Call(state, "Begin", map, Time.realtimeSinceStartupAsDouble - 2);
            Call(publisher, "ReceiveInitialPose", estimate);
            Assert.IsTrue(Property<bool>(topic, "IsPublisher"));
            Assert.AreNotSame(sender, Property<object>(topic, "MessageSender"));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existing == null && ros != null) UnityEngine.Object.DestroyImmediate(ros.gameObject);
        }
    }
}
