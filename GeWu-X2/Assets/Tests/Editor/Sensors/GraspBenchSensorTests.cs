using System;
using System.Reflection;
using System.Linq;
using NUnit.Framework;
using UnityEngine;

public class GraspBenchSensorTests
{
    [TestCase(10.0)]
    [TestCase(30000.0)]
    [TestCase(60000.0)]
    public void JawContactFreshnessAcceptsPreviousTickAfterLongUptimeButRejectsOlderSeeds(double now)
    {
        Type type = Type.GetType("NavigationSimulation.GripperJawContactSensor, Assembly-CSharp", true);
        MethodInfo fresh = type.GetMethod("ContactTimeIsFresh", BindingFlags.Static | BindingFlags.NonPublic);
        const float step = .005f;
        Assert.IsTrue((bool)fresh.Invoke(null, new object[] { now, now - step, step }));
        Assert.IsTrue((bool)fresh.Invoke(null, new object[] { now, now, step }));
        Assert.IsFalse((bool)fresh.Invoke(null, new object[] { now, now - 2 * step, step }));
        Assert.IsFalse((bool)fresh.Invoke(null, new object[] { now, now + step, step }));
        Assert.IsFalse((bool)fresh.Invoke(null, new object[] { now, -1.0, step }));
        Assert.IsFalse((bool)fresh.Invoke(null, new object[] { now, double.NaN, step }));
    }

    [Test]
    public void JawSensorIncludesBothPadShapesAndRejectsUnrelatedCollider()
    {
        GameObject host = new GameObject("jaw sensor");
        GameObject second = new GameObject("second pad");
        GameObject foreign = new GameObject("other link");
        try
        {
            Type type = Type.GetType("NavigationSimulation.GripperJawContactSensor, Assembly-CSharp", true);
            Component sensor = host.AddComponent(type);
            Collider firstShape = host.AddComponent<BoxCollider>();
            Collider secondShape = second.AddComponent<BoxCollider>();
            Collider otherShape = foreign.AddComponent<BoxCollider>();
            type.GetField("sensingColliders").SetValue(sensor, new[] { firstShape, secondShape });
            MethodInfo senses = type.GetMethod("Senses");
            Assert.IsTrue((bool)senses.Invoke(sensor, new object[] { firstShape }));
            Assert.IsTrue((bool)senses.Invoke(sensor, new object[] { secondShape }));
            Assert.IsFalse((bool)senses.Invoke(sensor, new object[] { otherShape }));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(second);
            UnityEngine.Object.DestroyImmediate(foreign);
        }
    }

    [Test]
    public void NativeRosWritesPreservePayloadAndDoNotLeakPreviousLargeFrame()
    {
        Type serializerType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.MessageGeneration.MessageSerializer, X02.Robotics.ROS2ZenohConnector.MessageGeneration", true);
        Type senderType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.TopicMessageSender, X02.Robotics.ROS2ZenohConnector", true);
        Type messageType = Type.GetType(
            "RosMessageTypes.Std.UInt8MultiArrayMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);
        object serializer = Activator.CreateInstance(serializerType);
        object sender = Activator.CreateInstance(senderType, "/sensor/topic", "std_msgs/UInt8MultiArray", 1);
        byte[] previousPayload = null, previousExpected = null;
        foreach (int size in new[] { 1024 * 1024, 13 })
        {
            byte[] data = Enumerable.Range(0, size).Select(index => (byte)(index % 251)).ToArray();
            object message = Activator.CreateInstance(messageType);
            messageType.GetField("data").SetValue(message, data);
            senderType.GetMethod("Queue", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(sender, new[] { message });
            // CDR header, empty layout dimensions, zero data offset, array length, then exact bytes.
            byte[] expected = new byte[16 + size];
            expected[1] = 1;
            BitConverter.GetBytes(size).CopyTo(expected, 12);
            data.CopyTo(expected, 16);
            byte[] captured = null;
            int writes = 0;
            Action<string, byte[]> publish = (topic, payload) =>
            {
                Assert.AreEqual("/sensor/topic", topic);
                captured = payload;
                writes++;
            };
            senderType.GetMethod("SendNative", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(sender, new object[] { serializer, publish });
            Assert.AreEqual(1, writes);
            Assert.AreEqual(16 + size, captured.Length);
            CollectionAssert.AreEqual(expected, captured);
            if (previousPayload != null) CollectionAssert.AreEqual(previousExpected, previousPayload);
            previousPayload = captured;
            previousExpected = expected;
        }
    }

    [TestCase("lease/1", "lease/1", 0.1, true, true, 2u, 1u, true, true)]
    [TestCase("lease/old", "lease/1", 0.1, true, true, 2u, 1u, true, false)]
    [TestCase("", "", 0.1, true, true, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.1, false, true, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.1, true, false, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.8, true, true, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", -0.1, true, true, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", double.NaN, true, true, 2u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.1, true, true, 1u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.1, true, true, 0u, 1u, true, false)]
    [TestCase("lease/1", "lease/1", 0.1, true, true, 0u, 0u, false, true)]
    public void CommandAuthorityRejectsStaleReplayedOrUnownedCommands(string frame, string ownedFrame,
        double age, bool running, bool live, uint sequence, uint previous, bool hadPrevious, bool expected)
    {
        Type type = Type.GetType("NavigationSimulation.SimulationCommandAuthority, Assembly-CSharp", true);
        Assert.AreEqual(expected, type.GetMethod("ValidCommand").Invoke(null,
            new object[] { frame, ownedFrame, age, running, live, sequence, previous, hadPrevious }));
    }

    [TestCase(0f, 0f, 0f)]
    [TestCase(15f, 90f, -7f)]
    [TestCase(-30f, -140f, 22f)]
    public void OpticalAxesMatchCameraRightDownForward(float pitch, float yaw, float roll)
    {
        Type type = Type.GetType("NavigationSimulation.SimulationSensorFrames, Assembly-CSharp", true);
        Quaternion source = Quaternion.Euler(pitch, yaw, roll);
        object result = type.GetMethod("OpticalRotation").Invoke(null, new object[] { source });
        Func<string, float> value = key => Convert.ToSingle(result.GetType().GetField(key).GetValue(result));
        Quaternion rotation = new Quaternion(value("x"), value("y"), value("z"), value("w"));
        Vector3[] cameraAxes = { source * Vector3.right, source * Vector3.down, source * Vector3.forward };
        Vector3[] opticalAxes = { Vector3.right, Vector3.up, Vector3.forward };
        for (int i = 0; i < cameraAxes.Length; i++)
        {
            Vector3 axis = cameraAxes[i];
            Vector3 expected = new Vector3(axis.z, -axis.x, axis.y);
            Assert.Less(Vector3.Distance(expected, rotation * opticalAxes[i]), 1e-5f);
        }
    }

    [TestCase("Ready", true, 1.0, true)]
    [TestCase("Running", true, 1.0, false)]
    [TestCase("Paused", true, 1.0, false)]
    [TestCase("Failed", true, 1.0, false)]
    [TestCase("Ready", false, 1.0, false)]
    [TestCase("Ready", true, double.NaN, false)]
    [TestCase("Ready", true, double.PositiveInfinity, false)]
    [TestCase("Ready", true, 101.0, false)]
    public void BenchPlacementRejectsLiveTasksAndInvalidPoses(string state, bool enabled, double x, bool expected)
    {
        Type type = Type.GetType("NavigationSimulation.GraspBenchController, Assembly-CSharp", true);
        MethodInfo method = type.GetMethod("CanConfigure");
        object runtimeState = Enum.Parse(method.GetParameters()[1].ParameterType, state);
        Assert.AreEqual(expected, method.Invoke(null, new object[] { enabled, runtimeState, x, 0.0, 0.0 }));
    }
}
