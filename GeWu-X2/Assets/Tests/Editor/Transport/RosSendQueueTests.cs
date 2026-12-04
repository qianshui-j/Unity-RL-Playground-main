using System;
using System.Collections.Generic;
using System.Reflection;
using System.Text;
using NUnit.Framework;

public class RosSendQueueTests
{
    static readonly Type SenderType = Type.GetType(
        "X02.Robotics.ROS2ZenohConnector.TopicMessageSender, X02.Robotics.ROS2ZenohConnector", true);
    static readonly Type SerializerType = Type.GetType(
        "X02.Robotics.ROS2ZenohConnector.MessageGeneration.MessageSerializer, X02.Robotics.ROS2ZenohConnector.MessageGeneration", true);
    static readonly Type MessageType = Type.GetType(
        "RosMessageTypes.Std.StringMsg, X02.Robotics.ROS2ZenohConnector.Messages", true);

    static void Queue(object sender, string value)
    {
        SenderType.GetMethod("Queue", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(sender, new[] { Activator.CreateInstance(MessageType, value) });
    }

    static void Send(object sender, object serializer, List<string> received)
    {
        Action<string, byte[]> publish = (topic, payload) =>
        {
            Assert.AreEqual("/test/state", topic);
            CollectionAssert.AreEqual(new byte[] { 0, 1, 0, 0 },
                new[] { payload[0], payload[1], payload[2], payload[3] });
            int length = BitConverter.ToInt32(payload, 4);
            Assert.AreEqual(8 + length, payload.Length);
            Assert.AreEqual(0, payload[payload.Length - 1]);
            received.Add(Encoding.UTF8.GetString(payload, 8, length - 1));
        };
        SenderType.GetMethod("SendNative", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(sender, new object[] { serializer, publish });
    }

    [Test]
    public void LatestStateIsSentEvenWhenEveryPublishOverflows()
    {
        object sender = Activator.CreateInstance(SenderType, "/test/state", "std_msgs/String", 1);
        object serializer = Activator.CreateInstance(SerializerType);
        Queue(sender, "initial");
        var received = new List<string>();
        for (int index = 0; index < 5; index++)
        {
            Queue(sender, "obsolete");
            string latest = $"state-{index}";
            Queue(sender, latest);
            Send(sender, serializer, received);
            Assert.AreEqual(index + 1, received.Count,
                "Discarded old states must not prevent delivery of the current state.");
            Assert.AreEqual(latest, received[index]);
        }
    }

    [Test]
    public void DiscardedMessagesNeverPublishOrDelayTheNextLiveMessage()
    {
        object sender = Activator.CreateInstance(SenderType, "/test/state", "std_msgs/String", 1);
        object serializer = Activator.CreateInstance(SerializerType);
        Queue(sender, "first");
        Queue(sender, "second");
        Queue(sender, "latest");
        var received = new List<string>();
        for (int index = 0; index < 4; ++index) Send(sender, serializer, received);
        CollectionAssert.AreEqual(new[] { "latest" }, received);
        Queue(sender, "next");
        Send(sender, serializer, received);
        CollectionAssert.AreEqual(new[] { "latest", "next" }, received);
    }
}
