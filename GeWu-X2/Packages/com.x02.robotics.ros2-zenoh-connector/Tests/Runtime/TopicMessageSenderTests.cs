using System.Collections.Generic;
using NUnit.Framework;
using RosMessageTypes.Std;
using X02.Robotics.ROS2ZenohConnector;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;

namespace UnitTests
{
    public class TopicMessageSenderTests
    {
        readonly MessageSerializer serializer = new MessageSerializer();

        static TopicMessageSender CreateSender(int capacity = 2)
        {
            return new TopicMessageSender("/test", "std_msgs/Int32", capacity);
        }

        [Test]
        public void Publish_PassesTopicSeparatelyFromCdrPayload()
        {
            var sender = CreateSender();
            sender.Queue(new Int32Msg(42));
            bool published = false;
            sender.SendNative(serializer, (topic, payload) =>
            {
                published = true;
                Assert.AreEqual("/test", topic);
                CollectionAssert.AreEqual(new byte[] { 0, 1, 0, 0, 42, 0, 0, 0 }, payload);
            });
            Assert.IsTrue(published);
            Assert.IsFalse(sender.PeekNextMessageToSend(out _));
        }

        [Test]
        public void Overflow_RecyclesOldestAndPublishesRetainedMessagesWithoutStalling()
        {
            var sender = CreateSender();
            var pool = new MessagePool<Int32Msg>();
            sender.SetMessagePool(pool);
            var discarded = new Int32Msg(1);
            sender.Queue(discarded);
            sender.Queue(new Int32Msg(2));
            sender.Queue(new Int32Msg(3));
            Assert.AreSame(discarded, pool.GetOrCreateMessage());
            var received = new List<int>();
            for (int i = 0; i < 3; ++i)
                sender.SendNative(serializer, (_, payload) =>
                    received.Add(System.BitConverter.ToInt32(payload, 4)));
            CollectionAssert.AreEqual(new[] { 2, 3 }, received);
        }

        [Test]
        public void Reconnect_ResendsLatchOnlyWhenNoNewerMessageIsQueued()
        {
            var sender = CreateSender();
            var received = new List<int>();
            System.Action<string, byte[]> publish = (_, payload) =>
                received.Add(System.BitConverter.ToInt32(payload, 4));
            sender.Queue(new Int32Msg(7));
            sender.SendNative(serializer, publish);
            sender.PrepareLatchMessage();
            sender.SendNative(serializer, publish);
            sender.Queue(new Int32Msg(8));
            sender.PrepareLatchMessage();
            sender.SendNative(serializer, publish);
            sender.SendNative(serializer, publish);
            CollectionAssert.AreEqual(new[] { 7, 7, 8 }, received);
        }

        [Test]
        public void Clear_RecyclesQueuedMessagesAndDoesNotPublishThem()
        {
            var sender = CreateSender();
            var pool = new MessagePool<Int32Msg>();
            sender.SetMessagePool(pool);
            var message = new Int32Msg(9);
            sender.Queue(message);
            sender.ClearAllQueuedData();
            Assert.AreSame(message, pool.GetOrCreateMessage());
            sender.SendNative(serializer, (_, __) => Assert.Fail("Cleared message was published."));
        }

        [Test]
        public void Invalidation_RemovesLastSentAndOfflineQueuedSamplesBeforeReconnect()
        {
            var sender = CreateSender();
            var received = new List<int>();
            sender.Queue(new Int32Msg(1));
            sender.SendNative(serializer, (_, payload) => received.Add(System.BitConverter.ToInt32(payload, 4)));
            sender.Queue(new Int32Msg(2));
            sender.ClearAllHistory();
            sender.PrepareLatchMessage();
            sender.SendNative(serializer, (_, payload) => received.Add(System.BitConverter.ToInt32(payload, 4)));
            CollectionAssert.AreEqual(new[] { 1 }, received);
            Assert.IsFalse(sender.PeekNextMessageToSend(out _));
        }
    }
}
