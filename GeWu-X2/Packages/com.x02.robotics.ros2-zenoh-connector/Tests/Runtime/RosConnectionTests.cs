using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Tf2;
using X02.Robotics.ROS2ZenohConnector;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using UnityEngine;
using UnityEngine.TestTools;

namespace UnitTests
{
    public class RosConnectionTests
    {
        [TestCase(false)]
        [TestCase(true)]
        public void Subscribe_ReliabilitySurvivesConnectionLoss(bool reliable)
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.ConnectOnStart = false;
            const string topic = "/test/subscriber_reliability";
            ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { }, reliable);
            try
            {
                RosTopicState state = ros.GetTopic(topic);
                state.OnConnectionLost();
                state.OnConnectionEstablished();
                Assert.AreEqual(reliable, state.IsSubscriberReliable);
                Assert.IsTrue(state.HasSubscriberCallback);
            }
            finally { ros.Unsubscribe(topic); }
        }

        [Test]
        public void Subscribe_ConflictingReliabilityIsRejectedWithoutChangingExistingSubscriber()
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.ConnectOnStart = false;
            const string topic = "/test/subscriber_conflict";
            ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { }, reliable: true);
            try
            {
                Assert.Throws<System.InvalidOperationException>(() =>
                    ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { }));
                Assert.IsTrue(ros.GetTopic(topic).IsSubscriberReliable);
            }
            finally { ros.Unsubscribe(topic); }
        }

        [Test]
        public void SubscribeByMessageName_CanChooseReliabilityAfterUnsubscribe()
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.ConnectOnStart = false;
            const string topic = "/test/subscriber_replace";
            ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { });
            Assert.IsFalse(ros.GetTopic(topic).IsSubscriberReliable);
            ros.Unsubscribe(topic);
            ros.SubscribeByMessageName(topic, RosMessageTypes.Std.Int32Msg.k_RosMessageName,
                _ => { }, reliable: true);
            try { Assert.IsTrue(ros.GetTopic(topic).IsSubscriberReliable); }
            finally { ros.Unsubscribe(topic); }
        }

        [Test]
        public void GetOrCreateInstance_CallOnce_ReturnsValidInstance()
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.ConnectOnStart = false;
            Assert.NotNull(ros);
        }

        [Test]
        public void SubscriberDurabilitySurvivesReconnectAndConflictingQosIsRejected()
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            ros.ConnectOnStart = false;
            const string topic = "/test/subscriber_durability";
            ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { }, reliable: true, latch: true, depth: 1);
            try
            {
                RosTopicState state = ros.GetTopic(topic);
                state.OnConnectionLost();
                state.OnConnectionEstablished();
                Assert.IsTrue(state.IsSubscriberLatched);
                Assert.AreEqual(1, state.SubscriberDepth);
                Assert.Throws<System.InvalidOperationException>(() =>
                    ros.Subscribe<RosMessageTypes.Std.Int32Msg>(topic, _ => { }, reliable: true));
            }
            finally { ros.Unsubscribe(topic); }
        }

        [Test]
        public void GetOrCreateInstance_CallTwice_ReturnsSameInstance()
        {
            ROSConnection ros = ROSConnection.GetOrCreateInstance();
            Assert.NotNull(ros);
            ros.ConnectOnStart = false;
            ROSConnection ros2 = ROSConnection.GetOrCreateInstance();
            Assert.AreEqual(ros, ros2);
        }
    }
}
