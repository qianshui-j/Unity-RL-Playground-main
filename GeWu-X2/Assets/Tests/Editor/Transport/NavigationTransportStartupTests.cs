using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class NavigationTransportStartupTests
{
    [Test]
    public void ReadyControllerCanRegisterButCannotAcceptMotionWhileDisabled()
    {
        const BindingFlags fields = BindingFlags.Instance | BindingFlags.NonPublic;
        Type receiverType = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        GameObject host = new GameObject("Ready navigation registration");
        host.SetActive(false);
        Component receiver = host.AddComponent(receiverType);
        ((Behaviour)receiver).enabled = false;
        try
        {
            MethodInfo configure = receiverType.GetMethod("ConfigureSource", fields);
            Type requestType = configure.GetParameters()[0].ParameterType;
            object request = Activator.CreateInstance(requestType);
            object action = requestType.GetField("action").GetValue(request);
            action.GetType().GetField("value").SetValue(action, 1001);
            object source = requestType.GetField("input_source").GetValue(request);
            source.GetType().GetField("name").SetValue(source, "nav2");
            source.GetType().GetField("priority").SetValue(source, 40);
            source.GetType().GetField("timeout").SetValue(source, 1000);
            object response = configure.Invoke(receiver, new[] { request });
            object common = response.GetType().GetField("response").GetValue(response);
            object header = common.GetType().GetField("header").GetValue(common);
            Assert.AreEqual(0, header.GetType().GetField("code").GetValue(header));
            MethodInfo receive = receiverType.GetMethod("ReceiveVelocity", fields);
            Type messageType = receive.GetParameters()[0].ParameterType;
            object message = Activator.CreateInstance(messageType);
            messageType.GetField("source").SetValue(message, "nav2");
            messageType.GetField("forward_velocity").SetValue(message, .2);
            receive.Invoke(receiver, new[] { message });
            Assert.AreEqual(Vector3.zero, receiverType.GetProperty("RequestedMotion").GetValue(receiver));
            Assert.IsFalse((bool)receiverType.GetField("hasPreviousReceivedCommand", fields).GetValue(receiver));
            Assert.IsFalse(((Behaviour)receiver).enabled);
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
        }
    }

    [Test]
    public void DisabledNavigationControllerRegistersTransportBeforeTaskStartIdempotently()
    {
        const BindingFlags fields = BindingFlags.Instance | BindingFlags.NonPublic;
        Type receiverType = Type.GetType("NavigationSimulation.Ros2VelocityCommandSubscriber, Assembly-CSharp", true);
        Type connectionType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        GameObject host = new GameObject("Disabled navigation transport");
        host.SetActive(false);
        Component receiver = host.AddComponent(receiverType);
        ((Behaviour)receiver).enabled = false;
        Component existingConnection = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
        Component connection = null;
        try
        {
            MethodInfo register = receiverType.GetMethod("EnsureTransportRegistered");
            register.Invoke(receiver, null);
            connection = receiverType.GetField("ros", fields).GetValue(receiver) as Component;
            Assert.IsNotNull(connection);
            object topic = connectionType.GetMethod("GetTopic").Invoke(connection,
                new object[] { "/aimdk_5Fmsgs/srv/SetMcInputSource" });
            Assert.IsNotNull(topic);
            Assert.IsTrue((bool)topic.GetType().GetProperty("IsUnityService").GetValue(topic));
            Assert.AreEqual("aimdk_msgs/SetMcInputSource", topic.GetType().GetProperty("RosMessageName").GetValue(topic));
            register.Invoke(receiver, null);
            Assert.AreSame(topic, connectionType.GetMethod("GetTopic").Invoke(connection,
                new object[] { "/aimdk_5Fmsgs/srv/SetMcInputSource" }));
            Assert.IsFalse(((Behaviour)receiver).enabled);
            Assert.AreEqual(Vector3.zero, receiverType.GetProperty("RequestedMotion").GetValue(receiver));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existingConnection == null && connection != null)
                UnityEngine.Object.DestroyImmediate(connection.gameObject);
        }
    }
}
