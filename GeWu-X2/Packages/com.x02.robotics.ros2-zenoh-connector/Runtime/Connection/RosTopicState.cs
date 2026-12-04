using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;
using UnityEngine;

namespace X02.Robotics.ROS2ZenohConnector
{
    public class RosTopicState
    {
        string m_Topic;
        public string Topic => m_Topic;

        MessageSubtopic m_Subtopic;
        public MessageSubtopic Subtopic => m_Subtopic;

        string m_RosMessageName;
        public string RosMessageName => m_RosMessageName;

        TopicMessageSender m_MessageSender;
        public TopicMessageSender MessageSender => m_MessageSender;
        public bool IsPublisher { get; private set; }
        public bool IsPublisherLatched { get; private set; }
        public bool IsPublisherReliable { get; private set; } = true;
        public bool SentPublisherRegistration { get; private set; }

        ROSConnection m_Connection;
        public ROSConnection Connection => m_Connection;
        ROSConnection.InternalAPI m_ConnectionInternal;
        Func<MessageDeserializer, Message> m_Deserializer;

        Func<Message, Message> m_ServiceImplementation;
        Func<Message, Task<Message>> m_ServiceImplementationAsync;

        RosTopicState m_ServiceResponseTopic;
        public RosTopicState ServiceResponseTopic => m_ServiceResponseTopic;

        bool m_IsRosService;
        public bool IsRosService => m_IsRosService;
        public bool IsUnityService => m_ServiceImplementation != null || m_ServiceImplementationAsync != null;
        public bool IsService => m_ServiceResponseTopic != null || m_Subtopic == MessageSubtopic.Response;

        List<Action<Message>> m_SubscriberCallbacks = new List<Action<Message>>();
        public bool HasSubscriberCallback => m_SubscriberCallbacks.Count > 0;
        public bool SentSubscriberRegistration { get; private set; }
        public bool IsSubscriberReliable { get; private set; }
        public bool IsSubscriberLatched { get; private set; }
        public int SubscriberDepth { get; private set; } = 10;

        float m_LastMessageReceivedRealtime;
        float m_LastMessageSentRealtime;
        public float LastMessageReceivedRealtime => m_LastMessageReceivedRealtime;
        public float LastMessageSentRealtime => m_LastMessageSentRealtime;

        internal RosTopicState(string topic, string rosMessageName, ROSConnection connection, ROSConnection.InternalAPI connectionInternal, bool isService, MessageSubtopic subtopic = MessageSubtopic.Default)
        {
            m_Topic = topic;
            m_Subtopic = subtopic;
            m_RosMessageName = rosMessageName;
            m_Connection = connection;
            m_ConnectionInternal = connectionInternal;
            if (isService && subtopic == MessageSubtopic.Default)
            {
                m_ServiceResponseTopic = new RosTopicState(topic, rosMessageName, m_Connection, m_ConnectionInternal, isService, MessageSubtopic.Response);
            }
        }

        internal void ChangeRosMessageName(string rosMessageName)
        {
            if (m_RosMessageName != null)
                Debug.LogWarning($"Inconsistent declaration of topic '{Topic}': was '{m_RosMessageName}', switching to '{rosMessageName}'.");
            m_RosMessageName = rosMessageName;
            // force deserializer to be refreshed
            m_Deserializer = null;
        }

        internal void OnMessageReceived(byte[] data)
        {
            m_LastMessageReceivedRealtime = Time.realtimeSinceStartup;
            if (m_IsRosService && m_ServiceResponseTopic != null)
            {
                //  For a service, incoming messages are a different type from outgoing messages.
                //  We process them using a separate RosTopicState.
                m_ServiceResponseTopic.OnMessageReceived(data);
                return;
            }

            // don't bother deserializing this message if nobody cares
            if (m_SubscriberCallbacks.Count == 0)
            {
                return;
            }

            Message message = Deserialize(data);

            m_SubscriberCallbacks.ForEach(item => item(message));
        }

        void OnMessageSent(Message message)
        {
            m_LastMessageSentRealtime = ROSConnection.s_RealTimeSinceStartup;
            if (m_RosMessageName == null)
            {
                ChangeRosMessageName(message.RosMessageName);
            }

            m_SubscriberCallbacks.ForEach(item => item(message));
        }

        internal async Task<byte[]> HandleUnityServiceRequest(byte[] data)
        {
            if (!IsUnityService)
            {
                throw new InvalidOperationException($"Unity service '{m_Topic}' has not been implemented!");
            }

            OnMessageReceived(data);

            // deserialize the request message
            Message requestMessage = Deserialize(data);

            // run the actual service
            Message response;

            if (m_ServiceImplementationAsync != null)
            {
                response = await m_ServiceImplementationAsync(requestMessage);
            }
            else
            {
                response = m_ServiceImplementation(requestMessage);
            }

            m_ServiceResponseTopic.OnMessageSent(response);

            var serializer = new MessageSerializer();
            serializer.SerializeMessage(response);
            return serializer.GetBytes();
        }

        Message Deserialize(byte[] data)
        {
            if (m_Deserializer == null)
                m_Deserializer = MessageRegistry.GetDeserializeFunction(m_RosMessageName, m_Subtopic);

            m_ConnectionInternal.Deserializer.InitWithBuffer(data);
            return m_Deserializer(m_ConnectionInternal.Deserializer);
        }

        public void AddSubscriber(Action<Message> callback, bool reliable = false,
            bool latch = false, int depth = 10)
        {
            if (depth < 1) throw new ArgumentOutOfRangeException(nameof(depth));
            if (HasSubscriberCallback && (IsSubscriberReliable != reliable ||
                IsSubscriberLatched != latch || SubscriberDepth != depth))
                throw new InvalidOperationException($"Subscribers sharing topic '{Topic}' must use the same QoS.");
            IsSubscriberReliable = reliable;
            IsSubscriberLatched = latch;
            SubscriberDepth = depth;
            m_SubscriberCallbacks.Add(callback);

            RegisterSubscriber();
        }

        void RegisterSubscriber()
        {
            if (m_Connection.HasConnectionThread && !SentSubscriberRegistration && !IsService)
            {
                m_ConnectionInternal.SendSubscriberRegistration(m_Topic, m_RosMessageName,
                    IsSubscriberReliable, IsSubscriberLatched, SubscriberDepth);
                SentSubscriberRegistration = true;
            }
        }

        public void UnsubscribeAll()
        {
            m_SubscriberCallbacks.Clear();
            m_ConnectionInternal.SendSubscriberUnregistration(m_Topic);
            SentSubscriberRegistration = false;
        }

        internal void RemoveUnityService()
        {
            m_ConnectionInternal.SendUnityServiceUnregistration(m_Topic);
            m_ServiceImplementation = null;
            m_ServiceImplementationAsync = null;
        }

        public void ImplementService<TRequest, TResponse>(Func<TRequest, TResponse> implementation, int queueSize)
            where TRequest : Message
            where TResponse : Message
        {
            m_ServiceImplementation = (Message msg) =>
            {
                return implementation((TRequest)msg);
            };
            m_ConnectionInternal.SendUnityServiceRegistration(m_Topic, m_RosMessageName);
            CreateMessageSender(queueSize);
        }

        public void ImplementService<TRequest, TResponse>(Func<TRequest, Task<TResponse>> implementation, int queueSize)
            where TRequest : Message
            where TResponse : Message
        {
            m_ServiceImplementationAsync = async (Message msg) =>
            {
                TResponse response = await implementation((TRequest)msg);
                return response;
            };
            m_ConnectionInternal.SendUnityServiceRegistration(m_Topic, m_RosMessageName);
            CreateMessageSender(queueSize);
        }

        public void RegisterPublisher(int queueSize, bool latch, bool reliable = true)
        {
            if (IsPublisher)
            {
                Debug.LogWarning($"Publisher for topic {m_Topic} registered twice!");
                return;
            }
            IsPublisher = true;
            IsPublisherLatched = latch;
            IsPublisherReliable = reliable;
            m_ConnectionInternal.SendPublisherRegistration(m_Topic, m_RosMessageName, queueSize, latch, reliable: reliable);
            CreateMessageSender(queueSize);
        }

        internal void UnregisterPublisher()
        {
            if (!IsPublisher) return;
            m_ConnectionInternal.SendPublisherUnregistration(m_Topic);
            m_MessageSender.ClearAllHistory();
            m_MessageSender = null;
            IsPublisher = false;
            IsPublisherLatched = false;
            SentPublisherRegistration = false;
        }

        public void Publish(Message message)
        {
            m_LastMessageSentRealtime = ROSConnection.s_RealTimeSinceStartup;
            OnMessageSent(message);
            m_MessageSender.Queue(message);
            m_ConnectionInternal.SendPendingMessage(m_MessageSender);
        }

        void CreateMessageSender(int queueSize)
        {
            m_MessageSender = new TopicMessageSender(Topic, m_RosMessageName, queueSize);
        }

        public void SetMessagePool(IMessagePool messagePool)
        {
            m_MessageSender.SetMessagePool(messagePool);
        }

        public void RegisterRosService(string responseMessageName, int queueSize)
        {
            m_IsRosService = true;
            m_ConnectionInternal.SendRosServiceRegistration(m_Topic, m_RosMessageName);
            CreateMessageSender(queueSize);
        }

        internal void OnConnectionEstablished()
        {
            if (m_SubscriberCallbacks.Count > 0 && !SentSubscriberRegistration && !IsService)
            {
                m_ConnectionInternal.SendSubscriberRegistration(m_Topic, m_RosMessageName,
                    IsSubscriberReliable, IsSubscriberLatched, SubscriberDepth);
                SentSubscriberRegistration = true;
            }

            if (IsUnityService)
            {
                m_ConnectionInternal.SendUnityServiceRegistration(m_Topic, m_RosMessageName);
            }

            if (IsPublisher)
            {
                //Register the publisher before sending anything.
                m_ConnectionInternal.SendPublisherRegistration(m_Topic, m_RosMessageName, m_MessageSender.QueueSize, IsPublisherLatched, IsPublisherReliable);
                if (IsPublisherLatched)
                {
                    m_MessageSender.PrepareLatchMessage();
                }
                while (m_MessageSender.PeekNextMessageToSend(out _))
                    m_ConnectionInternal.SendPendingMessage(m_MessageSender);
            }

            if (m_IsRosService)
            {
                m_ConnectionInternal.SendRosServiceRegistration(m_Topic, m_RosMessageName);
            }
        }

        internal void OnConnectionLost()
        {
            SentSubscriberRegistration = false;
        }
    }
}
