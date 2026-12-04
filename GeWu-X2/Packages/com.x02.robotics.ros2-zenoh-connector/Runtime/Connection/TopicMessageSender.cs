using System;
using System.Collections.Generic;
using System.Linq;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;
using UnityEngine;
using Unity.Profiling;

namespace X02.Robotics.ROS2ZenohConnector
{
    public class TopicMessageSender
    {
        static readonly ProfilerMarker SerializeMarker = new ProfilerMarker("Zenoh.Serialize");
        static readonly ProfilerMarker PublishMarker = new ProfilerMarker("Zenoh.Publish");
        static readonly bool profileNativePublish =
            Array.IndexOf(Environment.GetCommandLineArgs(), "--zenoh-profile") >= 0;
        public string RosMessageName { get; private set; }

        public string TopicName { get; private set; }

        public int QueueSize { get; private set; }

        //Messages waiting to be sent queue.
        LinkedList<Message> m_OutgoingMessages = new LinkedList<Message>();

        //Latching - This message will be set if latching is enabled, and on reconnection, it will be sent again.
        Message m_LastMessageSent = null;

        //Optional, used if you want to pool messages and reuse them when they are no longer in use.
        IMessagePool m_MessagePool;
        public bool MessagePoolEnabled => m_MessagePool != null;

        public TopicMessageSender(string topicName, string rosMessageName, int queueSize)
        {
            if (queueSize < 1)
            {
                throw new Exception("Queue size must be greater than or equal to 1.");
            }

            TopicName = topicName;
            RosMessageName = rosMessageName;
            QueueSize = queueSize;
        }

        internal void Queue(Message message)
        {
            lock (m_OutgoingMessages)
            {
                if (m_OutgoingMessages.Count >= QueueSize)
                {
                    //Remove outgoing messages that don't fit in the queue.
                    //Recycle the message if applicable
                    TryRecycleMessage(m_OutgoingMessages.First.Value);
                    m_OutgoingMessages.RemoveFirst();
                }

                //Add a new valid message to the end.
                m_OutgoingMessages.AddLast(message);
            }
        }

        bool TryTakeMessage(out Message messageToSend)
        {
            messageToSend = null;
            lock (m_OutgoingMessages)
            {
                if (m_OutgoingMessages.Count > 0)
                {
                    // Prefer live data so a continuously overflowing status queue cannot starve.
                    messageToSend = m_OutgoingMessages.First.Value;
                    m_OutgoingMessages.RemoveFirst();
                    return true;
                }
            }

            return false;
        }

        public bool PeekNextMessageToSend(out Message messageToSend)
        {
            bool result = false;
            messageToSend = null;
            lock (m_OutgoingMessages)
            {
                if (m_OutgoingMessages.Count > 0)
                {
                    messageToSend = m_OutgoingMessages.First.Value;
                    result = true;
                }
            }


            return result;
        }

        public void PrepareLatchMessage()
        {
            if (m_LastMessageSent != null && !m_OutgoingMessages.Any())
            {
                //This topic is latching, so to mimic that functionality,
                // the last sent message is sent again with the new connection.
                m_OutgoingMessages.AddFirst(m_LastMessageSent);
            }
        }

        internal void SendNative(MessageSerializer serializer, Action<string, byte[]> publish)
        {
            if (!TryTakeMessage(out Message message)) return;
            long started = profileNativePublish ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
            byte[] payload;
            using (SerializeMarker.Auto())
            {
                serializer.Clear();
                serializer.SerializeMessage(message);
                payload = serializer.GetBytes();
            }
            long serialized = profileNativePublish ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
            using (PublishMarker.Auto())
                publish(TopicName, payload);
            if (profileNativePublish)
            {
                double frequency = System.Diagnostics.Stopwatch.Frequency;
                double nativeMilliseconds = (System.Diagnostics.Stopwatch.GetTimestamp() - serialized) * 1000 / frequency;
                double serializeMilliseconds = (serialized - started) * 1000 / frequency;
                if (nativeMilliseconds + serializeMilliseconds >= 20)
                    Debug.LogWarning($"Zenoh publish {TopicName}: {payload.Length} bytes, serialize={serializeMilliseconds:F2}ms, native={nativeMilliseconds:F2}ms");
            }
            if (m_LastMessageSent != null && m_LastMessageSent != message)
                TryRecycleMessage(m_LastMessageSent);
            m_LastMessageSent = message;
        }

        public void ClearAllQueuedData()
        {
            List<Message> toRecycle;
            lock (m_OutgoingMessages)
            {
                toRecycle = new List<Message>(m_OutgoingMessages);
                m_OutgoingMessages.Clear();
            }

            foreach (Message messageToRecycle in toRecycle)
            {
                TryRecycleMessage(messageToRecycle);
            }
        }

        public void ClearAllHistory()
        {
            HashSet<Message> toRecycle;
            lock (m_OutgoingMessages)
            {
                toRecycle = new HashSet<Message>(m_OutgoingMessages);
                if (m_LastMessageSent != null) toRecycle.Add(m_LastMessageSent);
                m_OutgoingMessages.Clear();
                m_LastMessageSent = null;
            }
            foreach (Message message in toRecycle) TryRecycleMessage(message);
        }

        void TryRecycleMessage(Message toRecycle)
        {
            if (m_MessagePool != null)
            {
                //Add the message back to the pool.
                m_MessagePool.AddMessage(toRecycle);
            }
        }

        public void SetMessagePool(IMessagePool messagePool)
        {
            m_MessagePool = messagePool;
        }
    }
}
