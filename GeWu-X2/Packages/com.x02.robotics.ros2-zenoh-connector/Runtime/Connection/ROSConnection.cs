using System;
using System.Collections.Generic;
using System.Net;
using System.Threading.Tasks;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;
using UnityEngine;
using UnityEngine.Serialization;
using X02.Robotics.ROS2ZenohConnector.Zenoh;
using System.Linq;

namespace X02.Robotics.ROS2ZenohConnector
{
    public class ROSConnection : MonoBehaviour
    {
        // Variables required for ROS communication
        [SerializeField]
        [FormerlySerializedAs("hostName")]
        [FormerlySerializedAs("rosIPAddress")]
        string m_RosIPAddress = "127.0.0.1";
        public string RosIPAddress { get => m_RosIPAddress; set => m_RosIPAddress = value; }

        [SerializeField]
        [FormerlySerializedAs("hostPort")]
        [FormerlySerializedAs("rosPort")]
        int m_RosPort = 7447;
        public int RosPort { get => m_RosPort; set => m_RosPort = value; }

        [SerializeField]
        bool m_ConnectOnStart = true;
        public bool ConnectOnStart { get => m_ConnectOnStart; set => m_ConnectOnStart = value; }

        [SerializeField]
        float m_NetworkTimeoutSeconds = 2;
        public float NetworkTimeoutSeconds { get => m_NetworkTimeoutSeconds; set => m_NetworkTimeoutSeconds = value; }

        [SerializeField]
        [FormerlySerializedAs("showHUD")]
        bool m_ShowHUD = true;
        public bool ShowHud { get => m_ShowHUD; set => m_ShowHUD = value; }

        [SerializeField]
        string[] m_TFTopics = { "/tf" };
        public string[] TFTopics { get => m_TFTopics; set => m_TFTopics = value; }

        const int k_DefaultPublisherQueueSize = 10;
        const bool k_DefaultPublisherLatch = false;

        // GUI window variables
        internal HudPanel m_HudPanel = null;
        public HudPanel HUDPanel => m_HudPanel;

        ZenohSession m_Zenoh;
        ZenohBridgeProcess m_Bridge;
        Task<ZenohSession> m_Opening;
        public bool HasConnectionThread => m_Zenoh != null || m_Opening != null;
        bool m_HasConnectionError = true;
        public bool HasConnectionError => m_HasConnectionError;
        public static float s_RealTimeSinceStartup;

        public bool listenForTFMessages = true;

        float m_LastMessageReceivedRealtime;
        float m_LastMessageSentRealtime;
        public float LastMessageReceivedRealtime => m_LastMessageReceivedRealtime;
        public float LastMessageSentRealtime => m_LastMessageSentRealtime;

        // For the IP address field we show in the hud, we store the IP address and port in PlayerPrefs.
        // This is used to remember the last IP address the player typed into the HUD, in builds where ConnectOnStart is not checked
        public const string PlayerPrefsKey_ROS_IP = "ROS_IP";
        public const string PlayerPrefsKey_ROS_TCP_PORT = "ROS_TCP_PORT";
        public static string RosIPAddressPref => PlayerPrefs.GetString(PlayerPrefsKey_ROS_IP, "127.0.0.1");
        public static int RosPortPref => PlayerPrefs.GetInt(PlayerPrefsKey_ROS_TCP_PORT, 7447);

        public bool HasSubscriber(string topic)
        {
            RosTopicState info;
            return m_Topics.TryGetValue(topic, out info) && info.HasSubscriberCallback;
        }

        MessageSerializer m_MessageSerializer = new MessageSerializer();
        MessageDeserializer m_MessageDeserializer = new MessageDeserializer();
        List<Action<RosTopicState>> m_NewTopicCallbacks = new List<Action<RosTopicState>>();

        Dictionary<string, RosTopicState> m_Topics = new Dictionary<string, RosTopicState>();

        public void ListenForTopics(Action<RosTopicState> callback, bool notifyAllExistingTopics = false)
        {
            m_NewTopicCallbacks.Add(callback);
            if (notifyAllExistingTopics)
            {
                foreach (RosTopicState state in AllTopics)
                {
                    callback(state);
                }
            }
        }

        RosTopicState AddTopic(string topic, string rosMessageName, bool isService = false)
        {
            RosTopicState newTopic = new RosTopicState(topic, rosMessageName, this, new InternalAPI(this), isService);
            lock (m_Topics)
            {
                m_Topics.Add(topic, newTopic);
            }
            return newTopic;
        }

        public RosTopicState GetTopic(string topic)
        {
            RosTopicState info;
            m_Topics.TryGetValue(topic, out info);
            return info;
        }

        public IEnumerable<RosTopicState> AllTopics => m_Topics.Values;

        public RosTopicState GetOrCreateTopic(string topic, string rosMessageName, bool isService = false)
        {
            RosTopicState state = GetTopic(topic);
            if (state != null)
            {
                if (state.RosMessageName != rosMessageName)
                {
                    state.ChangeRosMessageName(rosMessageName);
                }
                return state;
            }

            RosTopicState result = AddTopic(topic, rosMessageName, isService);
            foreach (Action<RosTopicState> callback in m_NewTopicCallbacks)
            {
                callback(result);
            }
            return result;
        }

        public void Subscribe<T>(string topic, Action<T> callback, bool reliable = false,
            bool latch = false, int depth = 10) where T : Message
        {
            string rosMessageName = MessageRegistry.GetRosMessageName<T>();
            AddSubscriberInternal(topic, rosMessageName, (Message msg) =>
            {
                if (msg.RosMessageName == rosMessageName)
                {
                    callback((T)msg);
                }
                else
                {
                    Debug.LogError($"Subscriber to '{topic}' expected '{rosMessageName}' but received '{msg.RosMessageName}'!?");
                }
            }, reliable, latch, depth);
        }

        public void Unsubscribe(string topic)
        {
            RosTopicState info = GetTopic(topic);
            if (info != null)
                info.UnsubscribeAll();
        }

        public void RemoveUnityService(string topic)
        {
            GetTopic(topic)?.RemoveUnityService();
        }

        public void UnregisterPublisher(string topic)
        {
            GetTopic(topic)?.UnregisterPublisher();
        }

        public void DiscardPendingSubscriberMessages(string topic)
        {
            m_Zenoh?.DiscardSubscriberMessages(topic);
        }

        // Version for when the message type is unknown at compile time
        public void SubscribeByMessageName(string topic, string rosMessageName, Action<Message> callback,
            bool reliable = false, bool latch = false, int depth = 10)
        {
            var constructor = MessageRegistry.GetDeserializeFunction(rosMessageName);
            if (constructor == null)
            {
                Debug.LogError($"Failed to subscribe to topic {topic} - no class has RosMessageName \"{rosMessageName}\"!");
                return;
            }

            AddSubscriberInternal(topic, rosMessageName, callback, reliable, latch, depth);
        }

        void AddSubscriberInternal(string topic, string rosMessageName, Action<Message> callback,
            bool reliable, bool latch, int depth)
        {
            RosTopicState info;
            if (!m_Topics.TryGetValue(topic, out info))
            {
                info = AddTopic(topic, rosMessageName);
            }

            info.AddSubscriber(callback, reliable, latch, depth);

            foreach (Action<RosTopicState> topicCallback in m_NewTopicCallbacks)
            {
                topicCallback(info);
            }
        }

        // Implement a service in Unity
        public void ImplementService<TRequest, TResponse>(string topic, Func<TRequest, TResponse> callback, int? queueSize = null)
            where TRequest : Message
            where TResponse : Message
        {
            string rosMessageName = MessageRegistry.GetRosMessageName<TRequest>();

            RosTopicState info;
            if (!m_Topics.TryGetValue(topic, out info))
            {
                info = AddTopic(topic, rosMessageName, isService: true);
            }

            int resolvedQueueSize = queueSize.GetValueOrDefault(k_DefaultPublisherQueueSize);
            info.ImplementService(callback, resolvedQueueSize);

            foreach (Action<RosTopicState> topicCallback in m_NewTopicCallbacks)
            {
                topicCallback(info);
            }
        }

        // Implement a service in Unity
        public void ImplementService<TRequest, TResponse>(string topic, Func<TRequest, Task<TResponse>> callback, int? queueSize = null)
            where TRequest : Message
            where TResponse : Message
        {
            string rosMessageName = MessageRegistry.GetRosMessageName<TRequest>();

            RosTopicState info;
            if (!m_Topics.TryGetValue(topic, out info))
            {
                info = AddTopic(topic, rosMessageName, isService: true);
            }

            int resolvedQueueSize = queueSize.GetValueOrDefault(k_DefaultPublisherQueueSize);
            info.ImplementService(callback, resolvedQueueSize);

            foreach (Action<RosTopicState> topicCallback in m_NewTopicCallbacks)
            {
                topicCallback(info);
            }
        }

        // Send a request to a ros service
        public async void SendServiceMessage<RESPONSE>(string rosServiceName, Message serviceRequest, Action<RESPONSE> callback) where RESPONSE : Message, new()
        {
            try
            {
                RESPONSE response = await SendServiceMessage<RESPONSE>(rosServiceName, serviceRequest);
                callback(response);
            }
            catch (Exception e)
            {
                Debug.LogError("Exception in service callback: " + e);
            }
        }

        // Send a request to a ros service
        public async Task<RESPONSE> SendServiceMessage<RESPONSE>(string rosServiceName, Message serviceRequest) where RESPONSE : Message, new()
        {
            if (m_Zenoh == null)
                throw new InvalidOperationException("Zenoh is not connected.");
            var serializer = new MessageSerializer();
            serializer.SerializeMessage(serviceRequest);
            RosTopicState topic = GetOrCreateTopic(rosServiceName, serviceRequest.RosMessageName, isService: true);
            m_Zenoh.RegisterServiceClient(rosServiceName, serviceRequest.RosMessageName);
            byte[] response = await m_Zenoh.Call(rosServiceName, serializer.GetBytes(),
                (ulong)(Math.Max(1, NetworkTimeoutSeconds) * 1000));
            topic.OnMessageReceived(response);
            return new MessageDeserializer().DeserializeMessage<RESPONSE>(response);
        }

        public void GetTopicList(Action<string[]> callback)
        {
            callback(m_Topics.Keys.ToArray());
        }

        public void GetTopicAndTypeList(Action<Dictionary<string, string>> callback)
        {
            callback(m_Topics.ToDictionary(pair => pair.Key, pair => pair.Value.RosMessageName));
        }

        [Obsolete("Calling Subscribe now implicitly registers a subscriber")]
        public void RegisterSubscriber(string topic, string rosMessageName)
        {
        }

        public RosTopicState RegisterPublisher<T>(string rosTopicName,
            int? queue_size = null, bool? latch = null, bool reliable = true) where T : Message
        {
            return RegisterPublisher(rosTopicName, MessageRegistry.GetRosMessageName<T>(), queue_size, latch, reliable);
        }

        public RosTopicState RegisterPublisher(string rosTopicName, string rosMessageName,
            int? queueSize = null, bool? latch = null, bool reliable = true)
        {
            RosTopicState topicState = GetOrCreateTopic(rosTopicName, rosMessageName);
            //Create a new publisher.
            int resolvedQueueSize = queueSize.GetValueOrDefault(k_DefaultPublisherQueueSize);
            bool resolvedLatch = latch.GetValueOrDefault(k_DefaultPublisherLatch);
            topicState.RegisterPublisher(resolvedQueueSize, resolvedLatch, reliable);
            return topicState;
        }

        public void RegisterRosService<TRequest, TResponse>(string topic) where TRequest : Message where TResponse : Message
        {
            RegisterRosService(topic, MessageRegistry.GetRosMessageName<TRequest>(), MessageRegistry.GetRosMessageName<TResponse>());
        }

        public void RegisterRosService(string topic, string requestMessageName, string responseMessageName, int? queueSize = null)
        {
            RosTopicState info = GetOrCreateTopic(topic, requestMessageName, isService: true);
            int resolvedQueueSize = queueSize.GetValueOrDefault(k_DefaultPublisherQueueSize);
            info.RegisterRosService(responseMessageName, resolvedQueueSize);
        }

        [Obsolete("Calling ImplementUnityService now implicitly registers it")]
        public void RegisterUnityService(string topic, string rosMessageName)
        {
        }

        internal struct InternalAPI
        {
            readonly ROSConnection m_Self;
            public InternalAPI(ROSConnection self) { m_Self = self; }
            public MessageDeserializer Deserializer => m_Self.m_MessageDeserializer;

            public void SendSubscriberRegistration(string topic, string type, bool reliable = false,
                bool latch = false, int depth = 10)
            {
                ROSConnection owner = m_Self;
                owner.m_Zenoh?.Subscribe(topic, type, bytes =>
                {
                    owner.m_LastMessageReceivedRealtime = Time.realtimeSinceStartup;
                    owner.GetTopic(topic)?.OnMessageReceived(bytes);
                }, reliable, latch, depth);
            }

            public void SendPublisherRegistration(string topic, string type, int depth, bool latch,
                bool reliable = true)
            {
                m_Self.m_Zenoh?.RegisterPublisher(topic, type, depth, latch, reliable);
            }

            public void SendUnityServiceRegistration(string topic, string type)
            {
                m_Self.m_Zenoh?.ImplementService(topic, type, m_Self.GetTopic(topic).HandleUnityServiceRequest);
            }

            public void SendRosServiceRegistration(string topic, string type)
            {
                m_Self.m_Zenoh?.RegisterServiceClient(topic, type);
            }

            public void SendSubscriberUnregistration(string topic) { m_Self.m_Zenoh?.Remove("MS", topic); }
            public void SendPublisherUnregistration(string topic) { m_Self.m_Zenoh?.Remove("MP", topic); }
            public void SendRosServiceUnregistration(string topic) { m_Self.m_Zenoh?.Remove("SC", topic); }
            public void SendUnityServiceUnregistration(string topic) { m_Self.m_Zenoh?.Remove("SS", topic); }

            public void SendPendingMessage(TopicMessageSender sender)
            {
                if (m_Self.m_Zenoh == null) return;
                sender.SendNative(m_Self.m_MessageSerializer, m_Self.m_Zenoh.Publish);
                m_Self.m_LastMessageSentRealtime = s_RealTimeSinceStartup;
            }
        }

        static ROSConnection _instance;

        public static ROSConnection GetOrCreateInstance()
        {
            if (_instance == null)
            {
                // Prefer to use the ROSConnection in the scene, if any
                _instance = FindObjectOfType<ROSConnection>();
                if (_instance != null)
                    return _instance;

                GameObject prefab = Resources.Load<GameObject>("ROSConnectionPrefab");
                if (prefab == null)
                {
                    Debug.LogWarning("No settings for ROSConnection.instance! Open \"ROS Settings\" from the Robotics menu to configure it.");
                    GameObject instance = new GameObject("ROSConnection");
                    _instance = instance.AddComponent<ROSConnection>();
                }
                else
                {
                    _instance = Instantiate(prefab).GetComponent<ROSConnection>();
                }
            }
            return _instance;
        }

        [Obsolete("Please call ROSConnection.GetOrCreateInstance()")]
        public static ROSConnection instance
        {
            get
            {
                return GetOrCreateInstance();
            }
        }

        void Awake()
        {
            if (_instance == null)
                _instance = this;
        }

        void Start()
        {
            InitializeHUD();

            HudPanel.RegisterHeader(DrawHeaderGUI);

            if (listenForTFMessages)
                TFSystem.GetOrCreateInstance();

            if (ConnectOnStart)
                Connect();
        }

        public void Connect(string ipAddress, int port)
        {
            RosIPAddress = ipAddress;
            RosPort = port;
            Connect();
        }

        public void Connect()
        {
#if !ROS2
            throw new InvalidOperationException("The native Zenoh transport requires the ROS2 scripting define.");
#else
            if (HasConnectionThread) return;
            m_HasConnectionError = true;
            string endpoint = $"tcp/{RosIPAddress}:{RosPort}";
            m_Bridge = ZenohBridgeProcess.Start(Application.streamingAssetsPath, RosIPAddress, RosPort);
            ZenohBridgeProcess bridge = m_Bridge;
            m_Opening = Task.Run(async () =>
            {
                if (bridge != null) await bridge.WaitUntilReady();
                return new ZenohSession(endpoint);
            });
#endif
        }

        public void Disconnect()
        {
            Task<ZenohSession> opening = m_Opening;
            m_Opening = null;
            if (opening != null)
                _ = opening.ContinueWith(task =>
                {
                    if (task.Status == TaskStatus.RanToCompletion) task.Result.Dispose();
                    else if (task.IsFaulted) Debug.LogException(task.Exception);
                });
            m_Zenoh?.Dispose();
            m_Zenoh = null;
            ZenohBridgeProcess bridge = m_Bridge;
            m_Bridge = null;
            m_HasConnectionError = true;
            try { bridge?.Dispose(); }
            finally
            {
                foreach (RosTopicState topic in AllTopics) topic.OnConnectionLost();
            }
        }

        void OnValidate()
        {
            // the prefab is not the instance!
            if (gameObject.scene.name == null)
                return;

            if (_instance == null)
                _instance = this;
        }

        float m_NextHealthCheck;

        void Update()
        {
            s_RealTimeSinceStartup = Time.realtimeSinceStartup;
            try
            {
                if (m_Opening != null && m_Opening.IsCompleted)
                {
                    Task<ZenohSession> opening = m_Opening;
                    m_Opening = null;
                    m_Zenoh = opening.GetAwaiter().GetResult();
                    foreach (RosTopicState topic in AllTopics.ToArray())
                    {
                        topic.OnConnectionLost();
                        topic.OnConnectionEstablished();
                    }
                    Debug.Log("Native Zenoh connected; ROS 2 conversion is provided by zenoh-bridge-ros2dds.");
                }
                m_Zenoh?.Pump();
                if (s_RealTimeSinceStartup >= m_NextHealthCheck)
                {
                    m_NextHealthCheck = s_RealTimeSinceStartup + 1;
                    m_Bridge?.CheckAlive();
                    m_HasConnectionError = m_Zenoh == null || !m_Zenoh.IsConnected;
                }
            }
            catch (Exception error)
            {
                Disconnect();
                Debug.LogException(error);
            }
        }

        public void RefreshTopicsList() { }

        void OnApplicationQuit() { Disconnect(); }
        void OnDestroy() { Disconnect(); }

        [Obsolete("Use Publish instead of Send", false)]
        public void Send(string rosTopicName, Message message) { Publish(rosTopicName, message); }

        public void Publish(string rosTopicName, Message message)
        {
            RosTopicState topic = GetTopic(rosTopicName);
            if (topic == null || !topic.IsPublisher)
                throw new InvalidOperationException($"No registered publisher on {rosTopicName} for {message.RosMessageName}.");
            topic.Publish(message);
        }

        void InitializeHUD()
        {
            if (!Application.isPlaying || (!m_ShowHUD && m_HudPanel == null))
                return;

            if (m_HudPanel == null)
            {
                m_HudPanel = gameObject.AddComponent<HudPanel>();
            }

            m_HudPanel.isEnabled = m_ShowHUD;
        }

        void DrawHeaderGUI()
        {
            GUIStyle labelStyle = new GUIStyle
            {
                alignment = TextAnchor.MiddleLeft,
                normal = { textColor = Color.white },
                fontStyle = FontStyle.Bold,
                fixedWidth = 250
            };

            GUIStyle contentStyle = new GUIStyle
            {
                alignment = TextAnchor.MiddleLeft,
                padding = new RectOffset(10, 0, 0, 5),
                normal = { textColor = Color.white },
                fixedWidth = 300
            };


            // ROS IP Setup
            GUILayout.BeginHorizontal();
            DrawConnectionArrows(
                true,
                0,
                0,
                Time.realtimeSinceStartup - LastMessageReceivedRealtime,
                Time.realtimeSinceStartup - LastMessageSentRealtime,
                HasConnectionThread,
                HasConnectionThread,
                HasConnectionError
            );

#if ROS2
            string protocolName = "ROS2";
#else
            string protocolName = "ROS";
#endif

            GUILayout.Space(30);
            GUILayout.Label($"{protocolName} IP: ", labelStyle, GUILayout.Width(100));

            if (!HasConnectionThread)
            {
                // if you've never run a build on this machine before, initialize the playerpref settings to the ones from the RosConnection
                if (!PlayerPrefs.HasKey(PlayerPrefsKey_ROS_IP))
                    SetIPPref(RosIPAddress);
                if (!PlayerPrefs.HasKey(PlayerPrefsKey_ROS_TCP_PORT))
                    SetPortPref(RosPort);

                // NB, here the user is editing the PlayerPrefs values, not the ones in the RosConnection.
                // (So that the hud remembers what IP you used last time you ran this build.)
                // The RosConnection receives the edited values when you click Connect.
                SetIPPref(GUILayout.TextField(RosIPAddressPref));
                SetPortPref(Convert.ToInt32(GUILayout.TextField(RosPortPref.ToString())));

                GUILayout.EndHorizontal();
                GUILayout.Label("(Not connected)");
                if (GUILayout.Button("Connect"))
                    Connect(RosIPAddressPref, RosPortPref);
            }
            else
            {
                GUILayout.Label($"{RosIPAddress}:{RosPort}", contentStyle);
                GUILayout.EndHorizontal();
            }
        }

        static GUIStyle s_ConnectionArrowStyle;

        public static void DrawConnectionArrows(bool withBar, float x, float y, float receivedTime, float sentTime, bool isPublisher, bool isSubscriber, bool hasError)
        {
            if (s_ConnectionArrowStyle == null)
            {
                s_ConnectionArrowStyle = new GUIStyle
                {
                    alignment = TextAnchor.MiddleLeft,
                    normal = { textColor = Color.white },
                    fontSize = 22,
                    fontStyle = FontStyle.Bold,
                    fixedWidth = 250
                };
            }

            var baseColor = GUI.color;
            GUI.color = Color.white;
            if (withBar)
                GUI.Label(new Rect(x + 4, y + 5, 25, 15), "I", s_ConnectionArrowStyle);
            GUI.color = GetConnectionColor(receivedTime, isSubscriber, hasError);
            GUI.Label(new Rect(x + 8, y + 6, 25, 15), "\u2190", s_ConnectionArrowStyle);
            GUI.color = GetConnectionColor(sentTime, isPublisher, hasError);
            GUI.Label(new Rect(x + 8, y + 0, 25, 15), "\u2192", s_ConnectionArrowStyle);
            GUI.color = baseColor;
        }

        public static void SetIPPref(string ipAddress)
        {
            PlayerPrefs.SetString(PlayerPrefsKey_ROS_IP, ipAddress);
        }

        public static void SetPortPref(int port)
        {
            PlayerPrefs.SetInt(PlayerPrefsKey_ROS_TCP_PORT, port);
        }

        public static Color GetConnectionColor(float elapsedTime, bool hasConnection, bool hasError)
        {
            var bright = new Color(1, 1, 0.5f);
            var mid = new Color(0, 1, 1);
            var dark = new Color(0, 0.5f, 1);
            const float brightDuration = 0.03f;
            const float fadeToDarkDuration = 1.0f;

            if (!hasConnection)
                return Color.gray;
            if (hasError)
                return Color.red;

            if (elapsedTime <= brightDuration)
                return bright;
            return Color.Lerp(mid, dark, elapsedTime / fadeToDarkDuration);
        }

        public static bool IPFormatIsCorrect(string ipAddress)
        {
            if (ipAddress == null || ipAddress == "")
                return false;

            // If IP address is set using static lookup tables https://man7.org/linux/man-pages/man5/hosts.5.html
            if (Char.IsLetter(ipAddress[0]))
            {
                foreach (Char subChar in ipAddress)
                {
                    if (!(Char.IsLetterOrDigit(subChar) || subChar == '-' || subChar == '.'))
                        return false;
                }

                if (!Char.IsLetterOrDigit(ipAddress[ipAddress.Length - 1]))
                    return false;
                return true;
            }

            string[] subAdds = ipAddress.Split('.');
            if (subAdds.Length != 4)
            {
                return false;
            }
            IPAddress parsedipAddress;
            return IPAddress.TryParse(ipAddress, out parsedipAddress);
        }
    }
}
