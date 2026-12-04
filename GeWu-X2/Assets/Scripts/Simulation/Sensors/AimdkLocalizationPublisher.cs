using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.Scripting.APIUpdating;
using X02.Robotics.ROS2ZenohConnector;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;

namespace NavigationSimulation
{
    /// <summary>AIMDK localization backed by the selected map's fixed world registration.</summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(AimdkMapServer))]
    [DefaultExecutionOrder(-500)]
    [MovedFrom(true, "NavigationSimulation", "Assembly-CSharp", "ROS2GroundTruthOdometryPublisher")]
    public sealed class AimdkLocalizationPublisher : MonoBehaviour
    {
        public const string CommandTopic = "/integrated_command";
        public const string InitialPoseTopic = "/relocalization_pose";
        public const string StateTopic = "/x2_sim/localization/state";
        public string topicName = "/slam/lidar_odom";
        public string frameId = "map";
        public string childFrameId = "torso_link";
        public Transform trackedTransform;
        [Min(1f)] public float publishFrequency = 10f;

        public MapLocalization Localization { get; } = new MapLocalization();
        public StoredMap ActiveMap => Localization.IsLocated ? Localization.Map : null;
        public SimulationRobotFrames RobotFrames { get; private set; }
        readonly string sessionId = Guid.NewGuid().ToString("N");
        ROSConnection ros;
        AimdkMapServer mapServer;
        Vector3 previousPosition;
        Quaternion previousRotation;
        TimeMsg previousStamp, generationStamp, locatedStamp;
        double nextPublish, nextState;
        bool started, registered, connected;
        string commandError = "";
        readonly Dictionary<string, long> publishedTfStamps = new Dictionary<string, long>();

        [Serializable]
        sealed class Snapshot
        {
            public string session_id, state, error, last_command_error, map_name;
            public long generation;
            public ulong map_id, map_version;
            public int generation_stamp_sec, located_stamp_sec;
            public uint generation_stamp_nanosec, located_stamp_nanosec;
        }

        void Start()
        {
            started = true;
            EnsureTransportRegistered();
        }

        void OnEnable()
        {
            if (started) EnsureTransportRegistered();
        }

        public void EnsureTransportRegistered()
        {
            if (registered) return;
            if (topicName != "/slam/lidar_odom" || frameId != "map" ||
                childFrameId != "torso_link" || publishFrequency != 10f)
                throw new InvalidOperationException("AIMDK localization requires /slam/lidar_odom, map/torso_link and 10 Hz.");
            ResolveTorso();
            RobotFrames = new SimulationRobotFrames(transform);
            mapServer = GetComponent<AimdkMapServer>();
            mapServer.RegisterTransport();
            ros = ROSConnection.GetOrCreateInstance();
            if (ros.GetTopic(StateTopic)?.IsPublisher != true)
                ros.RegisterPublisher<StringMsg>(StateTopic, 1);
            if (ros.GetTopic("/tf")?.IsPublisher != true)
                ros.RegisterPublisher<TFMessageMsg>("/tf", 8);
            ros.Subscribe<StringMsg>(CommandTopic, ReceiveCommand, reliable: true, latch: true, depth: 1);
            SubscribeInitialPose();
            registered = true;
            generationStamp = RosTime.Now();
            PublishState();
        }

        void SubscribeInitialPose()
        {
            ros.Subscribe<PoseMsg>(InitialPoseTopic, ReceiveInitialPose, reliable: false, depth: 1);
        }

        public void ReceiveCommand(StringMsg message)
        {
            const string prefix = "start_relocalization:";
            if (message?.data == null || !message.data.StartsWith(prefix, StringComparison.Ordinal))
            {
                commandError = "unsupported integrated command; mapping is not implemented";
                PublishState();
                return;
            }
            string id = message.data.Substring(prefix.Length);
            if (!ulong.TryParse(id, NumberStyles.None, CultureInfo.InvariantCulture, out ulong mapId) || mapId == 0)
                Localization.Invalidate("invalid map ID");
            else
                Localization.Begin(mapServer.Catalog?.FindById(mapId), Time.realtimeSinceStartupAsDouble);
            commandError = "";
            StateChanged();
            ros.DiscardPendingSubscriberMessages(InitialPoseTopic);
        }

        public void ReceiveInitialPose(PoseMsg estimate)
        {
            if (Localization.Map == null || trackedTransform == null) return;
            PoseMsg truth = Localization.Map.WorldPose(trackedTransform.position, trackedTransform.rotation);
            if (Localization.Accept(estimate, truth, Time.realtimeSinceStartupAsDouble))
            {
                locatedStamp = RosTime.Now();
                ResetDerivativeHistory();
                ros.RegisterPublisher<OdometryMsg>(topicName, 1, latch: true, reliable: true);
                nextPublish = Time.realtimeSinceStartupAsDouble + 0.1;
            }
            PublishState();
        }

        void Update()
        {
            bool available = !ros.HasConnectionError;
            if (connected && !available)
            {
                Localization.Invalidate("transport lost; a fresh relocalization is required");
                StateChanged();
            }
            connected = available;
            double now = Time.realtimeSinceStartupAsDouble;
            if (Localization.Advance(now)) StateChanged();
            PublishIfDue(now);
            if (now >= nextState)
            {
                PublishState();
                nextState = now + 0.25;
            }
        }

        void FixedUpdate()
        {
            // Physics can advance through several steps during a slow rendered frame.
            // Sample on the main thread between those steps as well as during Update.
            if (registered) PublishIfDue(Time.realtimeSinceStartupAsDouble);
        }

        void PublishIfDue(double now)
        {
            if (!Localization.IsLocated || now < nextPublish) return;
            PublishGroundTruth();
            nextPublish += 0.1;
            // Retain phase after a short stall; every sample uses the current real pose.
            if (nextPublish < now - 0.5) nextPublish = now + 0.1;
        }

        public TransformStampedMsg CaptureMapTransform(TimeMsg stamp)
        {
            if (ActiveMap == null || trackedTransform == null) return null;
            PoseMsg pose = ActiveMap.WorldPose(trackedTransform.position, trackedTransform.rotation);
            if (!MapLocalization.ValidPose(pose)) return null;
            return new TransformStampedMsg
            {
                header = new HeaderMsg { stamp = stamp, frame_id = "map" },
                child_frame_id = "torso_link",
                transform = new TransformMsg
                {
                    translation = new Vector3Msg(pose.position.x, pose.position.y, pose.position.z),
                    rotation = pose.orientation
                }
            };
        }

        void PublishGroundTruth()
        {
            if (trackedTransform == null)
            {
                Localization.Invalidate("torso_link is unavailable");
                StateChanged();
                return;
            }
            TimeMsg stamp = RosTime.Now();
            PoseMsg pose = ActiveMap.WorldPose(trackedTransform.position, trackedTransform.rotation);
            if (!MapLocalization.ValidPose(pose))
            {
                Localization.Invalidate("torso_link pose is not finite");
                StateChanged();
                return;
            }
            double dt = Seconds(stamp) - Seconds(previousStamp);
            // A paused simulation clock must not generate repeated TF timestamps.
            if (dt <= 0) return;
            Vector3 localVelocity = trackedTransform.InverseTransformDirection(
                (trackedTransform.position - previousPosition) / (float)dt);
            Quaternion delta = Quaternion.Inverse(previousRotation) * trackedTransform.rotation;
            delta.ToAngleAxis(out float degrees, out Vector3 axis);
            if (degrees > 180) degrees -= 360;
            Vector3 angular = axis.sqrMagnitude > 1e-8f
                ? axis.normalized * (degrees * Mathf.Deg2Rad / (float)dt) : Vector3.zero;
            ros.Publish(topicName, new OdometryMsg
            {
                header = new HeaderMsg { frame_id = "map", stamp = stamp },
                child_frame_id = "torso_link",
                pose = new PoseWithCovarianceMsg { pose = pose },
                twist = new TwistWithCovarianceMsg
                {
                    twist = new TwistMsg
                    {
                        linear = localVelocity.To<FLU>(),
                        angular = new Vector3Msg(-angular.z, angular.x, -angular.y)
                    }
                }
            });
            PublishBodyTransforms(stamp);
            previousPosition = trackedTransform.position;
            previousRotation = trackedTransform.rotation;
            previousStamp = stamp;
        }

        public void ResetDerivativeHistory()
        {
            ResolveTorso();
            previousPosition = trackedTransform.position;
            previousRotation = trackedTransform.rotation;
            previousStamp = RosTime.Now();
        }

        public void ResetLocalization()
        {
            Localization.Reset();
            StateChanged();
            if (registered)
            {
                ros.DiscardPendingSubscriberMessages(InitialPoseTopic);
            }
        }

        void StateChanged()
        {
            generationStamp = RosTime.Now();
            locatedStamp = null;
            publishedTfStamps.Clear();
            if (ros == null) return;
            ros.UnregisterPublisher(topicName);
            ros.GetTopic("/tf")?.MessageSender?.ClearAllHistory();
            PublishState();
        }

        public void PublishBodyTransforms(TimeMsg stamp)
        {
            if (!registered || RobotFrames == null) return;
            var frames = new List<TransformStampedMsg>(RobotFrames.CaptureBody(stamp));
            TransformStampedMsg global = CaptureMapTransform(stamp);
            if (global != null) frames.Add(global);
            PublishCapturedTransforms(frames);
        }

        public void PublishCapturedTransforms(IEnumerable<TransformStampedMsg> frames)
        {
            if (!registered) return;
            var pending = new List<TransformStampedMsg>();
            foreach (TransformStampedMsg frame in frames)
            {
                long stamp = (long)frame.header.stamp.sec * 1000000000L + frame.header.stamp.nanosec;
                if (publishedTfStamps.TryGetValue(frame.child_frame_id, out long previous) && stamp <= previous)
                    continue;
                publishedTfStamps[frame.child_frame_id] = stamp;
                pending.Add(frame);
            }
            if (pending.Count > 0) ros.Publish("/tf", new TFMessageMsg(pending.ToArray()));
        }

        void PublishState()
        {
            if (ros == null) return;
            ros.Publish(StateTopic, new StringMsg(JsonUtility.ToJson(new Snapshot
            {
                session_id = sessionId,
                generation = Localization.Generation,
                state = Localization.State,
                error = Localization.Error,
                last_command_error = commandError,
                map_id = Localization.Map?.Id ?? 0,
                map_version = Localization.Map?.Version ?? 0,
                map_name = Localization.Map?.Name ?? "",
                generation_stamp_sec = generationStamp?.sec ?? 0,
                generation_stamp_nanosec = generationStamp?.nanosec ?? 0,
                located_stamp_sec = locatedStamp?.sec ?? 0,
                located_stamp_nanosec = locatedStamp?.nanosec ?? 0
            })));
        }

        void ResolveTorso()
        {
            if (trackedTransform != null && trackedTransform.name == "torso_link") return;
            foreach (Transform child in GetComponentsInChildren<Transform>(true))
                if (child.name == "torso_link") { trackedTransform = child; return; }
            throw new InvalidOperationException("AIMDK localization requires the actual torso_link transform.");
        }

        static double Seconds(TimeMsg stamp) => stamp == null ? 0 : stamp.sec + stamp.nanosec * 1e-9;

        void ReleaseTransport()
        {
            if (!registered) return;
            Localization.Reset();
            StateChanged();
            ros.Unsubscribe(CommandTopic);
            ros.Unsubscribe(InitialPoseTopic);
            registered = false;
        }

        void OnDisable() => ReleaseTransport();
        void OnDestroy() => ReleaseTransport();
    }
}
