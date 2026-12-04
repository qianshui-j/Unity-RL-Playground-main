using System;
using System.Linq;
using RosMessageTypes.Aimdk;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;

namespace NavigationSimulation
{
    [RequireComponent(typeof(FaceEmojiDisplay))]
    public sealed class AimdkScreenController : MonoBehaviour
    {
        public const string StatusTopic = "/face_ui_proxy/status";
        public const string StateTopic = "/x2_sim/screen/state";
        public const string ImageTopic = "/x2_sim/screen/image";
        const string ServicePrefix = "/aimdk_5Fmsgs/srv/";
        readonly FaceEmojiPlayback playback = new FaceEmojiPlayback();
        FaceEmojiDisplay display;
        ROSConnection ros;
        bool registered, started;
        double nextStatus, nextDiagnostics;
        uint sequence;
        string requestTrace = "", requestError = "";
        bool requestAccepted;

        [Serializable]
        sealed class ScreenState
        {
            public bool display_ready, active, last_request_success;
            public int emotion_id, mode, priority, status, width, height, surface_vertices;
            public long render_count;
            public double remaining_ms;
            public string name, trace_id, last_request_trace_id, error;
        }

        void Start()
        {
            started = true;
            display = GetComponent<FaceEmojiDisplay>();
            display.Initialize();
            EnsureTransportRegistered();
        }

        public void EnsureTransportRegistered()
        {
            if (registered) return;
            if (display == null) display = GetComponent<FaceEmojiDisplay>();
            ros = ROSConnection.GetOrCreateInstance();
            if (ros.GetTopic(StatusTopic)?.IsPublisher != true)
                ros.RegisterPublisher<FaceEmojiStatusMsg>(StatusTopic, queue_size: 1, latch: true, reliable: false);
            if (ros.GetTopic(StateTopic)?.IsPublisher != true)
                ros.RegisterPublisher<StringMsg>(StateTopic, queue_size: 1, latch: true);
            if (ros.GetTopic(ImageTopic)?.IsPublisher != true)
                ros.RegisterPublisher<ImageMsg>(ImageTopic, queue_size: 1, reliable: false);
            ros.ImplementService<PlayEmojiRequest, PlayEmojiResponse>(ServicePrefix + "PlayEmoji", PlayEmoji);
            ros.ImplementService<PlayEmojiGroupRequest, PlayEmojiGroupResponse>(
                ServicePrefix + "PlayEmojiGroup", PlayEmojiGroup);
            registered = true;
            PublishStatus();
            Debug.Log("Unity AimDK expression services and ROS topics registered.", this);
        }

        PlayEmojiResponse PlayEmoji(PlayEmojiRequest request)
        {
            bool accepted = Request(new[] { request.emotion_id }, request.mode, request.priority);
            // AimDK documents this common header as unused: UNKNOWN status and zero code.
            return new PlayEmojiResponse(new CommonResponseMsg(), accepted, ResponseMessage());
        }

        PlayEmojiGroupResponse PlayEmojiGroup(PlayEmojiGroupRequest request)
        {
            bool accepted = Request(request.emotion_ids, request.mode, request.priority);
            return new PlayEmojiGroupResponse(new CommonResponseMsg(), accepted, ResponseMessage());
        }

        string ResponseMessage()
        {
            return requestAccepted ? "Playing; trace_id=" + requestTrace : requestError;
        }

        bool Request(byte[] ids, byte mode, int priority)
        {
            double now = Time.unscaledTimeAsDouble;
            if (playback.Advance(now)) PublishStatus();
            requestTrace = Guid.NewGuid().ToString("N");
            requestAccepted = false;
            if (this == null || !isActiveAndEnabled || display == null || !display.Ready)
                requestError = "Expression controller/display is unavailable.";
            else
                requestAccepted = playback.TryPlay(ids, mode, priority, requestTrace, now, out requestError);
            if (requestAccepted)
            {
                display.Draw(playback.CurrentId, playback.ItemElapsed, true);
                PublishStatus();
                nextStatus = now + 1;
            }
            PublishDiagnostics();
            return requestAccepted;
        }

        void Update()
        {
            if (!registered) return;
            double now = Time.unscaledTimeAsDouble;
            bool changed = display.Ready ? playback.Advance(now) : playback.Stop();
            display.Draw(playback.CurrentId, playback.Status == FaceEmojiPlayback.Idle ? now : playback.ItemElapsed);
            if (changed) PublishStatus();
            if (playback.IsPlaying && now >= nextStatus)
            {
                PublishStatus();
                nextStatus = now + 1;
            }
            if (now >= nextDiagnostics)
            {
                nextDiagnostics = now + 1;
                PublishDiagnostics();
                PublishImage();
            }
        }

        void OnEnable()
        {
            if (started) EnsureTransportRegistered();
        }

        void OnDisable() { ReleaseTransport(); }
        void OnDestroy() { ReleaseTransport(); }

        void ReleaseTransport()
        {
            if (!registered) return;
            try
            {
                if (ros != null)
                {
                    if (playback.Stop()) PublishStatus();
                    ros.RemoveUnityService(ServicePrefix + "PlayEmoji");
                    ros.RemoveUnityService(ServicePrefix + "PlayEmojiGroup");
                }
            }
            finally { registered = false; }
        }

        void PublishStatus()
        {
            if (!registered) return;
            var message = new FaceEmojiStatusMsg();
            message.header.stamp = RosTime.Now();
            message.header.meas_stamp = message.header.stamp;
            message.header.frame_id = "head_pitch_link";
            message.header.sequence = sequence++;
            message.e_id = playback.CurrentId;
            message.e_path = FaceEmojiCatalog.Find(playback.CurrentId)?.Path ?? "";
            message.e_path_list = playback.CopyIds().Select(id => FaceEmojiCatalog.Find(id).Path).ToArray();
            message.mode = playback.Mode;
            message.priority = playback.Priority;
            message.status = playback.Status;
            message.time_to_end_ms = playback.RemainingMilliseconds;
            // Procedural textures are the documented image layer, not an official video asset.
            message.display_type = display.Ready && playback.CurrentId != 0 ? (byte)4 : (byte)0;
            message.trace_id = playback.TraceId;
            ros.Publish(StatusTopic, message);
        }

        void PublishDiagnostics()
        {
            if (!registered) return;
            var state = new ScreenState
            {
                display_ready = display.Ready, active = playback.IsPlaying,
                emotion_id = playback.CurrentId, mode = playback.Mode, priority = playback.Priority,
                status = playback.Status, remaining_ms = playback.RemainingMilliseconds,
                name = FaceEmojiCatalog.Find(playback.CurrentId)?.Name ?? "默认",
                trace_id = playback.TraceId, last_request_trace_id = requestTrace,
                last_request_success = requestAccepted,
                error = display.Ready ? requestError : display.Error,
                render_count = display.RenderCount,
                width = FaceEmojiRaster.Width, height = FaceEmojiRaster.Height,
                surface_vertices = display.VertexCount
            };
            ros.Publish(StateTopic, new StringMsg(JsonUtility.ToJson(state)));
        }

        void PublishImage()
        {
            if (!display.Ready) return;
            Color32[] pixels = display.Pixels;
            var data = new byte[pixels.Length * 4];
            for (int i = 0; i < pixels.Length; ++i)
            {
                data[i * 4] = pixels[i].r; data[i * 4 + 1] = pixels[i].g;
                data[i * 4 + 2] = pixels[i].b; data[i * 4 + 3] = pixels[i].a;
            }
            // Raster rows are already top-to-bottom, matching sensor_msgs/Image.
            var message = new ImageMsg();
            message.header.stamp = RosTime.Now();
            message.header.frame_id = "head_pitch_link";
            message.width = FaceEmojiRaster.Width;
            message.height = FaceEmojiRaster.Height;
            message.encoding = "rgba8";
            message.step = FaceEmojiRaster.Width * 4;
            message.data = data;
            ros.Publish(ImageTopic, message);
        }
    }
}
