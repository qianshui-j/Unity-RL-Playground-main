using System;
using System.Collections.Generic;
using System.IO;
using System.Threading.Tasks;
using RosMessageTypes.Aimdk;
using RosMessageTypes.Std;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;

namespace NavigationSimulation
{
    [RequireComponent(typeof(AudioSource))]
    public sealed class AimdkAudioController : MonoBehaviour
    {
        public const string ServicePrefix = "/aimdk_5Fmsgs/srv/";
        public const string PlaybackTopic = "/aima/hal/audio/playback";
        public const string FocusTopic = "/aima/hal/audio/focus_response";
        public const string PlayStateTopic = "/aima/hal/audio/play_state";
        public const string StatusTopic = "/x2_sim/audio/state";
        public string defaultAudioDirectory = "";
        public uint audioVolume = 100;
        public bool muted;

        readonly AimdkAudioFocus focus = new AimdkAudioFocus();
        readonly AimdkAudioBuffer buffer = new AimdkAudioBuffer(AimdkPcm.SampleRate * 120);
        readonly Queue<TtsPlayback> ttsQueue = new Queue<TtsPlayback>();
        readonly List<TtsPlayback> pendingTts = new List<TtsPlayback>();
        ROSConnection ros;
        AudioSource output;
        AudioClip streamingClip;
        string playbackPackage = "";
        bool registered, streamEnded;
        double nextStatus;
        double lastPacketAt;
        double playbackStartedDsp, playbackOutputLatency;
        int playbackGeneration;
        uint ttsPriority;
        uint ttsWeight;
        string lastError = "";
        uint automaticPriority, automaticWeight;
        string automaticPackage = "";
        long receivedSamples;
        long rejectedPackets;

        sealed class TtsPlayback
        {
            public float[] Samples;
            public PlayTtsRequestMsg Request;
        }

        [Serializable]
        sealed class AudioState
        {
            public string focus_owner, playback_package, error;
            public bool playing, muted;
            public uint volume;
            public int buffered_samples;
            public long received_samples, rendered_samples, rejected_packets, underflow_samples;
            public int audio_callback_block;
            public double rendered_energy, dsp_time;
        }

        void Awake()
        {
            output = GetComponent<AudioSource>();
            output.playOnAwake = false;
            output.loop = true;
            output.spatialBlend = 0;
            output.dopplerLevel = 0;
        }

        void Start() { EnsureTransportRegistered(); }

        public void EnsureTransportRegistered()
        {
            if (registered) return;
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<FocusResponseMsg>(FocusTopic, queue_size: 16, latch: true);
            ros.RegisterPublisher<PlayStateChangeMsg>(PlayStateTopic, queue_size: 16, latch: true, reliable: false);
            ros.RegisterPublisher<StringMsg>(StatusTopic, queue_size: 1);
            ros.Subscribe<AudioPlaybackMsg>(PlaybackTopic, ReceivePlayback, reliable: true);
            ros.ImplementService<RequestAudioFocusRequest, RequestAudioFocusResponse>(
                ServicePrefix + "RequestAudioFocus", RequestFocus);
            ros.ImplementService<AbandonAudioFocusRequest, AbandonAudioFocusResponse>(
                ServicePrefix + "AbandonAudioFocus", AbandonFocus);
            ros.ImplementService<GetVolumeRequest, GetVolumeResponse>(ServicePrefix + "GetVolume",
                request => new GetVolumeResponse(Success(), audioVolume));
            ros.ImplementService<SetVolumeRequest, SetVolumeResponse>(ServicePrefix + "SetVolume", SetVolume);
            ros.ImplementService<GetMuteRequest, GetMuteResponse>(ServicePrefix + "GetMute",
                request => new GetMuteResponse(Success(), muted));
            ros.ImplementService<SetMuteRequest, SetMuteResponse>(ServicePrefix + "SetMute", SetMute);
            ros.ImplementService<StopAudioPlayRequest, StopAudioPlayResponse>(ServicePrefix + "StopAudioPlay",
                request => { StopPlayback(); return new StopAudioPlayResponse(Success()); });
            ros.ImplementService<PlayAudioFileRequest, PlayAudioFileResponse>(
                ServicePrefix + "PlayAudioFile", PlayFile);
            ros.ImplementService<PlayTtsRequest, PlayTtsResponse>(ServicePrefix + "PlayTts", PlayTts);
            AimdkMicrophoneCapture microphone = GetComponent<AimdkMicrophoneCapture>();
            if (microphone == null) microphone = gameObject.AddComponent<AimdkMicrophoneCapture>();
            microphone.EnsureTransportRegistered(ros);
            registered = true;
            PublishPlayState(PlayStateTypeMsg.PLAYER_STATE_CLOSED, "");
            Debug.Log("Unity AimDK local audio interfaces registered.", this);
        }

        static CommonResponseMsg Success() { return Response(CommonStateMsg.SUCCESS, ""); }
        static CommonResponseMsg Response(int status, string message)
        {
            var result = new CommonResponseMsg();
            result.status.value = status;
            result.header.stamp = RosTime.Now();
            result.header.code = status == CommonStateMsg.SUCCESS ? 0 : status;
            result.message = message;
            return result;
        }

        RequestAudioFocusResponse RequestFocus(RequestAudioFocusRequest request)
        {
            var response = new RequestAudioFocusResponse();
            var requester = request.focus_requester;
            response.focus_response.pkg_name = requester.pkg_name;
            try
            {
                string previous = focus.Owner;
                bool granted = focus.Request(requester.pkg_name, requester.priority, requester.priority_weight);
                response.focus_response.focus_gain = granted;
                response.reponse = Success();
                if (granted && previous != "" && previous != requester.pkg_name)
                {
                    ros.Publish(FocusTopic, new FocusResponseMsg(previous, false));
                    StopPlayback();
                }
            }
            catch (ArgumentException error)
            {
                response.reponse = Response(CommonStateMsg.INVALID, error.Message);
            }
            return response;
        }

        AbandonAudioFocusResponse AbandonFocus(AbandonAudioFocusRequest request)
        {
            var requester = request.focus_requester;
            focus.Abandon(requester.pkg_name, requester.priority, requester.priority_weight);
            // Let already submitted samples drain; the SDK releases after its EOS.
            return new AbandonAudioFocusResponse(Success(), new FocusResponseMsg(requester.pkg_name, false));
        }

        SetVolumeResponse SetVolume(SetVolumeRequest request)
        {
            if (request.audio_volume > 100)
                return new SetVolumeResponse(Response(CommonStateMsg.INVALID, "Volume must be 0–100."), audioVolume);
            audioVolume = request.audio_volume;
            muted = audioVolume == 0;
            return new SetVolumeResponse(Success(), audioVolume);
        }

        SetMuteResponse SetMute(SetMuteRequest request)
        {
            muted = request.is_mute;
            return new SetMuteResponse(Success(), muted);
        }

        void ReceivePlayback(AudioPlaybackMsg message)
        {
            if (!isActiveAndEnabled) return;
            // An empty packet ends an existing stream, including after focus release.
            if (message.data.data.Length == 0)
            {
                if (playbackPackage == message.pkg_name) streamEnded = true;
                return;
            }
            if (focus.Owner != message.pkg_name || string.IsNullOrWhiteSpace(message.pkg_name))
            {
                rejectedPackets++;
                lastError = "PCM sender does not own audio focus.";
                return;
            }
            try
            {
                float[] samples = AimdkPcm.Decode(message.data.data,
                    message.info.channels, checked((int)message.info.sample_rate));
                AppendPlayback(message.pkg_name, samples, false);
            }
            catch (Exception error)
            {
                rejectedPackets++;
                lastError = error.Message;
                Debug.LogWarning("AimDK PCM rejected: " + error.Message, this);
            }
        }

        void AppendPlayback(string package, float[] samples, bool complete)
        {
            if (playbackPackage != package)
            {
                StopPlayback(false);
                playbackPackage = package;
            }
            buffer.Append(samples);
            receivedSamples += samples.Length;
            streamEnded = complete;
            lastPacketAt = Time.realtimeSinceStartupAsDouble;
            lastError = "";
        }

        async Task<PlayAudioFileResponse> PlayFile(PlayAudioFileRequest request)
        {
            var file = request.file;
            int generation = playbackGeneration;
            try
            {
                if (string.IsNullOrWhiteSpace(file.pkg_name) ||
                    string.IsNullOrWhiteSpace(file.file_name) || Path.GetFileName(file.file_name) != file.file_name)
                    throw new ArgumentException("Specify a package and a file name without directory components.");
                string directory = string.IsNullOrWhiteSpace(file.file_path)
                    ? (string.IsNullOrWhiteSpace(defaultAudioDirectory) ? Application.streamingAssetsPath : defaultAudioDirectory)
                    : file.file_path;
                string path = Path.GetFullPath(Path.Combine(directory, file.file_name));
                string extension = Path.GetExtension(path).ToLowerInvariant();
                if (extension != ".wav" && extension != ".pcm")
                    throw new ArgumentException("Only PCM WAV and raw .pcm files are supported.");
                float[] samples = await Task.Run(() =>
                {
                    if (new FileInfo(path).Length > 64 * 1024 * 1024)
                        throw new ArgumentException("Audio files must be no larger than 64 MiB.");
                    byte[] bytes = File.ReadAllBytes(path);
                    return extension == ".wav" ? AimdkPcm.ReadWave(bytes) :
                        AimdkPcm.Decode(bytes, file.info.channels, checked((int)file.info.sample_rate));
                });
                if (samples.Length > AimdkPcm.SampleRate * 120)
                    throw new ArgumentException("Audio files must be no longer than 120 seconds.");
                double scheduled = request.play_stamps.sec + request.play_stamps.nanosec * 1e-9;
                double delay = scheduled == 0 ? 0 : scheduled - DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() * .001;
                if (delay > 300) throw new ArgumentException("Scheduled playback is more than five minutes away.");
                if (delay > 0) await Task.Delay(TimeSpan.FromSeconds(delay));
                if (!isActiveAndEnabled || generation != playbackGeneration)
                    return new PlayAudioFileResponse(Response(CommonStateMsg.ABORTED, "Playback was stopped."));
                var focusResponse = RequestFocus(new RequestAudioFocusRequest(
                    new CommonRequestMsg(), new FocusRequesterMsg(file.pkg_name, file.priority, file.priority_weight)));
                if (focusResponse.reponse.status.value != CommonStateMsg.SUCCESS)
                    return new PlayAudioFileResponse(focusResponse.reponse);
                if (!focusResponse.focus_response.focus_gain)
                    return new PlayAudioFileResponse(Response(CommonStateMsg.FAILURE, "Higher priority audio focus is held."));
                // A repeated file request has already renewed this package's lease.
                // Clearing its previous playback must not abandon the renewed lease.
                automaticPackage = "";
                StopPlayback();
                AppendPlayback(file.pkg_name, samples, true);
                automaticPackage = file.pkg_name;
                automaticPriority = file.priority;
                automaticWeight = file.priority_weight;
                return new PlayAudioFileResponse(Success());
            }
            catch (Exception error)
            {
                lastError = error.GetBaseException().Message;
                return new PlayAudioFileResponse(Response(CommonStateMsg.INVALID, lastError));
            }
        }

        bool HigherTtsPriority(PlayTtsRequestMsg request)
        {
            return MaximumTtsPriority() > TtsRank(request);
        }

        static uint TtsRank(PlayTtsRequestMsg request)
        {
            return request.priority_level.value * 100u + request.priority_weight;
        }

        uint MaximumTtsPriority()
        {
            uint maximum = ttsPriority * 100 + ttsWeight;
            foreach (TtsPlayback job in ttsQueue) maximum = Math.Max(maximum, TtsRank(job.Request));
            foreach (TtsPlayback job in pendingTts) maximum = Math.Max(maximum, TtsRank(job.Request));
            return maximum;
        }

        async Task<PlayTtsResponse> PlayTts(PlayTtsRequest request)
        {
            var text = request.tts_req;
            var response = new PlayTtsResponse();
            response.tts_resp.text = text.text;
            response.tts_resp.domain = text.domain;
            response.tts_resp.trace_id = text.trace_id;
            response.tts_resp.priority_level.value = text.priority_level.value;
            response.tts_resp.priority_weight = text.priority_weight;
            try
            {
                if (string.IsNullOrWhiteSpace(text.text) || string.IsNullOrWhiteSpace(text.domain) ||
                    text.text.Length > 4096 || text.priority_level.value < 1 ||
                    text.priority_level.value > 10 || text.priority_weight > 99)
                    throw new ArgumentException("Invalid TTS text, domain or priority.");
                if (HigherTtsPriority(text))
                {
                    response.header = Response(CommonStateMsg.FAILURE, "Higher priority TTS is busy.");
                    response.tts_resp.error_code = 1;
                    response.tts_resp.error_message = response.header.message;
                    return response;
                }
                if (pendingTts.Count + ttsQueue.Count >= 16)
                    throw new InvalidOperationException("TTS queue is full.");
                uint currentRank = MaximumTtsPriority();
                if (currentRank != 0 && (TtsRank(text) > currentRank || text.is_interrupted))
                    StopPlayback();
                int generation = playbackGeneration;
                var job = new TtsPlayback { Request = text };
                pendingTts.Add(job);
                float[] samples;
                try { samples = await AimdkLocalSpeech.Synthesize(text.text); }
                finally { pendingTts.Remove(job); }
                if (!isActiveAndEnabled || generation != playbackGeneration)
                    throw new OperationCanceledException("Playback was stopped.");
                if (HigherTtsPriority(text))
                {
                    response.header = Response(CommonStateMsg.FAILURE, "Higher priority TTS is busy.");
                    response.tts_resp.error_code = 1;
                    response.tts_resp.error_message = response.header.message;
                    return response;
                }
                job.Samples = samples;
                ttsQueue.Enqueue(job);
                response.header = Success();
                response.tts_resp.is_success = true;
            }
            catch (Exception error)
            {
                response.header = Response(CommonStateMsg.FAILURE, error.GetBaseException().Message);
                response.tts_resp.error_code = 3;
                response.tts_resp.error_message = response.header.message;
                lastError = response.header.message;
            }
            return response;
        }

        void Update()
        {
            if (!registered) return;
            output.volume = Mathf.Clamp01(audioVolume / 100f);
            output.mute = muted;
            if (buffer.Count == 0 && !output.isPlaying && ttsQueue.Count > 0)
            {
                TtsPlayback job = ttsQueue.Dequeue();
                AppendPlayback(job.Request.domain, job.Samples, true);
                ttsPriority = job.Request.priority_level.value;
                ttsWeight = job.Request.priority_weight;
            }
            // Unity's streaming reader requests blocks ahead of the speaker clock.
            // A complete reader block plus one block of transport jitter must be
            // queued before starting a paced ROS stream.
            int prebuffer = Math.Max(8000, buffer.LargestReadBlock * 2);
            if (!output.isPlaying && PlaybackReady(buffer.Count, streamEnded, prebuffer,
                Time.realtimeSinceStartupAsDouble - lastPacketAt))
            {
                int streamGeneration = buffer.BeginPlayback();
                // A clip created while idle can cache silent reader blocks.
                // Start each playback with real queued samples and fresh native
                // stream state, including after an explicit stop or underflow.
                if (streamingClip != null) Destroy(streamingClip);
                streamingClip = AudioClip.Create("AimDK local PCM", AimdkPcm.SampleRate, 1,
                    AimdkPcm.SampleRate, true, samples => buffer.ReadPlayback(samples, streamGeneration));
                output.clip = streamingClip;
                AudioSettings.GetDSPBufferSize(out int blockFrames, out int blocks);
                playbackOutputLatency = (double)blockFrames * blocks /
                    Math.Max(1, AudioSettings.outputSampleRate);
                playbackStartedDsp = AudioSettings.dspTime;
                output.Play();
                PublishPlayState(PlayStateTypeMsg.PLAYER_STATE_PLAYING, playbackPackage);
            }
            // A streaming reader can consume half a second or more at once.
            // Emptying its queue does not mean those samples reached output.
            if (output.isPlaying && buffer.Count == 0 &&
                PlaybackDrained(AudioSettings.dspTime, playbackStartedDsp,
                    buffer.LastContentFrame, playbackOutputLatency) &&
                Time.realtimeSinceStartupAsDouble - lastPacketAt > .15)
            {
                output.Stop();
                PublishPlayState(PlayStateTypeMsg.PLAYER_STATE_STOPED, playbackPackage);
                ttsPriority = ttsWeight = 0;
                if (automaticPackage != "")
                {
                    focus.Abandon(automaticPackage, automaticPriority, automaticWeight);
                    automaticPackage = "";
                }
            }
            if (Time.realtimeSinceStartupAsDouble >= nextStatus)
            {
                ros.Publish(StatusTopic, new StringMsg(JsonUtility.ToJson(new AudioState
                {
                    focus_owner = focus.Owner, playback_package = playbackPackage,
                    playing = output.isPlaying, muted = muted, volume = audioVolume,
                    buffered_samples = buffer.Count, received_samples = receivedSamples,
                    rendered_samples = buffer.RenderedSamples, rendered_energy = buffer.RenderedEnergy,
                    underflow_samples = buffer.UnderflowSamples, audio_callback_block = buffer.LargestReadBlock,
                    rejected_packets = rejectedPackets, error = lastError, dsp_time = AudioSettings.dspTime
                })));
                nextStatus = Time.realtimeSinceStartupAsDouble + .2;
            }
        }

        static bool PlaybackDrained(double dspNow, double startedDsp, long contentFrames, double latency)
        {
            return dspNow >= startedDsp + (double)contentFrames / AimdkPcm.SampleRate + latency;
        }

        static bool PlaybackReady(int buffered, bool ended, int prebuffer, double idleSeconds)
        {
            // A short stream may omit the SDK's optional empty end marker.
            // Once input is quiet, play its real samples instead of waiting forever.
            return buffered > 0 && (ended || buffered >= prebuffer || idleSeconds >= .15);
        }

        void StopPlayback(bool clearTts = true)
        {
            if (clearTts) playbackGeneration++;
            bool wasPlaying = output != null && output.isPlaying;
            if (output != null) output.Stop();
            buffer.Clear();
            if (wasPlaying && playbackPackage != "" && ros != null)
                PublishPlayState(PlayStateTypeMsg.PLAYER_STATE_STOPED, playbackPackage);
            if (automaticPackage != "")
                focus.Abandon(automaticPackage, automaticPriority, automaticWeight);
            playbackPackage = "";
            automaticPackage = "";
            streamEnded = false;
            ttsPriority = ttsWeight = 0;
            if (clearTts) { ttsQueue.Clear(); pendingTts.Clear(); }
        }

        void PublishPlayState(byte state, string package)
        {
            ros.Publish(PlayStateTopic, new PlayStateChangeMsg(package, new PlayStateTypeMsg(state)));
        }

        void OnDisable() { StopPlayback(); }
        void OnDestroy()
        {
            if (streamingClip != null) Destroy(streamingClip);
        }
    }
}
