using System;
using System.Collections.Generic;
using RosMessageTypes.Aimdk;
using X02.Robotics.ROS2ZenohConnector;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Expose actual local microphones through the AimDK audio topics.</summary>
    public sealed class AimdkMicrophoneCapture : MonoBehaviour
    {
        public string builtInDevice = "";
        public string externalDevice = "";
        public float vadThreshold = .015f;
        public float vadSilenceSeconds = .5f;
        const string RawTopic = "/aima/hal/audio/capture";
        const string VadTopic = "/agent/process_audio_output";
        ROSConnection ros;
        AudioClip microphone;
        string recordingDevice;
        uint source;
        int position;
        long capturedFrames, capturedPackets, recordedFrames, processedVadFrames;
        int lastRecordedPosition;
        DateTimeOffset captureEpoch;
        bool captureClockInitialized;
        double lastPoll;
        uint sequence;
        bool registered, voiceActive;
        int silenceSamples;
        readonly List<float> vadSamples = new List<float>();
        readonly Queue<float> preRoll = new Queue<float>();

        public void EnsureTransportRegistered(ROSConnection connection)
        {
            if (registered) return;
            ros = connection;
            ros.RegisterPublisher<AudioCaptureMsg>(RawTopic, queue_size: 8);
            ros.RegisterPublisher<ProcessedAudioOutputMsg>(VadTopic, queue_size: 16, latch: true, reliable: false);
            ros.ImplementService<GetMicSourceRequestRequest, GetMicSourceRequestResponse>(
                AimdkAudioController.ServicePrefix + "GetMicSourceRequest", ReadSource);
            ros.ImplementService<SetMicSourceRequestRequest, SetMicSourceRequestResponse>(
                AimdkAudioController.ServicePrefix + "SetMicSourceRequest", SetSource);
            registered = true;
            if (Application.isPlaying && !StartMicrophone(0, out string error))
                Debug.LogWarning("AimDK microphone unavailable: " + error, this);
        }

        GetMicSourceRequestResponse ReadSource(GetMicSourceRequestRequest request)
        {
            bool ready = isActiveAndEnabled && microphone != null && Microphone.IsRecording(recordingDevice);
            return new GetMicSourceRequestResponse(CommonResponse(
                ready ? CommonStateMsg.SUCCESS : CommonStateMsg.NOT_READY,
                ready ? "" : "No local microphone is recording."), source);
        }

        static CommonResponseMsg CommonResponse(int status, string message)
        {
            var response = new CommonResponseMsg();
            response.status.value = status;
            response.header.stamp = RosTime.Now();
            response.header.code = status == CommonStateMsg.SUCCESS ? 0 : status;
            response.message = message;
            return response;
        }

        SetMicSourceRequestResponse SetSource(SetMicSourceRequestRequest request)
        {
            string error;
            bool ok = StartMicrophone(request.mic_source == 0 ? 0u : 1u, out error);
            return new SetMicSourceRequestResponse(CommonResponse(
                ok ? CommonStateMsg.SUCCESS : CommonStateMsg.NOT_READY, error));
        }

        bool StartMicrophone(uint requested, out string error)
        {
            if (!isActiveAndEnabled)
            {
                error = "The local microphone component is disabled.";
                return false;
            }
            string[] devices = Microphone.devices;
            string selected = requested == 0 ? builtInDevice : externalDevice;
            if (selected == "")
                selected = devices.Length > requested ? devices[requested] : "";
            if (selected == "" || Array.IndexOf(devices, selected) < 0)
            {
                error = requested == 0 ? "No local built-in microphone is available." :
                    "No external microphone is configured; select externalDevice in Unity.";
                return false;
            }
            if (microphone != null && source == requested && recordingDevice == selected &&
                Microphone.IsRecording(recordingDevice))
            {
                error = "";
                return true;
            }
            StopMicrophone();
            AudioClip next;
            try { next = Microphone.Start(selected, true, 10, AimdkPcm.SampleRate); }
            catch (Exception exception) { error = exception.Message; return false; }
            if (next == null)
            {
                error = "Unity could not open the selected microphone.";
                return false;
            }
            microphone = next;
            recordingDevice = selected;
            source = requested;
            position = 0;
            capturedFrames = capturedPackets = recordedFrames = processedVadFrames = 0;
            lastRecordedPosition = 0;
            captureClockInitialized = false;
            lastPoll = Time.realtimeSinceStartupAsDouble;
            error = "";
            return true;
        }

        static int CaptureFrameCount(int sampleRate, long packetIndex)
        {
            if (sampleRate <= 0) throw new ArgumentOutOfRangeException(nameof(sampleRate));
            return Math.Max(1, (int)(Math.Round((packetIndex + 1) * sampleRate * .03)
                - Math.Round(packetIndex * sampleRate * .03)));
        }

        void Update()
        {
            if (!registered || microphone == null) return;
            if (!Microphone.IsRecording(recordingDevice))
            {
                Debug.LogWarning("AimDK microphone disconnected.", this);
                StopMicrophone();
                return;
            }
            int current = Microphone.GetPosition(recordingDevice);
            if (current < 0) return;
            double now = Time.realtimeSinceStartupAsDouble;
            if (now - lastPoll >= (double)microphone.samples / microphone.frequency)
            {
                // The ring cursor cannot reveal how many complete laps were
                // lost. End the stream rather than timestamp overwritten data.
                Debug.LogWarning("AimDK microphone ring buffer overrun; select the source again.", this);
                StopMicrophone();
                return;
            }
            lastPoll = now;
            recordedFrames += (current - lastRecordedPosition + microphone.samples) % microphone.samples;
            lastRecordedPosition = current;
            if (recordedFrames - capturedFrames >= microphone.samples)
            {
                Debug.LogWarning("AimDK microphone unread samples were overwritten; select the source again.", this);
                StopMicrophone();
                return;
            }
            if (!captureClockInitialized)
            {
                if (current == 0) return;
                captureEpoch = DateTimeOffset.UtcNow.AddSeconds(-(double)current / microphone.frequency);
                captureClockInitialized = true;
            }
            long available = recordedFrames - capturedFrames;
            for (int count = 0; count < 16; count++)
            {
                int rawFrames = CaptureFrameCount(microphone.frequency, capturedPackets);
                if (available < rawFrames) break;
                float[] samples = new float[rawFrames * microphone.channels];
                if (!microphone.GetData(samples, position)) break;
                position = (position + rawFrames) % microphone.samples;
                available -= rawFrames;
                var message = new AudioCaptureMsg();
                message.stamps = RosTime.FromDateTimeOffset(
                    captureEpoch.AddSeconds((double)capturedFrames / microphone.frequency));
                capturedFrames += rawFrames;
                capturedPackets++;
                message.mic_channels = (byte)microphone.channels;
                message.ref_channels = 0; // Local inputs have no hardware playback-reference channel.
                message.info.channels = (byte)microphone.channels;
                message.info.sample_rate = (uint)microphone.frequency;
                message.info.sample_format = "S16LE";
                message.info.coding_format = "pcm";
                message.data.data = Encode(samples);
                message.info.size = (uint)message.data.data.Length;
                ros.Publish(RawTopic, message);
                // VAD has a fixed 16kHz mono contract even if the device
                // supplies a different actual rate or channel count.
                vadSamples.AddRange(AimdkPcm.Decode(message.data.data,
                    microphone.channels, microphone.frequency));
                ProcessVad();
            }
        }

        void ProcessVad()
        {
            const int frames = 640; // 40ms / 25Hz.
            while (vadSamples.Count >= frames)
            {
                float[] samples = vadSamples.GetRange(0, frames).ToArray();
                vadSamples.RemoveRange(0, frames);
                long firstSample = processedVadFrames;
                processedVadFrames += frames;
                double energy = 0;
                foreach (float sample in samples) energy += sample * sample;
                bool voiced = Math.Sqrt(energy / frames) >= vadThreshold;
                if (!voiceActive)
                {
                    foreach (float sample in samples) preRoll.Enqueue(sample);
                    while (preRoll.Count > 3200) preRoll.Dequeue();
                    if (!voiced) continue;
                    voiceActive = true;
                    silenceSamples = 0;
                    PublishVad(preRoll.ToArray(), AudioVadStateTypeMsg.AUDIO_VAD_STATE_BEGIN,
                        processedVadFrames - preRoll.Count);
                    preRoll.Clear();
                }
                else
                {
                    silenceSamples = voiced ? 0 : silenceSamples + frames;
                    bool ended = silenceSamples >= AimdkPcm.SampleRate * vadSilenceSeconds;
                    PublishVad(samples, ended ? AudioVadStateTypeMsg.AUDIO_VAD_STATE_END :
                        AudioVadStateTypeMsg.AUDIO_VAD_STATE_PROCESSING, firstSample);
                    if (ended) { voiceActive = false; silenceSamples = 0; }
                }
            }
        }

        void PublishVad(float[] samples, byte state, long firstSample)
        {
            var message = new ProcessedAudioOutputMsg();
            message.header.stamp = RosTime.FromDateTimeOffset(DateTimeOffset.UtcNow);
            message.header.meas_stamp = RosTime.FromDateTimeOffset(
                captureEpoch.AddSeconds((double)firstSample / AimdkPcm.SampleRate));
            message.header.sequence = sequence++;
            message.header.frame_id = recordingDevice;
            message.stream_id = source;
            message.audio_vad_state.value = state;
            message.audio_data = Encode(samples);
            ros.Publish(VadTopic, message);
        }

        static byte[] Encode(float[] samples)
        {
            byte[] bytes = new byte[samples.Length * 2];
            for (int index = 0; index < samples.Length; index++)
            {
                float clamped = Mathf.Clamp(samples[index], -1, 1);
                short value = (short)Math.Round(clamped * (clamped < 0 ? 32768 : 32767));
                bytes[index * 2] = (byte)value;
                bytes[index * 2 + 1] = (byte)(value >> 8);
            }
            return bytes;
        }

        void StopMicrophone()
        {
            if (microphone == null) return;
            if (voiceActive && ros != null)
                PublishVad(Array.Empty<float>(), AudioVadStateTypeMsg.AUDIO_VAD_STATE_END, processedVadFrames);
            Microphone.End(recordingDevice);
            Destroy(microphone);
            microphone = null;
            voiceActive = false;
            vadSamples.Clear();
            preRoll.Clear();
            silenceSamples = 0;
            capturedFrames = capturedPackets = recordedFrames = processedVadFrames = 0;
            captureClockInitialized = false;
        }

        void OnEnable()
        {
            if (registered && Application.isPlaying && microphone == null)
            {
                if (!StartMicrophone(source, out string error))
                    Debug.LogWarning("AimDK microphone unavailable: " + error, this);
            }
        }

        void OnDisable() { StopMicrophone(); }

        void OnDestroy()
        {
            StopMicrophone();
            if (!registered || ros == null) return;
            ros.RemoveUnityService(AimdkAudioController.ServicePrefix + "GetMicSourceRequest");
            ros.RemoveUnityService(AimdkAudioController.ServicePrefix + "SetMicSourceRequest");
            registered = false;
        }
    }
}
