using System;
using System.IO;
using System.Reflection;
using UnityEngine;

namespace ElderCare.InterfaceValidation
{
    /// <summary>Test-only native microphone configuration; never supplies fabricated PCM.</summary>
    [DefaultExecutionOrder(200)]
    public sealed class AimdkAudioInputFixture : MonoBehaviour
    {
        const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
        Behaviour microphone;
        string directory, originalBuiltIn, originalExternal;
        string[] devices;
        int requestId;
        string operation = "boot", error = "";
        bool accepted;
        double nextState;

        [Serializable]
        sealed class InputCommand
        {
            public int request_id;
            public string operation;
            public string built_in;
            public string external;
        }

        [Serializable]
        sealed class InputState
        {
            public string fixture = "native_unity_microphone_configuration";
            public string[] devices;
            public string selected_device, requested_pulse_source, operation, error;
            public int completed_request, source_id, sample_rate, channels;
            public bool accepted, enabled, recording, voice_active;
            public long captured_frames, processed_vad_frames;
            public double real_time;
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        static void Install()
        {
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--aimdk-audio-input-fixture") < 0) return;
            var host = new GameObject("AIMDK native audio input fixture");
            host.AddComponent(Type.GetType("NavigationSimulation.AimdkAudioController, Assembly-CSharp", true));
            host.AddComponent<AimdkAudioInputFixture>();
        }

        void Start()
        {
            Type type = Type.GetType("NavigationSimulation.AimdkMicrophoneCapture, Assembly-CSharp", true);
            microphone = (Behaviour)GetComponent(type);
            devices = Microphone.devices;
            originalBuiltIn = (string)type.GetField("builtInDevice").GetValue(microphone);
            originalExternal = (string)type.GetField("externalDevice").GetValue(microphone);
            string[] args = Environment.GetCommandLineArgs();
            directory = Path.Combine(Application.persistentDataPath, "aimdk-audio-input-fixture");
            for (int index = 0; index + 1 < args.Length; index++)
                if (args[index] == "--audio-fixture-output") directory = args[index + 1];
            directory = Path.GetFullPath(directory);
            Directory.CreateDirectory(directory);
        }

        void Update()
        {
            string path = Path.Combine(directory, "command.json");
            if (File.Exists(path))
            {
                InputCommand command = JsonUtility.FromJson<InputCommand>(File.ReadAllText(path));
                if (command != null && command.request_id > requestId)
                {
                    requestId = command.request_id;
                    operation = command.operation;
                    error = "";
                    accepted = false;
                    try { Apply(command); accepted = true; }
                    catch (Exception exception) { error = exception.GetBaseException().Message; }
                }
            }
            if (Time.realtimeSinceStartupAsDouble >= nextState)
            {
                nextState = Time.realtimeSinceStartupAsDouble + .05;
                WriteState();
            }
        }

        void Apply(InputCommand command)
        {
            Type type = microphone.GetType();
            switch (command.operation)
            {
                case "names":
                    type.GetField("builtInDevice").SetValue(microphone, command.built_in ?? originalBuiltIn);
                    type.GetField("externalDevice").SetValue(microphone, command.external ?? originalExternal);
                    break;
                case "disable": microphone.enabled = false; break;
                case "enable": microphone.enabled = true; break;
                case "restore":
                    microphone.enabled = false;
                    type.GetField("builtInDevice").SetValue(microphone, originalBuiltIn);
                    type.GetField("externalDevice").SetValue(microphone, originalExternal);
                    microphone.enabled = true;
                    break;
                default: throw new ArgumentException("Unknown input fixture operation: " + command.operation);
            }
        }

        void WriteState()
        {
            Type type = microphone.GetType();
            var clip = type.GetField("microphone", Private).GetValue(microphone) as AudioClip;
            string selected = (string)type.GetField("recordingDevice", Private).GetValue(microphone);
            var state = new InputState
            {
                devices = devices, selected_device = selected,
                requested_pulse_source = Environment.GetEnvironmentVariable("PULSE_SOURCE") ?? "",
                completed_request = requestId, operation = operation, error = error, accepted = accepted,
                source_id = Convert.ToInt32(type.GetField("source", Private).GetValue(microphone)),
                enabled = microphone.enabled,
                recording = clip != null && Microphone.IsRecording(selected),
                sample_rate = clip != null ? clip.frequency : 0, channels = clip != null ? clip.channels : 0,
                voice_active = (bool)type.GetField("voiceActive", Private).GetValue(microphone),
                captured_frames = (long)type.GetField("capturedFrames", Private).GetValue(microphone),
                processed_vad_frames = (long)type.GetField("processedVadFrames", Private).GetValue(microphone),
                real_time = Time.realtimeSinceStartupAsDouble
            };
            File.WriteAllText(Path.Combine(directory, "state.json"), JsonUtility.ToJson(state));
        }
    }
}
