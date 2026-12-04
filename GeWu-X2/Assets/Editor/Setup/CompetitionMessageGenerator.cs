using System;
using System.IO;
using System.Text.RegularExpressions;
using X02.Robotics.ROS2ZenohConnector.MessageGeneration;
using UnityEngine;

namespace NavigationSimulation
{
    public static class CompetitionMessageGenerator
    {
        public static void GenerateAimdkMapMessages()
        {
            string packagePath = Path.GetFullPath(Path.Combine(
                Application.dataPath, "../../example/ros2_ws/src/aimdk_msgs"));
            const string outputPath = "Assets/Scripts/Generated/RosMessages";
            foreach (string name in new[] { "NaviPoint", "QRCode", "QRPoint", "HRPoint", "Path", "Region" })
                MessageAutoGen.GenerateSingleMessage(
                    Path.Combine(packagePath, "msg", name + ".msg"),
                    outputPath, "aimdk_msgs", true);
            ServiceAutoGen.GenerateSingleService(
                Path.Combine(packagePath, "srv", "GetStoredMapByName.srv"),
                outputPath, "aimdk_msgs", true);
            UnityEditor.AssetDatabase.Refresh();
            Debug.Log("Generated Unity AimDK stored map interfaces.");
        }

        public static void GenerateAimdkControlMessages()
        {
            string packagePath = Path.GetFullPath(Path.Combine(
                Application.dataPath, "../../example/ros2_ws/src/aimdk_msgs"));
            const string outputPath = "Assets/Scripts/Generated/RosMessages";
            foreach (string name in new[]
            {
                "McCommonState", "McRuntimeModel", "McMotionStatus", "McServoStatus",
                "McFsmState", "McBodyPoseStatus", "McHandStatus", "McPlayerState",
                "McControlArea", "McMotionType", "McLocomotionSpeedStatus",
                "McLocomotionSpeedMode", "McLocomotionSpeedBounds", "UpperBodyCommandArray",
                "McAction", "McActionStatus", "McActionInfo", "McActionCommand"
            })
                MessageAutoGen.GenerateSingleMessage(
                    Path.Combine(packagePath, "msg", name + ".msg"),
                    outputPath, "aimdk_msgs", true);
            foreach (string name in new[]
            {
                "GetCurrentInputSource", "GetHandType", "GetMcAction", "SetMcAction",
                "GetAllJointState"
            })
                ServiceAutoGen.GenerateSingleService(
                    Path.Combine(packagePath, "srv", name + ".srv"),
                    outputPath, "aimdk_msgs", true);
            UnityEditor.AssetDatabase.Refresh();
            Debug.Log("Generated Unity AimDK control interfaces.");
        }

        public static void GenerateAimdkScreenMessages()
        {
            string packagePath = Path.GetFullPath(Path.Combine(
                Application.dataPath, "../../example/ros2_ws/src/aimdk_msgs"));
            const string outputPath = "Assets/Scripts/Generated/RosMessages";
            foreach (string name in new[] { "FaceEmojiStatus" })
                MessageAutoGen.GenerateSingleMessage(
                    Path.Combine(packagePath, "msg", name + ".msg"),
                    outputPath, "aimdk_msgs", true);
            foreach (string name in new[] { "PlayEmoji", "PlayEmojiGroup" })
                ServiceAutoGen.GenerateSingleService(
                    Path.Combine(packagePath, "srv", name + ".srv"),
                    outputPath, "aimdk_msgs", true);
            UnityEditor.AssetDatabase.Refresh();
            Debug.Log("Generated Unity AimDK screen interfaces.");
        }

        public static void GenerateAimdkAudioMessages()
        {
            string packagePath = Path.GetFullPath(Path.Combine(
                Application.dataPath, "../../example/ros2_ws/src/aimdk_msgs"));
            const string outputPath = "Assets/Scripts/Generated/RosMessages";
            string temporaryDirectory = Path.Combine(Path.GetTempPath(), "x02-aimdk-audio-generation");
            Directory.CreateDirectory(temporaryDirectory);
            foreach (string name in new[]
            {
                "FocusRequester", "FocusResponse", "AudioData", "AudioInfo", "AudioPlayback",
                "TtsPriorityLevel", "PlayTtsRequest", "PlayTtsResponse",
                "AudioVadStateType", "ProcessedAudioOutput", "AudioFile",
                "AudioCapture", "PlayStateType", "PlayStateChange"
            })
            {
                string source = File.ReadAllText(Path.Combine(packagePath, "msg", name + ".msg"));
                source = Regex.Replace(source, @"0x[0-9a-fA-F]+",
                    match => Convert.ToInt32(match.Value.Substring(2), 16).ToString());
                string input = Path.Combine(temporaryDirectory, name + ".msg");
                File.WriteAllText(input, source);
                MessageAutoGen.GenerateSingleMessage(input, outputPath, "aimdk_msgs", true);
            }
            foreach (string name in new[]
            {
                "RequestAudioFocus", "AbandonAudioFocus", "PlayTts",
                "SetMicSourceRequest", "GetMicSourceRequest", "GetVolume",
                "SetVolume", "GetMute", "SetMute", "StopAudioPlay", "PlayAudioFile"
            })
            {
                ServiceAutoGen.GenerateSingleService(
                    Path.Combine(packagePath, "srv", name + ".srv"),
                    outputPath, "aimdk_msgs", true);
            }
            UnityEditor.AssetDatabase.Refresh();
            Debug.Log("Generated Unity AimDK audio interfaces.");
        }

        public static void GenerateAimdkMessages()
        {
            string packagePath = Path.GetFullPath(Path.Combine(
                Application.dataPath, "../../example/ros2_ws/src/aimdk_msgs"));
            const string outputPath = "Assets/Scripts/Generated/RosMessages";
            string temporaryDirectory = Path.Combine(
                Path.GetTempPath(), "x02-aimdk-message-generation");
            Directory.CreateDirectory(temporaryDirectory);
            foreach (string sourcePath in Directory.GetFiles(
                Path.Combine(packagePath, "msg"), "*.msg"))
            {
                // The inherited message parser does not parse ROS integer hex
                // literals. Normalize only the temporary generator input while
                // keeping the distributed AimDK definitions byte-for-byte exact.
                string source = Regex.Replace(File.ReadAllText(sourcePath), @"0x[0-9a-fA-F]+",
                    match => Convert.ToInt32(match.Value.Substring(2), 16).ToString());
                string temporaryPath = Path.Combine(
                    temporaryDirectory, Path.GetFileName(sourcePath));
                File.WriteAllText(temporaryPath, source);
                MessageAutoGen.GenerateSingleMessage(
                    temporaryPath, outputPath, "aimdk_msgs", true);
            }
            ServiceAutoGen.GeneratePackageServices(
                packagePath, outputPath, "aimdk_msgs", true);
            Debug.Log("Generated Unity AimDK messages for competition control.");
        }
    }
}
