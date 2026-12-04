using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;

namespace NavigationSimulation
{
    /// <summary>Isolated Play Mode transport/physics smoke; does not run the humanoid policy.</summary>
    [InitializeOnLoad]
    public static class AimdkPlayModeSmoke
    {
        private const string Key = "AimdkPlayModeSmoke.running";
        private const string ActivePath = "/tmp/unity-aimdk-play-active";
        static AimdkPlayModeSmoke() { EditorApplication.update += Tick; }

        public static void Run()
        {
            // -executeMethod is invoked again after the domain reload used to enter
            // Play Mode. Keep the temporary scene and ROS service single-instance.
            if (File.Exists(ActivePath))
            {
                SessionState.SetBool(Key, true);
                SessionState.SetString(Key + ".deadline", File.ReadAllText(ActivePath));
                return;
            }
            string deadline = DateTime.UtcNow.AddSeconds(90).ToString("O");
            File.WriteAllText(ActivePath, deadline);
            SessionState.SetBool(Key, true);
            SessionState.SetString(Key + ".deadline", deadline);
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            var robot = new GameObject("AimDK interface test body");
            var command = robot.AddComponent<Ros2VelocityCommandSubscriber>();
            command.sensorInitializationHoldSeconds = 0f;
            command.emulateInputSourceService = false;
            command.preRegisteredInputSource = "nav2";
            robot.AddComponent<AimdkLocalizationPublisher>();
            var clock = robot.AddComponent<SimulationClockPublisher>();
            clock.simulationSpeed = 1f;
            var connection = ROSConnection.GetOrCreateInstance();
            connection.RosIPAddress = "127.0.0.1";
            connection.RosPort = 10081;
            connection.ConnectOnStart = true;
            EditorApplication.isPlaying = true;
        }

        private static void Tick()
        {
            if (!SessionState.GetBool(Key, false)) return;
            bool passed = File.Exists("/tmp/unity-aimdk-play-passed");
            bool timedOut = DateTime.UtcNow > DateTime.Parse(SessionState.GetString(Key + ".deadline", ""));
            if (!passed && !timedOut) return;
            SessionState.SetBool(Key, false);
            File.Delete(ActivePath);
            Debug.Log(passed ? "AimDK Play Mode smoke passed" : "AimDK Play Mode smoke timed out");
            EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
