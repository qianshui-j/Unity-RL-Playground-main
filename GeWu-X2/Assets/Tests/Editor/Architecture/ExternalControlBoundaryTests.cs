using System;
using System.IO;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public class ExternalControlBoundaryTests
{
    [Test]
    public void RoundLimitHasNoExternalSettingOrRosReadback()
    {
        string source = File.ReadAllText(
            "Assets/Scripts/Simulation/Competition/CompetitionRuntimeController.cs");
        StringAssert.DoesNotContain("--episode-timeout-seconds", source);
        StringAssert.DoesNotContain("episode_timeout_sec", source);
    }

    static readonly string[] RemovedTypes =
    {
        "ElderCareTaskController", "ElderCareTargetLocator",
        "X02TargetNavigationController", "ElderCareArmGraspController",
        "ElderCareGripAngleProfiles",
        "NavigationSimulation.ROS2KeyboardTeleopPublisher",
        "NavigationSimulation.UnityNav2BridgeInstaller",
        "NavigationSimulation.ElderCareSceneRosSmoke",
        "RosMessageTypes.EldercareNavigation.NavigationGoalMsg",
        "RosMessageTypes.EldercareNavigation.NavigationCancelMsg",
        "RosMessageTypes.EldercareNavigation.NavigationStatusMsg"
    };

    [Test]
    public void LegacyPlanningAndAutomaticTaskTypesCannotBeLoaded()
    {
        foreach (var assembly in AppDomain.CurrentDomain.GetAssemblies())
            foreach (string name in RemovedTypes)
                Assert.IsNull(assembly.GetType(name, false), name + " in " + assembly.FullName);
        StringAssert.DoesNotContain("\"com.unity.ai.navigation\"",
            File.ReadAllText("Packages/manifest.json"));
    }

    [Test]
    public void PhysicalExecutionAndIndependentJudgeRemainAvailable()
    {
        foreach (string name in new[]
        {
            "X02LocomotionAgent", "OmniHandGripperController", "OmniPickerLoopClosureController",
            "NavigationSimulation.Ros2VelocityCommandSubscriber",
            "NavigationSimulation.AimdkArmHandController",
            "NavigationSimulation.CompetitionRuntimeController"
        })
            Assert.IsNotNull(Type.GetType(name + ", Assembly-CSharp", false), name);
    }

    [Test]
    public void SavedScenesAndPrefabsHaveNoMissingScriptsOrNavigationComponents()
    {
        int inspected = 0;
        foreach (string guid in AssetDatabase.FindAssets("t:Scene", new[] { "Assets" }))
        {
            string path = AssetDatabase.GUIDToAssetPath(guid);
            Scene scene = EditorSceneManager.OpenScene(path, OpenSceneMode.Additive);
            try
            {
                foreach (var root in scene.GetRootGameObjects()) CheckComponents(root, path);
                inspected++;
            }
            finally { EditorSceneManager.CloseScene(scene, true); }
        }
        foreach (string guid in AssetDatabase.FindAssets("t:Prefab", new[] { "Assets" }))
        {
            string path = AssetDatabase.GUIDToAssetPath(guid);
            GameObject root = PrefabUtility.LoadPrefabContents(path);
            try { CheckComponents(root, path); inspected++; }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }
        Assert.Greater(inspected, 0);
    }

    static void CheckComponents(GameObject root, string path)
    {
        foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
            Assert.AreEqual(0, GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(child.gameObject),
                path + ": " + child.name);
        foreach (Component component in root.GetComponentsInChildren<Component>(true))
        {
            Assert.IsNotNull(component, path);
            CollectionAssert.DoesNotContain(RemovedTypes, component.GetType().FullName, path);
            Assert.IsFalse(component.GetType().FullName.StartsWith("Unity.AI.Navigation.", StringComparison.Ordinal), path);
            Assert.IsFalse(component.GetType().FullName.StartsWith("UnityEngine.AI.NavMesh", StringComparison.Ordinal), path);
        }
    }
}
