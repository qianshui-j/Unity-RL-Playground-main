using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Policies;

namespace NavigationSimulation
{
    /// <summary>Creates and validates the solver-free competition build scene.</summary>
    public static class CompetitionSceneInstaller
    {
        const string ScenePath = "Assets/Scenes/ElderCareSimulation.unity";

        [MenuItem("Robotics/Competition/Install competition runtime")]
        public static void InstallCompetitionRuntime()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            X02LocomotionAgent agent = UnityEngine.Object.FindObjectOfType<X02LocomotionAgent>(true);
            if (agent == null)
                throw new InvalidOperationException("Competition scene has no X02LocomotionAgent.");

            GameObject root = agent.transform.root.gameObject;
            RemoveMasslessHeadFrameBodies(root);
            CompetitionRuntimeController runtime = GetOrAdd<CompetitionRuntimeController>(root);
            AimdkArmHandController armHand = GetOrAdd<AimdkArmHandController>(root);
            GetOrAdd<AimdkMotionController>(root);
            GetOrAdd<AimdkMapServer>(root);
            CompetitionUiController ui = GetOrAdd<CompetitionUiController>(root);
            Ros2VelocityCommandSubscriber velocity = GetOrAdd<Ros2VelocityCommandSubscriber>(root);
            AimdkLocalizationPublisher odometry =
                GetOrAdd<AimdkLocalizationPublisher>(root);
            SimulationClockPublisher clock =
                GetOrAdd<SimulationClockPublisher>(root);
            UnityPhysicsObstaclePublisher obstacles =
                GetOrAdd<UnityPhysicsObstaclePublisher>(root);
            AimdkRgbdCameraPublisher rgbd =
                GetOrAdd<AimdkRgbdCameraPublisher>(root);
            GetOrAdd<CompetitionLightingController>(root);
            GetOrAdd<AimdkAudioController>(root);
            ConfigureScreen(root);

            Transform pelvis = FindPelvis(agent.transform);
            BehaviorParameters behavior = agent.GetComponent<BehaviorParameters>();
            if (behavior == null || behavior.Model == null)
                throw new InvalidOperationException("X02 gait policy model is not configured.");
            DecisionRequester requester = agent.GetComponent<DecisionRequester>();
            if (requester == null)
                requester = agent.gameObject.AddComponent<DecisionRequester>();
            requester.DecisionPeriod = 1;
            requester.TakeActionsBetweenDecisions = true;
            agent.competitionMode = true;
            agent.fixbody = false;
            agent.stableVisualGait = false;
            agent.keyboard = false;
            agent.train = false;
            agent.randomizeFriction = false;
            agent.randomizeBaseMass = false;
            agent.pushRobots = false;
            agent.addNoise = false;
            velocity.locomotionAgent = agent;
            velocity.kinematicBaseExecution = false;
            velocity.topicName = "/aima/mc/locomotion/velocity";
            armHand.graspContactTolerance = 0.001f;
            armHand.captureClosureThreshold = 0.25f;
            ui.uiFont = AssetDatabase.LoadAssetAtPath<Font>(
                "Assets/SceneEnvironment/Fonts/NotoSansSC-Bold.ttf");
            if (ui.uiFont == null)
                throw new InvalidOperationException("Competition UI font is missing.");
            ConfigureLocalization(root);
            obstacles.trackedTransform = pelvis;
            obstacles.selfCollisionRoot = root.transform;
            rgbd.sensorMount = FindNamedTransform(
                agent.transform,
                "rgbd_head_front",
                "rgbd_head_front_link");
            rgbd.metricDepthShader = AssetDatabase.LoadAssetAtPath<Shader>(
                "Assets/SceneEnvironment/Shaders/AimdkMetricDepth.shader");
            rgbd.opticalForward = Vector3.up;
            rgbd.opticalUp = Vector3.left;
            rgbd.publisherQueueSize = 2;
            if (rgbd.metricDepthShader == null)
                throw new InvalidOperationException("AimDK metric depth shader is missing.");
            clock.enableNumericHotkeys = false;
            runtime.deliveryCenter = FindDeliveryPlane();

            foreach (OmniHandGripperController gripper in
                UnityEngine.Object.FindObjectsOfType<OmniHandGripperController>(true))
                gripper.enableManualTest = false;

            EditorUtility.SetDirty(root);
            EditorUtility.SetDirty(agent);
            EditorSceneManager.MarkSceneDirty(root.scene);
            if (!EditorSceneManager.SaveScene(root.scene))
                throw new InvalidOperationException("Could not save the competition scene.");
            Debug.Log("Installed solver-free ElderCare competition runtime.");
        }

        static void RemoveMasslessHeadFrameBodies(GameObject root)
        {
            string source = Path.GetFullPath(Path.Combine(Application.dataPath,
                "../../example/ros2_ws/src/x2_grasp/urdf/x2_ultra_plus_omnipicker_omnipicker.urdf"));
            XDocument description = XDocument.Load(source);
            int removed = 0;
            foreach (string name in new[]
            {
                "imu_in_head_link", "rgbd_head_front", "stereo_head_front", "rgb_head_rear", "rgb_head_center"
            })
            {
                XElement link = description.Root.Elements("link").Single(element => (string)element.Attribute("name") == name);
                XElement joint = description.Root.Elements("joint").Single(element =>
                    (string)element.Element("child")?.Attribute("link") == name);
                if (link.Element("inertial") != null || (string)joint.Attribute("type") != "fixed")
                    throw new InvalidOperationException("Head frame is no longer massless/fixed in the robot URDF: " + name);
                Transform frame = FindNamedTransform(root.transform, name);
                ArticulationBody body = frame.GetComponent<ArticulationBody>();
                if (body == null) continue;
                if (body.jointType != ArticulationJointType.FixedJoint)
                    throw new InvalidOperationException("Refusing to remove an actuated head frame: " + name);
                // The importer assigned a 1 kg default to each empty sensor
                // link. Keep the TF/camera transforms; the head inertial already
                // accounts for the physical assembly.
                var fixedJoint = frame.GetComponent<Unity.Robotics.UrdfImporter.UrdfJointFixed>();
                var inertia = frame.GetComponent<Unity.Robotics.UrdfImporter.UrdfInertial>();
                if (fixedJoint != null) UnityEngine.Object.DestroyImmediate(fixedJoint);
                if (inertia != null) UnityEngine.Object.DestroyImmediate(inertia);
                UnityEngine.Object.DestroyImmediate(body);
                removed++;
            }
            Debug.Log($"AimDK head setup: removed {removed} artificial masses from URDF sensor frames.");
        }

        public static void ValidateCompetitionRuntime()
        {
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            foreach (GameObject root in scene.GetRootGameObjects())
            {
                foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
                {
                    if (GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(child.gameObject) != 0)
                        throw new InvalidOperationException("Missing script in competition scene: " +
                            GetHierarchyPath(child));
                }
            }
            RequireSingle<CompetitionRuntimeController>();
            RequireSingle<AimdkArmHandController>();
            RequireSingle<AimdkMotionController>();
            RequireSingle<AimdkAudioController>();
            RequireSingle<AimdkScreenController>();
            RequireSingle<AimdkMapServer>();
            AimdkLocalizationPublisher localization = RequireSingle<AimdkLocalizationPublisher>();
            if (localization.trackedTransform == null || localization.trackedTransform.name != "torso_link" ||
                localization.frameId != "map" || localization.childFrameId != "torso_link" ||
                localization.publishFrequency != 10f)
                throw new InvalidOperationException("AIMDK localization is not configured for map/torso_link at 10 Hz.");
            new SimulationRobotFrames(localization.transform);
            ValidateBaseLinkJoint();
            new StoredMapCatalog(Path.Combine(Application.streamingAssetsPath, "AimdkMaps"));
            FaceEmojiDisplay face = RequireSingle<FaceEmojiDisplay>();
            if (face.head == null || face.displayShader == null)
                throw new InvalidOperationException("AimDK expression display is not configured.");
            CompetitionUiController ui = RequireSingle<CompetitionUiController>();
            if (ui.uiFont == null)
                throw new InvalidOperationException("Competition UI font is not configured.");
            X02LocomotionAgent agent = RequireSingle<X02LocomotionAgent>();
            if (!agent.competitionMode || agent.fixbody || agent.stableVisualGait ||
                agent.keyboard || agent.train)
                throw new InvalidOperationException("X02 agent is not configured for competition execution.");
            BehaviorParameters behavior = agent.GetComponent<BehaviorParameters>();
            DecisionRequester requester = agent.GetComponent<DecisionRequester>();
            if (behavior == null || behavior.Model == null || requester == null ||
                requester.DecisionPeriod != 1 || agent.addNoise)
                throw new InvalidOperationException("X02 gait inference is not fully configured.");
            Ros2VelocityCommandSubscriber velocity = RequireSingle<Ros2VelocityCommandSubscriber>();
            if (velocity.kinematicBaseExecution || velocity.locomotionAgent != agent)
                throw new InvalidOperationException("ROS velocity is not configured for X02 gait execution.");
            AimdkRgbdCameraPublisher rgbd = RequireSingle<AimdkRgbdCameraPublisher>();
            if (rgbd.sensorMount == null || rgbd.metricDepthShader == null ||
                rgbd.frameId != "rgbd_head_front")
                throw new InvalidOperationException("AimDK RGB-D camera is not fully configured.");
            CompetitionRuntimeController runtime = RequireSingle<CompetitionRuntimeController>();
            if (runtime.deliveryCenter == null)
                throw new InvalidOperationException("Competition delivery plane is not configured.");
            Debug.Log("Validated solver-free ElderCare competition runtime.");
        }

        public static void InstallAimdkAudioRuntime()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            CompetitionRuntimeController runtime = RequireSingle<CompetitionRuntimeController>();
            GetOrAdd<AimdkAudioController>(runtime.gameObject);
            GetOrAdd<AimdkMicrophoneCapture>(runtime.gameObject);
            EditorSceneManager.MarkSceneDirty(runtime.gameObject.scene);
            if (!EditorSceneManager.SaveScene(runtime.gameObject.scene))
                throw new InvalidOperationException("Could not save AimDK audio runtime.");
            Debug.Log("Installed Unity AimDK local audio runtime.");
        }

        public static void PrepareAimdkAudioRuntime()
        {
            CompetitionMessageGenerator.GenerateAimdkAudioMessages();
            InstallAimdkAudioRuntime();
        }

        public static void InstallAimdkScreenRuntime()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            CompetitionRuntimeController runtime = RequireSingle<CompetitionRuntimeController>();
            ConfigureScreen(runtime.gameObject);
            EditorSceneManager.MarkSceneDirty(runtime.gameObject.scene);
            if (!EditorSceneManager.SaveScene(runtime.gameObject.scene))
                throw new InvalidOperationException("Could not save AimDK expression runtime.");
            Debug.Log("Installed Unity AimDK expression runtime.");
        }

        public static void InstallAimdkMapRuntime()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            CompetitionRuntimeController runtime = RequireSingle<CompetitionRuntimeController>();
            GetOrAdd<AimdkMapServer>(runtime.gameObject);
            EditorSceneManager.MarkSceneDirty(runtime.gameObject.scene);
            if (!EditorSceneManager.SaveScene(runtime.gameObject.scene))
                throw new InvalidOperationException("Could not save AimDK map runtime.");
            Debug.Log("Installed standalone Unity AimDK stored map service.");
        }

        public static void InstallAimdkLocalizationRuntime()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            CompetitionRuntimeController runtime = RequireSingle<CompetitionRuntimeController>();
            ConfigureLocalization(runtime.gameObject);
            EditorSceneManager.MarkSceneDirty(runtime.gameObject.scene);
            if (!EditorSceneManager.SaveScene(runtime.gameObject.scene))
                throw new InvalidOperationException("Could not save AimDK localization runtime.");
        }

        static void ConfigureLocalization(GameObject root)
        {
            GetOrAdd<AimdkMapServer>(root);
            AimdkLocalizationPublisher localization = GetOrAdd<AimdkLocalizationPublisher>(root);
            localization.topicName = "/slam/lidar_odom";
            localization.frameId = "map";
            localization.childFrameId = "torso_link";
            localization.publishFrequency = 10f;
            localization.trackedTransform = FindNamedTransform(root.transform, "torso_link");
            UnityPhysicsObstaclePublisher obstacles = root.GetComponent<UnityPhysicsObstaclePublisher>();
            if (obstacles != null)
            {
                obstacles.frameId = "x2_measured/pelvis";
                EditorUtility.SetDirty(obstacles);
            }
            EditorUtility.SetDirty(localization);
        }

        static void ValidateBaseLinkJoint()
        {
            string source = Path.GetFullPath(Path.Combine(Application.dataPath,
                "../../example/ros2_ws/src/x2_grasp/urdf/x2_ultra_plus_omnipicker_omnipicker.urdf"));
            XElement joint = XDocument.Load(source).Root.Elements("joint").Single(
                element => (string)element.Attribute("name") == "base_link_joint");
            bool Zero(string text) => text != null && text.Split(
                new[] { ' ', '\t', '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries).Length == 3 &&
                text.Split(new[] { ' ', '\t', '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries).All(
                    value => double.TryParse(value, System.Globalization.NumberStyles.Float,
                        System.Globalization.CultureInfo.InvariantCulture, out double number) && number == 0);
            if ((string)joint.Attribute("type") != "fixed" ||
                (string)joint.Element("parent")?.Attribute("link") != "base_link" ||
                (string)joint.Element("child")?.Attribute("link") != "pelvis" ||
                !Zero((string)joint.Element("origin")?.Attribute("xyz")) ||
                !Zero((string)joint.Element("origin")?.Attribute("rpy")))
                throw new InvalidOperationException("base_link_joint changed; update the Unity base reference before building.");
        }

        static void ConfigureScreen(GameObject root)
        {
            FaceEmojiDisplay display = GetOrAdd<FaceEmojiDisplay>(root);
            display.head = FindNamedTransform(root.transform, "head_pitch_link");
            display.displayShader = AssetDatabase.LoadAssetAtPath<Shader>(
                "Assets/SceneEnvironment/Shaders/AimdkFace.shader");
            if (display.displayShader == null)
                throw new InvalidOperationException("AimDK expression shader is missing.");
            GetOrAdd<AimdkScreenController>(root);
            EditorUtility.SetDirty(display);
        }

        public static void LogDeliveryPlane()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            Transform plane = FindDeliveryPlane();
            Collider collider = plane.GetComponentInChildren<Collider>(true);
            Vector3 center = collider != null ? collider.bounds.center : plane.position;
            string bounds = collider != null
                ? $"type={collider.GetType().Name}, center={collider.bounds.center}, " +
                  $"size={collider.bounds.size}, min={collider.bounds.min}, max={collider.bounds.max}"
                : "no collider";
            Debug.Log($"Competition delivery plane: path={GetHierarchyPath(plane)}, " +
                $"position={plane.position}, rotation={plane.rotation.eulerAngles}, " +
                $"scale={plane.lossyScale}, center={center}, {bounds}");
        }

        public static void LogRobotMaterials()
        {
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            X02LocomotionAgent agent = UnityEngine.Object.FindObjectOfType<X02LocomotionAgent>(true);
            if (agent == null)
                throw new InvalidOperationException("Competition scene has no X02LocomotionAgent.");
            foreach (Renderer renderer in agent.GetComponentsInChildren<Renderer>(true))
            {
                string[] materials = Array.ConvertAll(renderer.sharedMaterials, material =>
                {
                    if (material == null)
                        return "null";
                    string property = material.HasProperty("_BaseColor")
                        ? "_BaseColor" : material.HasProperty("_Color") ? "_Color" : null;
                    Color color = property != null ? material.GetColor(property) : Color.clear;
                    return $"{material.name}:{color}";
                });
                Debug.Log($"RobotRenderer path={GetHierarchyPath(renderer.transform)}, " +
                    $"materials=[{string.Join(" | ", materials)}]");
            }
        }

        static string GetHierarchyPath(Transform value)
        {
            string path = value.name;
            while (value.parent != null)
            {
                value = value.parent;
                path = value.name + "/" + path;
            }
            return path;
        }

        static T GetOrAdd<T>(GameObject root) where T : Component
        {
            T component = root.GetComponent<T>();
            return component != null ? component : root.AddComponent<T>();
        }

        static T RequireSingle<T>() where T : Component
        {
            T[] components = UnityEngine.Object.FindObjectsOfType<T>(true);
            if (components.Length != 1)
                throw new InvalidOperationException(
                    $"Expected one {typeof(T).Name}, found {components.Length}.");
            return components[0];
        }

        static Transform FindPelvis(Transform root)
        {
            foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
            {
                if (child.name == "pelvis")
                    return child;
            }
            throw new InvalidOperationException("X02 hierarchy has no pelvis transform.");
        }

        static Transform FindNamedTransform(Transform root, params string[] names)
        {
            foreach (string name in names)
            {
                foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
                {
                    if (child.name == name)
                        return child;
                }
            }
            throw new InvalidOperationException(
                $"X02 hierarchy has none of: {string.Join(", ", names)}.");
        }

        static Transform FindDeliveryPlane()
        {
            foreach (Transform candidate in UnityEngine.Object.FindObjectsOfType<Transform>(true))
            {
                if (candidate.name.IndexOf("plane", StringComparison.OrdinalIgnoreCase) < 0)
                    continue;
                for (Transform ancestor = candidate.parent; ancestor != null; ancestor = ancestor.parent)
                {
                    if (ancestor.name.IndexOf("santa", StringComparison.OrdinalIgnoreCase) >= 0)
                        return candidate;
                }
            }
            throw new InvalidOperationException("Could not find the Santa delivery plane.");
        }
    }
}
