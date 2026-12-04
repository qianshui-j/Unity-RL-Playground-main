using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace NavigationSimulation
{
    /// <summary>Builds a separate validation player from the scene's actual OmniPicker subtrees.</summary>
    public static class AimdkGripperBenchBuilder
    {
        const string Folder = "Assets/Tests/Runtime/Fixtures";
        const string ScenePath = Folder + "/AimdkGripperBench.unity";

        public static void CreateScene()
        {
            if (!Application.isBatchMode) throw new InvalidOperationException("Use an isolated batch editor.");
            Scene original = EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity", OpenSceneMode.Single);
            Transform[] bases = { Find("L_omnipicker_base_link"), Find("R_omnipicker_base_link") };
            OmniHandGripperController originalControl =
                UnityEngine.Object.FindFirstObjectByType<OmniHandGripperController>();
            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Additive);
            SceneManager.SetActiveScene(scene);
            var robot = new GameObject("OmniPicker validation articulation");
            robot.SetActive(false);
            robot.transform.position = Vector3.up;
            var anchor = robot.AddComponent<ArticulationBody>();
            anchor.immovable = true;
            anchor.useGravity = false;
            Transform[] copies = new Transform[2];
            Transform[] pads = new Transform[4];
            for (int side = 0; side < 2; side++)
            {
                copies[side] = UnityEngine.Object.Instantiate(bases[side].gameObject, robot.transform, false).transform;
                copies[side].name = bases[side].name;
                copies[side].localPosition = new Vector3(side == 0 ? -.18f : .18f, .3f, 0);
                copies[side].localRotation = Quaternion.Euler(0, 0, 180);
                copies[side].localScale = Vector3.one;
                string prefix = side == 0 ? "L" : "R";
                pads[side * 2] = Descendant(copies[side], prefix + "_hand_narrow3_Link");
                pads[side * 2 + 1] = Descendant(copies[side], prefix + "_hand_wide3_Link");
            }
            var grippers = robot.AddComponent<OmniHandGripperController>();
            grippers.robotRoot = robot.transform;
            grippers.initializeOpenOnStart = false;
            grippers.leftClosure = grippers.rightClosure = 0;
            grippers.omniPickerOpenDegrees = originalControl.omniPickerOpenDegrees;
            grippers.driveStiffness = originalControl.driveStiffness;
            grippers.driveDamping = originalControl.driveDamping;
            grippers.driveForceLimit = originalControl.driveForceLimit;
            var loops = robot.AddComponent<OmniPickerLoopClosureController>();
            loops.robotRoot = robot.transform;
            var controller = robot.AddComponent<AimdkArmHandController>();
            // The bench has no humanoid/gait. Keep the production MC bootstrap
            // from releasing its fixed articulation base; raw hand HAL stays active.
            robot.AddComponent<AimdkMotionController>().enabled = false;
            Type fixtureType = Type.GetType(
                "ElderCare.InterfaceValidation.AimdkGripperPhysicsBench, ElderCare.InterfaceValidation", true);
            Component fixture = robot.AddComponent(fixtureType);
            fixtureType.GetField("handController").SetValue(fixture, controller);
            fixtureType.GetField("gripperBases").SetValue(fixture, copies);
            fixtureType.GetField("padFrames").SetValue(fixture, pads);
            if (!AssetDatabase.IsValidFolder(Folder))
                AssetDatabase.CreateFolder("Assets/Tests/Runtime", "Fixtures");
            Material material = AssetDatabase.LoadAssetAtPath<Material>(Folder + "/BenchObject.mat");
            Shader objectShader = UnityEngine.Rendering.GraphicsSettings.currentRenderPipeline == null
                ? Shader.Find("Standard") : Shader.Find("Universal Render Pipeline/Lit");
            if (material == null)
            {
                material = new Material(objectShader) { color = new Color(.12f, .5f, .85f) };
                AssetDatabase.CreateAsset(material, Folder + "/BenchObject.mat");
            }
            else if (material.shader != objectShader)
            {
                material.shader = objectShader;
                material.color = new Color(.12f, .5f, .85f);
                EditorUtility.SetDirty(material);
            }
            Rigidbody[] objects = new Rigidbody[2], supports = new Rigidbody[2];
            for (int side = 0; side < 2; side++)
            {
                GameObject item = GameObject.CreatePrimitive(PrimitiveType.Cube);
                item.name = side == 0 ? "Left physical test object" : "Right physical test object";
                item.transform.localScale = new Vector3(.035f, .04f, .02f);
                item.GetComponent<Renderer>().sharedMaterial = material;
                objects[side] = item.AddComponent<Rigidbody>();
                objects[side].mass = .05f;
                objects[side].collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
                item.AddComponent(Type.GetType(
                    "ElderCare.InterfaceValidation.PhysicsObjectContactWitness, ElderCare.InterfaceValidation", true));
                item.SetActive(false);
                GameObject support = GameObject.CreatePrimitive(PrimitiveType.Cube);
                support.name = side == 0 ? "Left descending support" : "Right descending support";
                support.transform.localScale = new Vector3(.016f, .015f, .016f);
                supports[side] = support.AddComponent<Rigidbody>();
                supports[side].isKinematic = true;
                support.SetActive(false);
            }
            fixtureType.GetField("objects").SetValue(fixture, objects);
            fixtureType.GetField("supports").SetValue(fixture, supports);
            GameObject floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
            floor.name = "Bench catch floor";
            floor.transform.position = Vector3.zero;
            floor.transform.localScale = new Vector3(2, .02f, 1);
            fixtureType.GetField("catchFloor").SetValue(fixture, floor.transform);
            var camera = new GameObject("Bench camera").AddComponent<Camera>();
            camera.gameObject.AddComponent<AudioListener>();
            camera.tag = "MainCamera";
            camera.transform.position = new Vector3(.52f, 1.55f, -.72f);
            camera.transform.LookAt(new Vector3(0, 1.16f, 0));
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = new Color(.2f, .23f, .27f);
            camera.nearClipPlane = .01f;
            var light = new GameObject("Bench light").AddComponent<Light>();
            light.type = LightType.Directional;
            light.transform.rotation = Quaternion.Euler(45, -30, 0);
            RenderSettings.ambientLight = Color.gray;
            robot.SetActive(true);
            anchor.immovable = true;
            EditorSceneManager.CloseScene(original, true);
            EditorSceneManager.SaveScene(scene, ScenePath);
            AssetDatabase.SaveAssets();
            Debug.Log("AIMDK_GRIPPER_BENCH_SCENE_READY: " + ScenePath);
        }

        public static void BuildWindows() => Build(BuildTarget.StandaloneWindows64,
            "../build/InterfaceBench/Windows/AimdkGripperBench.exe");

        public static void BuildLinux() => Build(BuildTarget.StandaloneLinux64,
            "../build/InterfaceBench/Linux/AimdkGripperBench");

        static void Build(BuildTarget target, string path)
        {
            CreateScene();
            string absolute = Path.GetFullPath(Path.Combine(Application.dataPath, "..", path));
            Directory.CreateDirectory(Path.GetDirectoryName(absolute));
            BuildReport report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { ScenePath }, target = target, locationPathName = absolute,
                options = BuildOptions.None,
                extraScriptingDefines = new[] { "X02_INTERFACE_VALIDATION" }
            });
            if (report.summary.result != BuildResult.Succeeded)
                throw new InvalidOperationException("Physics bench build failed: " + report.summary.result);
            Debug.Log("AIMDK_GRIPPER_BENCH_BUILD_PASS: " + target + "; " + absolute);
        }

        static Transform Find(string name)
        {
            foreach (var transform in UnityEngine.Object.FindObjectsByType<Transform>(
                FindObjectsInactive.Include, FindObjectsSortMode.None))
                if (transform.name == name) return transform;
            throw new InvalidOperationException("Missing source gripper: " + name);
        }

        static Transform Descendant(Transform root, string name)
        {
            foreach (var transform in root.GetComponentsInChildren<Transform>(true))
                if (transform.name == name) return transform;
            throw new InvalidOperationException("Missing source gripper link: " + name);
        }
    }
}
