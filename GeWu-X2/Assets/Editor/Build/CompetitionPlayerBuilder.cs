using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace NavigationSimulation
{
    public static class CompetitionPlayerBuilder
    {
        const string ScenePath = "Assets/Scenes/ElderCareSimulation.unity";
        const string StartupScenePath = "Assets/Scenes/SimulationStartup.unity";
        const string IconPath = "Assets/Resources/OperatorUi/GongxunAppIcon.png";

        public static void BuildLinux()
        {
            Build(BuildTarget.StandaloneLinux64, "../build/Linux/X02ElderCareSimulator");
        }

        public static void BuildWindows()
        {
            Build(BuildTarget.StandaloneWindows64, "../build/Windows/X02ElderCareSimulator.exe");
        }

        static void Build(BuildTarget target, string fallbackPath)
        {
            CompetitionSceneInstaller.ValidateCompetitionRuntime();
            PlayerSettings.productName = "灵犀X2护理任务仿真";
            ConfigureApplicationIcon();
            PrepareStartupScene();
            PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
            PlayerSettings.resizableWindow = true;
            PlayerSettings.defaultScreenWidth = DesktopWindow.DefaultWidth;
            PlayerSettings.defaultScreenHeight = DesktopWindow.DefaultHeight;
            string outputPath = ReadArgument("--competition-build-path", fallbackPath);
            outputPath = Path.GetFullPath(Path.Combine(
                Directory.GetParent(Application.dataPath).FullName, outputPath));
            if (Path.GetFileName(outputPath) != Path.GetFileName(fallbackPath))
                throw new ArgumentException(
                    $"Portable builds require the filename {Path.GetFileName(fallbackPath)}; " +
                    "--competition-build-path may change its directory.");
            string directory = Path.GetDirectoryName(outputPath);
            if (!string.IsNullOrEmpty(directory))
                Directory.CreateDirectory(directory);

            BuildPlayerOptions options = new BuildPlayerOptions
            {
                scenes = new[] { StartupScenePath, ScenePath },
                locationPathName = outputPath,
                target = target,
                options = Array.IndexOf(Environment.GetCommandLineArgs(), "--incremental-build") >= 0
                    ? BuildOptions.None : BuildOptions.CleanBuildCache
            };
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--development-build") >= 0)
                options.options |= BuildOptions.Development;
            BuildReport report = BuildPipeline.BuildPlayer(options);
            if (report.summary.result != BuildResult.Succeeded)
                throw new InvalidOperationException(
                    $"{target} Player build failed: {report.summary.result}, " +
                    $"errors={report.summary.totalErrors}.");
            string launcher = target == BuildTarget.StandaloneWindows64
                ? "run-simulator.cmd" : "run-simulator.sh";
            string projectDirectory = Directory.GetParent(Application.dataPath).FullName;
            File.Copy(Path.Combine(projectDirectory, "Tools", "Distribution", launcher),
                Path.Combine(directory, launcher), true);
            File.Copy(Path.Combine(projectDirectory, "Tools", "Distribution", "README-portable.txt"),
                Path.Combine(directory, "README-portable.txt"), true);
            Debug.Log($"Built {target} competition Player at {outputPath}.");
        }

        static void ConfigureApplicationIcon()
        {
            Texture2D icon = AssetDatabase.LoadAssetAtPath<Texture2D>(IconPath);
            if (icon == null)
                throw new InvalidOperationException($"Application icon is missing: {IconPath}");

            foreach (NamedBuildTarget target in new[]
                { NamedBuildTarget.Unknown, NamedBuildTarget.Standalone })
            {
                int[] sizes = PlayerSettings.GetIconSizes(target, IconKind.Any);
                Texture2D[] icons = new Texture2D[sizes.Length];
                for (int i = 0; i < icons.Length; i++)
                    icons[i] = icon;
                PlayerSettings.SetIcons(target, icons, IconKind.Any);
            }
            AssetDatabase.SaveAssets();
        }

        static void PrepareStartupScene()
        {
            if (!File.Exists(StartupScenePath))
            {
                var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
                new GameObject("SimulationStartup", typeof(RectTransform), typeof(SimulationStartupScreen));
                Camera camera = new GameObject("StartupCamera", typeof(Camera)).GetComponent<Camera>();
                camera.clearFlags = CameraClearFlags.SolidColor;
                camera.backgroundColor = new Color32(241, 248, 255, 255);
                camera.cullingMask = 0;
                if (!EditorSceneManager.SaveScene(scene, StartupScenePath))
                    throw new InvalidOperationException("Could not save the startup scene.");
                EditorSceneManager.OpenScene(ScenePath);
            }
            EditorBuildSettings.scenes = new[]
            {
                new EditorBuildSettingsScene(StartupScenePath, true),
                new EditorBuildSettingsScene(ScenePath, true)
            };
        }

        static string ReadArgument(string name, string fallback)
        {
            string[] arguments = Environment.GetCommandLineArgs();
            for (int i = 0; i + 1 < arguments.Length; i++)
            {
                if (arguments[i] == name && !string.IsNullOrWhiteSpace(arguments[i + 1]))
                    return arguments[i + 1];
            }
            return fallback;
        }
    }
}
