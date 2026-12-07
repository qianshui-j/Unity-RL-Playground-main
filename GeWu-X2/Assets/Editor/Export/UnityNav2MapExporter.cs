using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>
    /// Rasterizes scene colliders into a ROS/Nav2 PGM map. ROS map coordinates
    /// match the absolute Unity odometry convention: ROS x = Unity z and
    /// ROS y = -Unity x.
    /// </summary>
    public sealed class UnityNav2MapExporter : EditorWindow
    {
        private const string DefaultScenePath = "Assets/Scenes/ElderCareSimulation.unity";
        private const string DefaultOutputDirectory = "../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/maps/eldercare_static";
        private const string DefaultMapName = "eldercare";
        private const int HitBufferCapacity = 64;
        private const long MaximumCellCount = 64L * 1024L * 1024L;

        [SerializeField] private string outputDirectory = DefaultOutputDirectory;
        [SerializeField] private string mapName = DefaultMapName;
        [SerializeField] private float resolution = 0.05f;
        [SerializeField] private float groundHeight;
        [SerializeField] private float obstacleMinHeight = 0.05f;
        [SerializeField] private float obstacleMaxHeight = 2.0f;
        [SerializeField] private float mapPadding = 0.5f;
        [SerializeField] private float bakedSafetyMargin = 0.02f;
        [SerializeField] private LayerMask obstacleLayers = ~0;
        [SerializeField] private Transform excludedRobotRoot;
        [SerializeField] private bool excludeMovableObstacles = true;
        [SerializeField] private Vector2 unityXBounds = new Vector2(-10f, 10f);
        [SerializeField] private Vector2 unityZBounds = new Vector2(-10f, 10f);
        [SerializeField] private bool boundsReady;

        private Vector2 scrollPosition;

        [MenuItem("Robotics/Navigation 2/Export static Nav2 map")]
        private static void OpenWindow()
        {
            UnityNav2MapExporter window = GetWindow<UnityNav2MapExporter>();
            window.titleContent = new GUIContent("Nav2 Map Exporter");
            window.minSize = new Vector2(460f, 560f);
            window.TryDetectRobot();
        }

        private void OnGUI()
        {
            scrollPosition = EditorGUILayout.BeginScrollView(scrollPosition);
            EditorGUILayout.LabelField("Unity Scene → Nav2 Static Map", EditorStyles.boldLabel);
            EditorGUILayout.HelpBox(
                "The exporter samples enabled scene colliders in a horizontal "
                + "height band. The generated map uses the same absolute world "
                + "frame as /slam/lidar_odom, so map→odom is identity.",
                MessageType.Info);

            outputDirectory = EditorGUILayout.TextField(
                new GUIContent("Output directory", "Relative to the Unity project root."),
                outputDirectory);
            mapName = EditorGUILayout.TextField("Map name", mapName);
            resolution = EditorGUILayout.FloatField("Resolution (m/cell)", resolution);
            groundHeight = EditorGUILayout.FloatField("Ground Y", groundHeight);
            obstacleMinHeight = EditorGUILayout.FloatField(
                "Obstacle min above ground", obstacleMinHeight);
            obstacleMaxHeight = EditorGUILayout.FloatField(
                "Obstacle max above ground", obstacleMaxHeight);
            mapPadding = EditorGUILayout.FloatField("Map padding (m)", mapPadding);
            bakedSafetyMargin = EditorGUILayout.FloatField(
                new GUIContent(
                    "Raster safety margin (m)",
                    "Small conservative expansion. Nav2 still performs runtime inflation."),
                bakedSafetyMargin);
            obstacleLayers = LayerMaskField("Obstacle layers", obstacleLayers);
            excludedRobotRoot = (Transform)EditorGUILayout.ObjectField(
                "Excluded robot root", excludedRobotRoot, typeof(Transform), true);
            excludeMovableObstacles = EditorGUILayout.Toggle(
                new GUIContent(
                    "Exclude movable obstacles",
                    "Skip colliders owned by MovableObstacleItem so dynamic furniture is perceived live instead of baked."),
                excludeMovableObstacles);

            EditorGUILayout.Space(8f);
            EditorGUILayout.LabelField("World bounds", EditorStyles.boldLabel);
            unityXBounds = EditorGUILayout.Vector2Field("Unity X min/max", unityXBounds);
            unityZBounds = EditorGUILayout.Vector2Field("Unity Z min/max", unityZBounds);

            EditorGUILayout.BeginHorizontal();
            if (GUILayout.Button("Auto-fit scene colliders", GUILayout.Height(30f)))
            {
                AutoFitBounds();
            }
            if (GUILayout.Button("Detect robot", GUILayout.Height(30f)))
            {
                TryDetectRobot();
            }
            EditorGUILayout.EndHorizontal();

            EditorGUILayout.Space(10f);
            using (new EditorGUI.DisabledScope(!boundsReady))
            {
                if (GUILayout.Button("Export PGM + YAML", GUILayout.Height(38f)))
                {
                    ExportFromWindow();
                }
            }

            EditorGUILayout.HelpBox(
                "PGM rows are written top-to-bottom while ROS OccupancyGrid indexes "
                + "from the lower-left. The exporter performs this row flip during "
                + "the Unity X → ROS -Y conversion.",
                MessageType.None);
            EditorGUILayout.EndScrollView();
        }

        private void OnEnable()
        {
            TryDetectRobot();
        }

        private void TryDetectRobot()
        {
            if (excludedRobotRoot != null)
            {
                return;
            }

            Transform robotRoot = FindRobotRoot();
            if (robotRoot != null)
            {
                excludedRobotRoot = robotRoot;
            }
        }

        private void AutoFitBounds()
        {
            TryDetectRobot();
            MovableObstacleItem[] movableObstacles = CollectMovableObstacles(excludeMovableObstacles);
            if (!TryCalculateSceneBounds(
                    excludedRobotRoot,
                    movableObstacles,
                    obstacleLayers,
                    groundHeight,
                    obstacleMaxHeight,
                    out Bounds bounds,
                    out int colliderCount))
            {
                EditorUtility.DisplayDialog(
                    "Nav2 map exporter",
                    "No enabled environment colliders were found in the active scene.",
                    "OK");
                boundsReady = false;
                return;
            }

            float padding = Mathf.Max(0f, mapPadding);
            unityXBounds = new Vector2(bounds.min.x - padding, bounds.max.x + padding);
            unityZBounds = new Vector2(bounds.min.z - padding, bounds.max.z + padding);
            boundsReady = true;
            Debug.Log(
                $"Nav2 map bounds fitted to {colliderCount} colliders: "
                + $"Unity X [{unityXBounds.x:F2}, {unityXBounds.y:F2}], "
                + $"Z [{unityZBounds.x:F2}, {unityZBounds.y:F2}]");
        }

        private void ExportFromWindow()
        {
            try
            {
                ValidateSettings();
                ExportMap(new ExportSettings
                {
                    OutputDirectory = ResolveProjectPath(outputDirectory),
                    MapName = mapName.Trim(),
                    Resolution = resolution,
                    GroundHeight = groundHeight,
                    ObstacleMinHeight = obstacleMinHeight,
                    ObstacleMaxHeight = obstacleMaxHeight,
                    BakedSafetyMargin = bakedSafetyMargin,
                    ObstacleLayerMask = obstacleLayers.value,
                    ExcludedRoot = excludedRobotRoot,
                    ExcludeMovableObstacles = excludeMovableObstacles,
                    MinUnityX = unityXBounds.x,
                    MaxUnityX = unityXBounds.y,
                    MinUnityZ = unityZBounds.x,
                    MaxUnityZ = unityZBounds.y,
                });
            }
            catch (OperationCanceledException)
            {
                Debug.LogWarning("Nav2 map export cancelled.");
            }
            catch (Exception exception)
            {
                Debug.LogException(exception);
                EditorUtility.DisplayDialog(
                    "Nav2 map export failed", exception.Message, "OK");
            }
            finally
            {
                EditorUtility.ClearProgressBar();
            }
        }

        private void ValidateSettings()
        {
            if (string.IsNullOrWhiteSpace(mapName))
            {
                throw new InvalidOperationException("Map name cannot be empty.");
            }
            if (resolution < 0.01f || resolution > 1f)
            {
                throw new InvalidOperationException(
                    "Resolution must be between 0.01 and 1.0 metres per cell.");
            }
            if (obstacleMinHeight < 0f || obstacleMaxHeight <= obstacleMinHeight)
            {
                throw new InvalidOperationException(
                    "Obstacle height range must be positive and non-empty.");
            }
            if (unityXBounds.y <= unityXBounds.x || unityZBounds.y <= unityZBounds.x)
            {
                throw new InvalidOperationException("Map bounds are empty or reversed.");
            }
        }

        /// <summary>Headless entry point used by CI and reproducible map generation.</summary>
        public static void ExportElderCareBatch()
        {
            ExportBatch(
                DefaultScenePath,
                DefaultOutputDirectory,
                DefaultMapName,
                0.05f,
                0f,
                0.05f,
                2f,
                0.5f,
                0.02f,
                ~0,
                true);
        }

        /// <summary>
        /// Generic headless exporter for any Unity scene that shares the
        /// Unity-world navigation coordinate convention. Invoke with:
        /// -nav2Scene Assets/Scenes/MyScene.unity
        /// -nav2Output maps/my_scene_static
        /// -nav2MapName my_scene
        /// Optional numeric arguments are -nav2Resolution, -nav2GroundHeight,
        /// -nav2ObstacleMinHeight, -nav2ObstacleMaxHeight, -nav2Padding,
        /// -nav2SafetyMargin, and -nav2LayerMask.
        /// </summary>
        public static void ExportSceneBatch()
        {
            string scenePath = ReadRequiredBatchArgument("-nav2Scene");
            string outputDirectory = ReadRequiredBatchArgument("-nav2Output");
            string mapName = ReadRequiredBatchArgument("-nav2MapName");
            ExportBatch(
                scenePath,
                outputDirectory,
                mapName,
                ReadBatchFloat("-nav2Resolution", 0.05f),
                ReadBatchFloat("-nav2GroundHeight", 0f),
                ReadBatchFloat("-nav2ObstacleMinHeight", 0.05f),
                ReadBatchFloat("-nav2ObstacleMaxHeight", 2f),
                ReadBatchFloat("-nav2Padding", 0.5f),
                ReadBatchFloat("-nav2SafetyMargin", 0.02f),
                ReadBatchInt("-nav2LayerMask", ~0),
                !HasBatchFlag("-nav2IncludeMovableObstacles"));
        }

        private static void ExportBatch(
            string scenePath,
            string outputDirectory,
            string mapName,
            float resolutionValue,
            float groundHeightValue,
            float obstacleMinHeightValue,
            float obstacleMaxHeightValue,
            float padding,
            float safetyMargin,
            int layerMask,
            bool excludeMovable)
        {
            if (string.IsNullOrWhiteSpace(scenePath))
            {
                throw new InvalidOperationException("A Unity scene path is required.");
            }
            if (string.IsNullOrWhiteSpace(outputDirectory))
            {
                throw new InvalidOperationException("An output directory is required.");
            }
            if (string.IsNullOrWhiteSpace(mapName))
            {
                throw new InvalidOperationException("A map name is required.");
            }

            EditorSceneManager.OpenScene(scenePath, OpenSceneMode.Single);
            Physics.SyncTransforms();

            ValidateBatchSettings(
                resolutionValue,
                obstacleMinHeightValue,
                obstacleMaxHeightValue,
                padding);

            Transform robotRoot = FindRobotRoot();
            MovableObstacleItem[] movableObstacles = CollectMovableObstacles(excludeMovable);

            if (!TryCalculateSceneBounds(
                    robotRoot, movableObstacles, layerMask, groundHeightValue, obstacleMaxHeightValue,
                    out Bounds bounds, out int colliderCount))
            {
                throw new InvalidOperationException(
                    $"Scene '{scenePath}' contains no exportable environment colliders.");
            }

            string outputPath = ResolveProjectPath(outputDirectory);
            ExportMap(new ExportSettings
            {
                OutputDirectory = outputPath,
                MapName = mapName.Trim(),
                Resolution = resolutionValue,
                GroundHeight = groundHeightValue,
                ObstacleMinHeight = obstacleMinHeightValue,
                ObstacleMaxHeight = obstacleMaxHeightValue,
                BakedSafetyMargin = safetyMargin,
                ObstacleLayerMask = layerMask,
                ExcludedRoot = robotRoot,
                ExcludeMovableObstacles = excludeMovable,
                MinUnityX = bounds.min.x - padding,
                MaxUnityX = bounds.max.x + padding,
                MinUnityZ = bounds.min.z - padding,
                MaxUnityZ = bounds.max.z + padding,
            });
            Debug.Log(
                $"Batch-exported Nav2 map for '{scenePath}' from {colliderCount} "
                + $"colliders to {outputPath}");
        }

        private static Transform FindRobotRoot()
        {
            AimdkLocalizationPublisher publisher =
                UnityEngine.Object.FindObjectOfType<AimdkLocalizationPublisher>();
            if (publisher != null)
            {
                return publisher.transform.root;
            }

            X02LocomotionAgent agent = UnityEngine.Object.FindObjectOfType<X02LocomotionAgent>();
            return agent != null ? agent.transform.root : null;
        }

        private static void ValidateBatchSettings(
            float resolutionValue,
            float obstacleMinHeightValue,
            float obstacleMaxHeightValue,
            float padding)
        {
            if (resolutionValue < 0.01f || resolutionValue > 1f)
            {
                throw new InvalidOperationException(
                    "-nav2Resolution must be between 0.01 and 1.0 metres per cell.");
            }
            if (obstacleMinHeightValue < 0f
                || obstacleMaxHeightValue <= obstacleMinHeightValue)
            {
                throw new InvalidOperationException(
                    "The obstacle height range must be positive and non-empty.");
            }
            if (padding < 0f)
            {
                throw new InvalidOperationException("-nav2Padding cannot be negative.");
            }
        }

        private static string ReadRequiredBatchArgument(string argumentName)
        {
            string value = ReadBatchArgument(argumentName);
            if (!string.IsNullOrWhiteSpace(value))
            {
                return value;
            }

            throw new InvalidOperationException(
                $"Missing required {argumentName}. For example: "
                + "-nav2Scene Assets/Scenes/MyScene.unity "
                + "-nav2Output maps/my_scene_static -nav2MapName my_scene");
        }

        private static float ReadBatchFloat(string argumentName, float fallback)
        {
            string value = ReadBatchArgument(argumentName);
            if (string.IsNullOrWhiteSpace(value))
            {
                return fallback;
            }
            if (float.TryParse(
                    value,
                    NumberStyles.Float,
                    CultureInfo.InvariantCulture,
                    out float parsed))
            {
                return parsed;
            }

            throw new InvalidOperationException(
                $"{argumentName} must be a floating-point number, got '{value}'.");
        }

        private static int ReadBatchInt(string argumentName, int fallback)
        {
            string value = ReadBatchArgument(argumentName);
            if (string.IsNullOrWhiteSpace(value))
            {
                return fallback;
            }
            if (int.TryParse(
                    value,
                    NumberStyles.Integer,
                    CultureInfo.InvariantCulture,
                    out int parsed))
            {
                return parsed;
            }

            throw new InvalidOperationException(
                $"{argumentName} must be an integer layer mask, got '{value}'.");
        }

        private static string ReadBatchArgument(string argumentName)
        {
            string[] arguments = Environment.GetCommandLineArgs();
            for (int index = 0; index < arguments.Length; index++)
            {
                if (!string.Equals(arguments[index], argumentName, StringComparison.Ordinal))
                {
                    continue;
                }
                if (index + 1 >= arguments.Length
                    || arguments[index + 1].StartsWith("-nav2", StringComparison.Ordinal))
                {
                    throw new InvalidOperationException(
                        $"Missing value after {argumentName}.");
                }
                return arguments[index + 1];
            }
            return null;
        }

        private static bool HasBatchFlag(string flagName)
        {
            string[] arguments = Environment.GetCommandLineArgs();
            for (int index = 0; index < arguments.Length; index++)
            {
                if (string.Equals(arguments[index], flagName, StringComparison.Ordinal))
                {
                    return true;
                }
            }
            return false;
        }

        private static void ExportMap(ExportSettings settings)
        {
            Physics.SyncTransforms();
            MovableObstacleItem[] movableObstacles =
                CollectMovableObstacles(settings.ExcludeMovableObstacles);
            float resolutionValue = settings.Resolution;
            float minUnityX = Mathf.Floor(settings.MinUnityX / resolutionValue)
                * resolutionValue;
            float maxUnityX = Mathf.Ceil(settings.MaxUnityX / resolutionValue)
                * resolutionValue;
            float minUnityZ = Mathf.Floor(settings.MinUnityZ / resolutionValue)
                * resolutionValue;
            float maxUnityZ = Mathf.Ceil(settings.MaxUnityZ / resolutionValue)
                * resolutionValue;
            int width = Mathf.CeilToInt((maxUnityZ - minUnityZ) / resolutionValue);
            int height = Mathf.CeilToInt((maxUnityX - minUnityX) / resolutionValue);
            long cellCount = (long)width * height;
            if (width <= 0 || height <= 0 || cellCount > MaximumCellCount)
            {
                throw new InvalidOperationException(
                    $"Invalid map size {width}x{height} ({cellCount} cells). "
                    + $"The limit is {MaximumCellCount} cells.");
            }

            byte[] pixels = new byte[cellCount];
            Collider[] hitBuffer = new Collider[HitBufferCapacity];
            float minY = settings.GroundHeight + settings.ObstacleMinHeight;
            float maxY = settings.GroundHeight + settings.ObstacleMaxHeight;
            Vector3 halfExtents = new Vector3(
                resolutionValue * 0.5f + Mathf.Max(0f, settings.BakedSafetyMargin),
                (maxY - minY) * 0.5f,
                resolutionValue * 0.5f + Mathf.Max(0f, settings.BakedSafetyMargin));
            float centerY = (minY + maxY) * 0.5f;

            for (int imageRow = 0; imageRow < height; imageRow++)
            {
                if (!Application.isBatchMode && imageRow % 8 == 0
                    && EditorUtility.DisplayCancelableProgressBar(
                        "Exporting Nav2 map",
                        $"Rasterizing row {imageRow + 1}/{height}",
                        (float)imageRow / height))
                {
                    throw new OperationCanceledException();
                }

                // PGM row 0 is the top of the ROS map. With ROS y=-Unity x,
                // increasing image rows naturally samples increasing Unity x.
                float unityX = minUnityX + (imageRow + 0.5f) * resolutionValue;
                int rowOffset = imageRow * width;
                for (int column = 0; column < width; column++)
                {
                    float unityZ = minUnityZ + (column + 0.5f) * resolutionValue;
                    Vector3 center = new Vector3(unityX, centerY, unityZ);
                    int hitCount = Physics.OverlapBoxNonAlloc(
                        center,
                        halfExtents,
                        hitBuffer,
                        Quaternion.identity,
                        settings.ObstacleLayerMask,
                        QueryTriggerInteraction.Ignore);

                    bool occupied;
                    if (hitCount < hitBuffer.Length)
                    {
                        occupied = ContainsObstacle(
                            hitBuffer,
                            hitCount,
                            settings.ExcludedRoot,
                            movableObstacles,
                            minY,
                            maxY);
                    }
                    else
                    {
                        Collider[] allHits = Physics.OverlapBox(
                            center,
                            halfExtents,
                            Quaternion.identity,
                            settings.ObstacleLayerMask,
                            QueryTriggerInteraction.Ignore);
                        occupied = ContainsObstacle(
                            allHits,
                            allHits.Length,
                            settings.ExcludedRoot,
                            movableObstacles,
                            minY,
                            maxY);
                    }

                    pixels[rowOffset + column] = occupied ? (byte)0 : (byte)254;
                }
            }

            Directory.CreateDirectory(settings.OutputDirectory);
            string pgmPath = Path.Combine(
                settings.OutputDirectory, settings.MapName + ".pgm");
            string yamlPath = Path.Combine(
                settings.OutputDirectory, settings.MapName + ".yaml");
            string manifestPath = Path.Combine(
                settings.OutputDirectory, settings.MapName + ".unity.json");

            WritePgm(pgmPath, width, height, pixels);
            // ROS x=Unity z; ROS y=-Unity x. YAML origin is lower-left.
            double originRosX = minUnityZ;
            double originRosY = -maxUnityX;
            WriteYaml(
                yamlPath,
                Path.GetFileName(pgmPath),
                resolutionValue,
                originRosX,
                originRosY);

            bool robotPoseFound = TryGetRobotWorldPosition(
                settings.ExcludedRoot, out Vector3 robotUnityPosition);
            int robotImageColumn = -1;
            int robotImageRow = -1;
            bool robotCellFree = false;
            if (robotPoseFound)
            {
                robotImageColumn = Mathf.FloorToInt(
                    (robotUnityPosition.z - minUnityZ) / resolutionValue);
                robotImageRow = Mathf.FloorToInt(
                    (robotUnityPosition.x - minUnityX) / resolutionValue);
                bool robotCellInBounds = robotImageColumn >= 0
                    && robotImageColumn < width
                    && robotImageRow >= 0
                    && robotImageRow < height;
                robotCellFree = robotCellInBounds
                    && pixels[robotImageRow * width + robotImageColumn] == 254;
                if (!robotCellFree)
                {
                    throw new InvalidOperationException(
                        "The exported robot start pose is outside the map or occupied. "
                        + "Check the robot exclusion root and map bounds.");
                }
            }

            MapManifest manifest = new MapManifest
            {
                scene = EditorSceneManager.GetActiveScene().path,
                coordinateConvention = "ros_x=unity_z, ros_y=-unity_x, map_to_odom=identity",
                width = width,
                height = height,
                resolution = resolutionValue,
                unityXMin = minUnityX,
                unityXMax = maxUnityX,
                unityZMin = minUnityZ,
                unityZMax = maxUnityZ,
                groundHeight = settings.GroundHeight,
                obstacleMinHeight = settings.ObstacleMinHeight,
                obstacleMaxHeight = settings.ObstacleMaxHeight,
                originRosX = originRosX,
                originRosY = originRosY,
                robotPoseFound = robotPoseFound,
                robotUnityX = robotUnityPosition.x,
                robotUnityY = robotUnityPosition.y,
                robotUnityZ = robotUnityPosition.z,
                robotRosX = robotUnityPosition.z,
                robotRosY = -robotUnityPosition.x,
                robotImageColumn = robotImageColumn,
                robotImageRow = robotImageRow,
                robotCellFree = robotCellFree,
            };
            File.WriteAllText(
                manifestPath,
                JsonUtility.ToJson(manifest, true) + Environment.NewLine,
                new UTF8Encoding(false));

            Debug.Log(
                $"Exported Nav2 map {width}x{height} at {resolutionValue:F3} m/cell: "
                + yamlPath);
            if (!Application.isBatchMode)
            {
                EditorUtility.RevealInFinder(yamlPath);
            }
        }

        private static bool TryGetRobotWorldPosition(
            Transform excludedRoot,
            out Vector3 robotWorldPosition)
        {
            AimdkLocalizationPublisher publisher =
                UnityEngine.Object.FindObjectOfType<AimdkLocalizationPublisher>();
            if (publisher != null)
            {
                Transform tracked = publisher.trackedTransform;
                if (tracked == null)
                {
                    foreach (Transform child in publisher.GetComponentsInChildren<Transform>(true))
                    {
                        if (child.name == "pelvis")
                        {
                            tracked = child;
                            break;
                        }
                    }
                }

                robotWorldPosition = tracked != null
                    ? tracked.position
                    : publisher.transform.position;
                return true;
            }

            if (excludedRoot != null)
            {
                Transform pelvis = excludedRoot.Find("pelvis");
                robotWorldPosition = pelvis != null
                    ? pelvis.position
                    : excludedRoot.position;
                return true;
            }

            robotWorldPosition = default;
            return false;
        }

        private static bool ContainsObstacle(
            Collider[] colliders,
            int count,
            Transform excludedRoot,
            MovableObstacleItem[] movableObstacles,
            float minY,
            float maxY)
        {
            for (int index = 0; index < count; index++)
            {
                Collider candidate = colliders[index];
                if (IsObstacle(candidate, excludedRoot, movableObstacles, minY, maxY))
                {
                    return true;
                }
            }
            return false;
        }

        private static bool IsObstacle(
            Collider candidate,
            Transform excludedRoot,
            MovableObstacleItem[] movableObstacles,
            float minY,
            float maxY)
        {
            if (candidate == null || !candidate.enabled
                || !candidate.gameObject.activeInHierarchy || candidate.isTrigger)
            {
                return false;
            }
            if (excludedRoot != null && candidate.transform.IsChildOf(excludedRoot))
            {
                return false;
            }
            if (candidate.GetComponentInParent<ElderCareTargetItem>() != null)
            {
                return false;
            }
            if (IsOwnedByMovableObstacle(candidate, movableObstacles))
            {
                return false;
            }

            Bounds bounds = candidate.bounds;
            // Strict comparisons keep a floor ending at ground Y out of the
            // obstacle slice even when the physics query touches its boundary.
            return bounds.max.y > minY + 1.0e-4f
                && bounds.min.y < maxY - 1.0e-4f;
        }

        private static MovableObstacleItem[] CollectMovableObstacles(bool excludeMovable)
        {
            return excludeMovable
                ? UnityEngine.Object.FindObjectsOfType<MovableObstacleItem>(true)
                : Array.Empty<MovableObstacleItem>();
        }

        private static bool IsOwnedByMovableObstacle(
            Collider candidate,
            MovableObstacleItem[] movableObstacles)
        {
            if (movableObstacles == null || movableObstacles.Length == 0 || candidate == null)
            {
                return false;
            }
            if (candidate.GetComponentInParent<MovableObstacleItem>() != null)
            {
                return true;
            }
            Transform candidateTransform = candidate.transform;
            for (int index = 0; index < movableObstacles.Length; index++)
            {
                MovableObstacleItem obstacle = movableObstacles[index];
                if (obstacle != null && obstacle.OwnsTransform(candidateTransform))
                {
                    return true;
                }
            }
            return false;
        }

        private static bool TryCalculateSceneBounds(
            Transform excludedRoot,
            MovableObstacleItem[] movableObstacles,
            int layerMask,
            float groundY,
            float obstacleMaxHeightValue,
            out Bounds combinedBounds,
            out int colliderCount)
        {
            combinedBounds = default;
            colliderCount = 0;
            bool initialized = false;
            float maximumRelevantY = groundY + Mathf.Max(0.1f, obstacleMaxHeightValue);
            Collider[] colliders = UnityEngine.Object.FindObjectsOfType<Collider>(true);
            foreach (Collider candidate in colliders)
            {
                if (candidate == null || !candidate.enabled
                    || !candidate.gameObject.activeInHierarchy || candidate.isTrigger
                    || !candidate.gameObject.scene.IsValid()
                    || !candidate.gameObject.scene.isLoaded
                    || (layerMask & (1 << candidate.gameObject.layer)) == 0
                    || (excludedRoot != null
                        && candidate.transform.IsChildOf(excludedRoot))
                    || candidate.GetComponentInParent<ElderCareTargetItem>() != null
                    || IsOwnedByMovableObstacle(candidate, movableObstacles))
                {
                    continue;
                }

                Bounds bounds = candidate.bounds;
                if (bounds.min.y > maximumRelevantY || bounds.max.y < groundY - 0.5f)
                {
                    continue;
                }

                if (!initialized)
                {
                    combinedBounds = bounds;
                    initialized = true;
                }
                else
                {
                    combinedBounds.Encapsulate(bounds);
                }
                colliderCount++;
            }
            return initialized;
        }

        private static void WritePgm(
            string path,
            int width,
            int height,
            byte[] pixels)
        {
            byte[] header = Encoding.ASCII.GetBytes(
                $"P5\n# Generated from Unity scene colliders\n{width} {height}\n255\n");
            byte[] output = new byte[header.Length + pixels.Length];
            Buffer.BlockCopy(header, 0, output, 0, header.Length);
            Buffer.BlockCopy(pixels, 0, output, header.Length, pixels.Length);
            File.WriteAllBytes(path, output);
        }

        private static void WriteYaml(
            string path,
            string imageName,
            float resolutionValue,
            double originRosX,
            double originRosY)
        {
            CultureInfo invariant = CultureInfo.InvariantCulture;
            string yaml = string.Join("\n", new[]
            {
                $"image: {imageName}",
                "mode: trinary",
                $"resolution: {resolutionValue.ToString("0.########", invariant)}",
                "origin: ["
                    + originRosX.ToString("0.########", invariant) + ", "
                    + originRosY.ToString("0.########", invariant) + ", 0.0]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.25",
                string.Empty,
            });
            File.WriteAllText(path, yaml, new UTF8Encoding(false));
        }

        private static string ResolveProjectPath(string projectRelativePath)
        {
            string projectRoot = Directory.GetParent(Application.dataPath).FullName;
            return Path.GetFullPath(Path.Combine(projectRoot, projectRelativePath));
        }

        private static LayerMask LayerMaskField(string label, LayerMask selected)
        {
            string[] layerNames = new string[32];
            for (int index = 0; index < layerNames.Length; index++)
            {
                string layerName = LayerMask.LayerToName(index);
                layerNames[index] = string.IsNullOrEmpty(layerName)
                    ? $"Layer {index}"
                    : layerName;
            }
            return EditorGUILayout.MaskField(label, selected.value, layerNames);
        }

        private sealed class ExportSettings
        {
            public string OutputDirectory;
            public string MapName;
            public float Resolution;
            public float GroundHeight;
            public float ObstacleMinHeight;
            public float ObstacleMaxHeight;
            public float BakedSafetyMargin;
            public int ObstacleLayerMask;
            public Transform ExcludedRoot;
            public bool ExcludeMovableObstacles;
            public float MinUnityX;
            public float MaxUnityX;
            public float MinUnityZ;
            public float MaxUnityZ;
        }

        [Serializable]
        private sealed class MapManifest
        {
            public string scene;
            public string coordinateConvention;
            public int width;
            public int height;
            public float resolution;
            public float unityXMin;
            public float unityXMax;
            public float unityZMin;
            public float unityZMax;
            public float groundHeight;
            public float obstacleMinHeight;
            public float obstacleMaxHeight;
            public double originRosX;
            public double originRosY;
            public bool robotPoseFound;
            public float robotUnityX;
            public float robotUnityY;
            public float robotUnityZ;
            public float robotRosX;
            public float robotRosY;
            public int robotImageColumn;
            public int robotImageRow;
            public bool robotCellFree;
        }
    }
}
