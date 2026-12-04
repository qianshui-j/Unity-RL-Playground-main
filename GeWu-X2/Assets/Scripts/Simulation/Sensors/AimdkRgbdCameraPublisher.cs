using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Unity.Profiling;
using UnityEngine;
using UnityEngine.Rendering;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Publishes synchronized RGB and metric depth using the AimDK X2 topic contract.</summary>
    public sealed class AimdkRgbdCameraPublisher : MonoBehaviour
    {
        public sealed class Capture
        {
            public byte[] rgb;
            public byte[] depthMillimeters;
            public byte[] jpeg;
            public int validDepthPixels;
            public ushort minimumDepthMillimeters;
            public ushort maximumDepthMillimeters;
        }

        [Header("Sensor Mount")]
        public Transform sensorMount;
        public Shader metricDepthShader;
        public string frameId = "rgbd_head_front";
        [Tooltip("ROS optical Z maps to Unity link-local Y after URDF coordinate conversion.")]
        public Vector3 opticalForward = Vector3.up;
        [Tooltip("Optical image up in the imported RGB-D link frame.")]
        public Vector3 opticalUp = Vector3.left;

        [Header("ROS Topics")]
        public string rgbImageTopic =
            "/aima/hal/sensor/rgbd_head_front/rgb_image";
        public string compressedRgbTopic =
            "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed";
        public string rgbCameraInfoTopic =
            "/aima/hal/sensor/rgbd_head_front/rgb_camera_info";
        public string depthImageTopic =
            "/aima/hal/sensor/rgbd_head_front/depth_image";
        public string depthCameraInfoTopic =
            "/aima/hal/sensor/rgbd_head_front/depth_camera_info";
        public string calibrationObservationsTopic =
            "/eldercare/perception/bootstrap_calibration_observations";
        [Min(1)] public int publisherQueueSize = 2;

        [Header("Capture")]
        [Min(1f)] public float publishFrequency = 10f;
        [Min(1f)] public float robotFrameFrequency = 20f;
        [Min(16)] public int rgbWidth = 640;
        [Min(16)] public int rgbHeight = 360;
        [Min(16)] public int depthWidth = 640;
        [Min(16)] public int depthHeight = 400;
        [Range(1f, 179f)] public float rgbHorizontalFieldOfView = 94f;
        [Range(1f, 179f)] public float rgbVerticalFieldOfView = 68f;
        [Range(1f, 179f)] public float depthHorizontalFieldOfView = 90f;
        [Range(1f, 179f)] public float depthVerticalFieldOfView = 65f;
        [Min(0.01f)] public float minimumRange = 0.1f;
        [Min(0.1f)] public float maximumRange = 10f;
        public LayerMask cullingMask = ~0;
        public Color backgroundColor = new Color(0.05f, 0.07f, 0.09f, 1f);
        public bool publishCompressedRgb = true;
        public bool publishBootstrapObservations = true;
        public bool asynchronousReadback = true;
        public bool parallelEncoding = true;
        public double LastCaptureMainThreadMilliseconds { get; private set; }
        public int PendingCaptureCount => pendingCaptures.Count;
        public long SkippedCaptureCount { get; private set; }
        public bool UsesAsyncReadback => asynchronousReadback && !publishBootstrapObservations &&
            SystemInfo.supportsAsyncGPUReadback;
        private static readonly ProfilerMarker CaptureMarker = new ProfilerMarker("RGBD.Capture");
        private static readonly ProfilerMarker RgbReadbackMarker = new ProfilerMarker("RGBD.ReadbackRGB");
        private static readonly ProfilerMarker DepthReadbackMarker = new ProfilerMarker("RGBD.ReadbackDepth");
        private static readonly ProfilerMarker PublishMarker = new ProfilerMarker("RGBD.Publish");
        private static readonly ProfilerMarker CompleteEncodingMarker = new ProfilerMarker("RGBD.CompleteEncoding");
        private readonly List<PendingCapture> pendingCaptures = new List<PendingCapture>(2);
        private readonly RgbdFrameEncodingJobs[] encoders = new RgbdFrameEncodingJobs[2];
        int captureGeneration;
        sealed class PendingCapture
        {
            public Capture frame = new Capture();
            public RosMessageTypes.BuiltinInterfaces.TimeMsg stamp;
            public RosMessageTypes.Geometry.TransformStampedMsg[] transforms;
            public uint episode;
            public int generation;
            public long localizationGeneration;
            public int remaining = 2;
            public bool failed;
            public RgbdFrameEncodingJobs encoder;
            public float minimumRange;
            public float maximumRange;
            public CaptureSettings settings;
        }

        private readonly struct CaptureSettings
        {
            private readonly int rgbWidth, rgbHeight, depthWidth, depthHeight, jpegQuality;
            private readonly float rgbHorizontal, rgbVertical, depthHorizontal, depthVertical;
            private readonly float minimum, maximum;
            private readonly string frameId;
            private readonly bool compressed, bootstrap, asynchronous, parallel;

            public CaptureSettings(AimdkRgbdCameraPublisher publisher)
            {
                rgbWidth = publisher.rgbWidth;
                rgbHeight = publisher.rgbHeight;
                depthWidth = publisher.depthWidth;
                depthHeight = publisher.depthHeight;
                jpegQuality = publisher.jpegQuality;
                rgbHorizontal = publisher.rgbHorizontalFieldOfView;
                rgbVertical = publisher.rgbVerticalFieldOfView;
                depthHorizontal = publisher.depthHorizontalFieldOfView;
                depthVertical = publisher.depthVerticalFieldOfView;
                minimum = publisher.minimumRange;
                maximum = publisher.maximumRange;
                frameId = publisher.frameId;
                compressed = publisher.publishCompressedRgb;
                bootstrap = publisher.publishBootstrapObservations;
                asynchronous = publisher.asynchronousReadback;
                parallel = publisher.parallelEncoding;
            }

            public bool Matches(AimdkRgbdCameraPublisher publisher) =>
                rgbWidth == publisher.rgbWidth && rgbHeight == publisher.rgbHeight &&
                depthWidth == publisher.depthWidth && depthHeight == publisher.depthHeight &&
                jpegQuality == publisher.jpegQuality && rgbHorizontal == publisher.rgbHorizontalFieldOfView &&
                rgbVertical == publisher.rgbVerticalFieldOfView &&
                depthHorizontal == publisher.depthHorizontalFieldOfView &&
                depthVertical == publisher.depthVerticalFieldOfView &&
                minimum == publisher.minimumRange && maximum == publisher.maximumRange &&
                frameId == publisher.frameId && compressed == publisher.publishCompressedRgb &&
                bootstrap == publisher.publishBootstrapObservations &&
                asynchronous == publisher.asynchronousReadback && parallel == publisher.parallelEncoding;
        }
        [Range(1, 100)] public int jpegQuality = 80;

        private ROSConnection ros;
        private Camera rgbCamera;
        private Camera depthCamera;
        private RenderTexture rgbTarget;
        private RenderTexture depthTarget;
        public Texture RgbPreview => rgbTarget;
        public Texture DepthPreview => depthTarget;
        private bool hasPreviewFrame;
        public bool HasPreviewFrame => hasPreviewFrame && rgbTarget != null && depthTarget != null &&
            rgbTarget.IsCreated() && depthTarget.IsCreated();
        private Texture2D rgbReadback;
        private Texture2D depthReadback;
        private float timeUntilCapture;
        private float timeUntilRobotFrames;
        private SimulationRobotFrames robotFrames;
        private AimdkLocalizationPublisher localization;
        private CompetitionRuntimeController runtime;

        private void Start()
        {
            runtime = GetComponent<CompetitionRuntimeController>();
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--serial-rgbd-encoding") >= 0)
                parallelEncoding = false;
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--rgbd-hd") >= 0)
            {
                rgbWidth = 1280;
                rgbHeight = 720;
            }
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--no-compressed-rgb") >= 0)
                publishCompressedRgb = false;
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--disable-bootstrap") >= 0)
            {
                publishBootstrapObservations = false;
                // This Player shares a ROS-TCP connection with the X2 HAL.
                // At 10 Hz the RGB and depth messages were independently
                // dropped, leaving fewer usable pairs than a 3 Hz source.
                publishFrequency = 3f;
                publisherQueueSize = Mathf.Max(publisherQueueSize, 8);
            }
            EnsureConfigured();
            localization = GetComponent<AimdkLocalizationPublisher>();
            robotFrames = localization != null ? localization.RobotFrames : new SimulationRobotFrames(transform);
            UpdateCameraPoseAndProjection();
            ros = ROSConnection.GetOrCreateInstance();
            int queueSize = Mathf.Max(1, publisherQueueSize);
            ros.RegisterPublisher<ImageMsg>(rgbImageTopic, queueSize);
            ros.RegisterPublisher<CameraInfoMsg>(rgbCameraInfoTopic, queueSize);
            ros.RegisterPublisher<ImageMsg>(depthImageTopic, queueSize);
            ros.RegisterPublisher<CameraInfoMsg>(depthCameraInfoTopic, queueSize);
            if (publishBootstrapObservations)
                ros.RegisterPublisher<StringMsg>(calibrationObservationsTopic, queueSize);
            if (publishCompressedRgb)
                ros.RegisterPublisher<CompressedImageMsg>(compressedRgbTopic, queueSize);
            if (Array.IndexOf(Environment.GetCommandLineArgs(), "--sync-rgbd") >= 0)
                asynchronousReadback = false;
            Debug.Log($"RGB-D readback: {(UsesAsyncReadback ? "asynchronous" : "synchronous")}, " +
                $"encoding={(UsesAsyncReadback && parallelEncoding ? "jobs" : "serial")}, " +
                $"rgb={rgbWidth}x{rgbHeight}, depth={depthWidth}x{depthHeight}, hz={publishFrequency}", this);
            timeUntilCapture = 1f / Mathf.Max(1f, publishFrequency);
            timeUntilRobotFrames = 0f;
        }

        private void Update()
        {
            if (pendingCaptures.Count > 0 && !pendingCaptures[0].settings.Matches(this))
                CancelPendingCaptures();
            PublishCompletedCaptures();
            if (robotFrames != null)
            {
                timeUntilRobotFrames -= Time.deltaTime;
                if (timeUntilRobotFrames <= 0f)
                {
                    var stamp = RosTime.Now();
                    localization?.PublishCapturedTransforms(CaptureTransforms(stamp));
                    timeUntilRobotFrames = Mathf.Max(0f,
                        timeUntilRobotFrames + 1f / Mathf.Max(1f, robotFrameFrequency));
                }
            }
            timeUntilCapture -= Time.deltaTime;
            if (timeUntilCapture > 0f)
                return;
            if (pendingCaptures.Count >= (parallelEncoding ? encoders.Length : 1))
            {
                // Keep bounded ownership and complete pairs; never reuse an in-flight frame's buffers.
                SkippedCaptureCount++;
                timeUntilCapture = 1f / Mathf.Max(1f, publishFrequency);
                return;
            }

            double started = Time.realtimeSinceStartupAsDouble;
            using (CaptureMarker.Auto())
            {
                if (UsesAsyncReadback) CaptureAsync();
                else
                {
                    EnsureConfigured();
                    UpdateCameraPoseAndProjection();
                    var stamp = RosTime.Now();
                    var transforms = CaptureTransforms(stamp);
                    localization?.PublishCapturedTransforms(transforms);
                    Capture frame = CaptureFrame();
                    Publish(frame, stamp, transforms);
                }
            }
            LastCaptureMainThreadMilliseconds = (Time.realtimeSinceStartupAsDouble - started) * 1000.0;
            float period = 1f / Mathf.Max(1f, publishFrequency);
            timeUntilCapture = Mathf.Max(0f, timeUntilCapture + period);
        }

        private void LateUpdate()
        {
            // A completed job can publish in this frame without blocking Update or waiting another frame.
            PublishCompletedCaptures();
        }

        void CaptureAsync()
        {
            EnsureConfigured();
            UpdateCameraPoseAndProjection();
            var stamp = RosTime.Now();
            var pending = new PendingCapture
            {
                stamp = stamp,
                transforms = CaptureTransforms(stamp),
                episode = runtime?.EpisodeId ?? 0,
                generation = captureGeneration,
                localizationGeneration = localization?.Localization.Generation ?? 0,
                minimumRange = minimumRange,
                maximumRange = maximumRange,
                encoder = parallelEncoding ? AcquireEncoder() : null,
                settings = new CaptureSettings(this)
            };
            localization?.PublishCapturedTransforms(pending.transforms);
            pendingCaptures.Add(pending);
            bool rgbSubmitted = false;
            bool depthSubmitted = false;
            try
            {
                rgbCamera.Render();
                AsyncGPUReadback.Request(rgbTarget, 0, TextureFormat.RGBA32, request =>
                {
                    using (RgbReadbackMarker.Auto())
                    {
                        try
                        {
                            if (!IsCurrent(pending)) { pending.failed = true; return; }
                            pending.failed |= request.hasError;
                            if (!request.hasError)
                            {
                                if (pending.encoder != null)
                                    pending.encoder.ScheduleRgb(request.GetData<Color32>());
                                else
                                    pending.frame.rgb = EncodeTopDownRgb(request.GetData<Color32>().ToArray(), rgbWidth, rgbHeight);
                                if (publishCompressedRgb)
                                {
                                    rgbReadback.LoadRawTextureData(request.GetData<byte>());
                                    pending.frame.jpeg = rgbReadback.EncodeToJPG(jpegQuality);
                                }
                            }
                        }
                        catch (Exception error) { pending.failed = true; Debug.LogException(error, this); }
                        finally { pending.remaining--; }
                    }
                });
                rgbSubmitted = true;
                depthCamera.Render();
                AsyncGPUReadback.Request(depthTarget, 0, request =>
                {
                    using (DepthReadbackMarker.Auto())
                    {
                        try
                        {
                            if (!IsCurrent(pending)) { pending.failed = true; return; }
                            pending.failed |= request.hasError;
                            if (!request.hasError)
                            {
                                if (pending.encoder != null)
                                    pending.encoder.ScheduleDepth(request.GetData<float>(), pending.minimumRange, pending.maximumRange);
                                else
                                    pending.frame.depthMillimeters = EncodeTopDownDepth(request.GetData<float>(),
                                        depthWidth, depthHeight, pending.minimumRange, pending.maximumRange,
                                        out pending.frame.validDepthPixels, out pending.frame.minimumDepthMillimeters,
                                        out pending.frame.maximumDepthMillimeters);
                            }
                        }
                        catch (Exception error) { pending.failed = true; Debug.LogException(error, this); }
                        finally { pending.remaining--; }
                    }
                });
                depthSubmitted = true;
            }
            catch (Exception error)
            {
                pending.failed = true;
                // Only submitted requests can call back. Leave those alive until they actually finish.
                if (!rgbSubmitted) pending.remaining--;
                if (!depthSubmitted) pending.remaining--;
                Debug.LogException(error, this);
            }
        }

        private RgbdFrameEncodingJobs AcquireEncoder()
        {
            for (int i = 0; i < encoders.Length; i++)
            {
                if (encoders[i] == null)
                    encoders[i] = new RgbdFrameEncodingJobs(rgbWidth, rgbHeight, depthWidth, depthHeight);
                bool inUse = false;
                foreach (PendingCapture capture in pendingCaptures)
                    inUse |= ReferenceEquals(capture.encoder, encoders[i]);
                if (!inUse)
                {
                    encoders[i].Reset();
                    return encoders[i];
                }
            }
            throw new InvalidOperationException("All RGB-D frame slots are in flight.");
        }

        private bool IsCurrent(PendingCapture pending)
        {
            return this != null && isActiveAndEnabled && pending.generation == captureGeneration
                && pending.settings.Matches(this)
                && pending.episode == (runtime?.EpisodeId ?? 0)
                && pending.localizationGeneration == (localization?.Localization.Generation ?? 0);
        }

        private void PublishCompletedCaptures()
        {
            // Consume in acquisition order even when workers finish the second frame first.
            while (pendingCaptures.Count > 0)
            {
                PendingCapture pending = pendingCaptures[0];
                if (pending.remaining != 0 || (pending.encoder != null && !pending.encoder.IsCompleted))
                    return;
                try
                {
                    if (!IsCurrent(pending)) continue;
                    if (pending.failed)
                    {
                        Debug.LogError("RGB-D capture failed; no image pair published", this);
                        continue;
                    }
                    if (pending.encoder != null)
                    {
                        using (CompleteEncodingMarker.Auto())
                        {
                            Capture encoded = pending.encoder.ReadCompleted();
                            encoded.jpeg = pending.frame.jpeg;
                            pending.frame = encoded;
                        }
                    }
                    hasPreviewFrame = true;
                    Publish(pending.frame, pending.stamp, pending.transforms);
                }
                finally
                {
                    pending.encoder?.Reset();
                    pendingCaptures.RemoveAt(0);
                }
            }
        }

        public Capture CaptureFrame()
        {
            EnsureConfigured();
            UpdateCameraPoseAndProjection();
            rgbCamera.Render();
            depthCamera.Render();

            RenderTexture previous = RenderTexture.active;
            try
            {
                RenderTexture.active = rgbTarget;
                rgbReadback.ReadPixels(
                    new Rect(0f, 0f, rgbWidth, rgbHeight), 0, 0, false);
                rgbReadback.Apply(false, false);

                RenderTexture.active = depthTarget;
                depthReadback.ReadPixels(
                    new Rect(0f, 0f, depthWidth, depthHeight), 0, 0, false);
                depthReadback.Apply(false, false);
            }
            finally
            {
                RenderTexture.active = previous;
            }

            Capture capture = new Capture
            {
                rgb = EncodeTopDownRgb(rgbReadback),
                depthMillimeters = EncodeTopDownDepth(
                    depthReadback,
                    minimumRange,
                    maximumRange,
                    out int validPixels,
                    out ushort minimumDepth,
                    out ushort maximumDepth),
                validDepthPixels = validPixels,
                minimumDepthMillimeters = minimumDepth,
                maximumDepthMillimeters = maximumDepth,
            };
            if (publishCompressedRgb)
                capture.jpeg = rgbReadback.EncodeToJPG(jpegQuality);
            hasPreviewFrame = true;
            return capture;
        }

        private void Publish(
            Capture capture,
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp,
            RosMessageTypes.Geometry.TransformStampedMsg[] transforms = null)
        {
            using (PublishMarker.Auto())
            {
                localization?.PublishCapturedTransforms(transforms ?? CaptureTransforms(stamp));
                HeaderMsg rgbHeader = CreateHeader(stamp);
                HeaderMsg depthHeader = CreateHeader(stamp);
                if (PortableGraspSimulation.Requested) depthHeader.frame_id += "_depth";
                ros.Publish(rgbImageTopic, new ImageMsg(
                    rgbHeader,
                    (uint)rgbHeight,
                    (uint)rgbWidth,
                    "rgb8",
                    0,
                    (uint)(rgbWidth * 3),
                    capture.rgb));
                ros.Publish(rgbCameraInfoTopic, CreateCameraInfo(
                    CreateHeader(stamp),
                    rgbWidth,
                    rgbHeight,
                    rgbHorizontalFieldOfView,
                    rgbVerticalFieldOfView));

                ros.Publish(depthImageTopic, new ImageMsg(
                    depthHeader,
                    (uint)depthHeight,
                    (uint)depthWidth,
                    "16UC1",
                    0,
                    (uint)(depthWidth * 2),
                    capture.depthMillimeters));
                ros.Publish(depthCameraInfoTopic, CreateCameraInfo(
                    depthHeader,
                    depthWidth,
                    depthHeight,
                    depthHorizontalFieldOfView,
                    depthVerticalFieldOfView));

                if (publishCompressedRgb)
                {
                    ros.Publish(
                        compressedRgbTopic,
                        new CompressedImageMsg(CreateHeader(stamp), "jpeg", capture.jpeg));
                }
                if (publishBootstrapObservations)
                    PublishBootstrapCalibrationObservations(stamp);
            }
        }

        RosMessageTypes.Geometry.TransformStampedMsg[] CaptureTransforms(
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            var frames = robotFrames.CaptureBody(stamp);
            var result = new System.Collections.Generic.List<RosMessageTypes.Geometry.TransformStampedMsg>(frames);
            var mapTransform = localization?.CaptureMapTransform(stamp);
            if (mapTransform != null) result.Add(mapTransform);
            return result.ToArray();
        }

        private void PublishBootstrapCalibrationObservations(
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            StoredMap map = localization?.ActiveMap;
            if (map == null) return;
            ElderCareTargetItem[] targets = FindObjectsByType<ElderCareTargetItem>(
                FindObjectsInactive.Include, FindObjectsSortMode.None);
            Array.Sort(targets, (left, right) => string.CompareOrdinal(left.name, right.name));

            Vector3 rightMap = map.WorldVector(depthCamera.transform.right);
            Vector3 downMap = map.WorldVector(-depthCamera.transform.up);
            Vector3 forwardMap = map.WorldVector(depthCamera.transform.forward);
            Vector3 originMap = map.WorldPoint(depthCamera.transform.position);
            StringBuilder json = new StringBuilder(512);
            json.Append("{\"bootstrap_only\":true,\"frame_id\":\"map\",\"camera_frame_id\":\"")
                .Append(EscapeJson(frameId)).Append("\",\"stamp\":[")
                .Append(stamp.sec).Append(',').Append(stamp.nanosec)
                .Append("],\"camera_origin_map\":");
            AppendVector(json, originMap);
            json.Append(",\"camera_basis_map\":[");
            AppendVector(json, rightMap);
            json.Append(',');
            AppendVector(json, downMap);
            json.Append(',');
            AppendVector(json, forwardMap);
            json.Append("],\"targets\":[");

            bool wroteTarget = false;
            for (int index = 0; index < targets.Length; index++)
            {
                ElderCareTargetItem target = targets[index];
                if (!TryTargetBounds(target, out Bounds bounds) ||
                    !TryProjectBounds(bounds, out RectInt roi, out Vector3 cameraCenter))
                    continue;
                if (wroteTarget)
                    json.Append(',');
                wroteTarget = true;
                json.Append("{\"index\":").Append(index)
                    .Append(",\"id\":\"").Append(EscapeJson(target.name))
                    .Append("\",\"type\":\"").Append(target.itemType)
                    .Append("\",\"roi_xywh\":[")
                    .Append(roi.x).Append(',').Append(roi.y).Append(',')
                    .Append(roi.width).Append(',').Append(roi.height)
                    .Append("],\"truth_camera_xyz\":[");
                AppendFloat(json, cameraCenter.x);
                json.Append(',');
                AppendFloat(json, -cameraCenter.y);
                json.Append(',');
                AppendFloat(json, cameraCenter.z);
                json.Append("],\"truth_map_xyz\":");
                AppendVector(json, map.WorldPoint(bounds.center));
                json.Append('}');
            }
            json.Append("]}");
            ros.Publish(calibrationObservationsTopic, new StringMsg(json.ToString()));
        }

        private bool TryProjectBounds(
            Bounds bounds, out RectInt roi, out Vector3 cameraCenter)
        {
            Vector3 min = bounds.min;
            Vector3 max = bounds.max;
            float minX = float.PositiveInfinity;
            float minY = float.PositiveInfinity;
            float maxX = float.NegativeInfinity;
            float maxY = float.NegativeInfinity;
            cameraCenter = depthCamera.transform.InverseTransformPoint(bounds.center);
            if (cameraCenter.z <= 0f)
            {
                roi = default;
                return false;
            }
            int projectedCorners = 0;
            for (int mask = 0; mask < 8; mask++)
            {
                Vector3 corner = new Vector3(
                    (mask & 1) == 0 ? min.x : max.x,
                    (mask & 2) == 0 ? min.y : max.y,
                    (mask & 4) == 0 ? min.z : max.z);
                Vector3 screen = depthCamera.WorldToScreenPoint(corner);
                if (screen.z <= 0f)
                    continue;
                projectedCorners++;
                minX = Mathf.Min(minX, screen.x);
                maxX = Mathf.Max(maxX, screen.x);
                float topDownY = depthHeight - 1f - screen.y;
                minY = Mathf.Min(minY, topDownY);
                maxY = Mathf.Max(maxY, topDownY);
            }

            if (projectedCorners == 0 || maxX < 0f || maxY < 0f ||
                minX >= depthWidth || minY >= depthHeight)
            {
                roi = default;
                return false;
            }
            int x0 = Mathf.Clamp(Mathf.FloorToInt(minX), 0, depthWidth - 1);
            int y0 = Mathf.Clamp(Mathf.FloorToInt(minY), 0, depthHeight - 1);
            int x1 = Mathf.Clamp(Mathf.CeilToInt(maxX), 0, depthWidth - 1);
            int y1 = Mathf.Clamp(Mathf.CeilToInt(maxY), 0, depthHeight - 1);
            if (x1 <= x0 || y1 <= y0)
            {
                roi = default;
                return false;
            }
            roi = new RectInt(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
            return true;
        }

        private static bool TryTargetBounds(ElderCareTargetItem target, out Bounds bounds)
        {
            Collider[] colliders = target.GetComponentsInChildren<Collider>(true);
            if (colliders.Length == 0)
            {
                bounds = default;
                return false;
            }
            bounds = colliders[0].bounds;
            for (int i = 1; i < colliders.Length; i++)
                bounds.Encapsulate(colliders[i].bounds);
            return bounds.size.sqrMagnitude > 0f;
        }

        private static void AppendVector(StringBuilder json, Vector3 value)
        {
            json.Append('[');
            AppendFloat(json, value.x);
            json.Append(',');
            AppendFloat(json, value.y);
            json.Append(',');
            AppendFloat(json, value.z);
            json.Append(']');
        }

        private static void AppendFloat(StringBuilder json, float value)
        {
            json.Append(value.ToString("0.######", CultureInfo.InvariantCulture));
        }

        private static string EscapeJson(string value)
        {
            return (value ?? string.Empty).Replace("\\", "\\\\").Replace("\"", "\\\"");
        }

        public CameraInfoMsg CreateCameraInfo(
            HeaderMsg header,
            int width,
            int height,
            float horizontalFieldOfView,
            float verticalFieldOfView)
        {
            double fx = FocalLength(width, horizontalFieldOfView);
            double fy = FocalLength(height, verticalFieldOfView);
            double cx = (width - 1) * 0.5;
            double cy = (height - 1) * 0.5;
            return new CameraInfoMsg(
                header,
                (uint)height,
                (uint)width,
                "plumb_bob",
                new double[] { 0, 0, 0, 0, 0 },
                new double[] { fx, 0, cx, 0, fy, cy, 0, 0, 1 },
                new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 },
                new double[] { fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0 },
                0,
                0,
                new RegionOfInterestMsg());
        }

        private HeaderMsg CreateHeader(
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            return new HeaderMsg { stamp = stamp, frame_id = frameId };
        }

        private void EnsureConfigured()
        {
            if (sensorMount == null)
                throw new InvalidOperationException("AimDK RGB-D sensor mount is not configured.");
            if (metricDepthShader == null)
                throw new InvalidOperationException("AimDK metric depth shader is not configured.");
            if (!SystemInfo.SupportsRenderTextureFormat(RenderTextureFormat.RFloat))
                throw new NotSupportedException("RFloat render textures are required for RGB-D depth capture.");

            rgbWidth = Mathf.Max(16, rgbWidth);
            rgbHeight = Mathf.Max(16, rgbHeight);
            depthWidth = Mathf.Max(16, depthWidth);
            depthHeight = Mathf.Max(16, depthHeight);
            maximumRange = Mathf.Max(minimumRange + 0.01f, maximumRange);

            bool resourcesMatch = rgbTarget != null
                && rgbTarget.width == rgbWidth
                && rgbTarget.height == rgbHeight
                && depthTarget != null
                && depthTarget.width == depthWidth
                && depthTarget.height == depthHeight;
            if (resourcesMatch)
                return;

            ReleaseResources();
            rgbTarget = CreateRenderTexture(
                "AimDK RGB",
                rgbWidth,
                rgbHeight,
                RenderTextureFormat.ARGB32,
                RenderTextureReadWrite.sRGB);
            depthTarget = CreateRenderTexture(
                "AimDK Depth",
                depthWidth,
                depthHeight,
                RenderTextureFormat.RFloat,
                RenderTextureReadWrite.Linear);
            rgbReadback = new Texture2D(
                rgbWidth, rgbHeight, TextureFormat.RGBA32, false, false);
            depthReadback = new Texture2D(
                depthWidth, depthHeight, TextureFormat.RFloat, false, true);
            rgbCamera = CreateCamera("AimDK RGB Camera", rgbTarget, false);
            depthCamera = CreateCamera("AimDK Depth Camera", depthTarget, true);
        }

        private Camera CreateCamera(
            string cameraName,
            RenderTexture target,
            bool depthOnly)
        {
            GameObject cameraObject = new GameObject(cameraName);
            cameraObject.hideFlags = HideFlags.HideAndDontSave;
            cameraObject.transform.SetParent(sensorMount, false);
            Camera cameraComponent = cameraObject.AddComponent<Camera>();
            cameraComponent.enabled = false;
            cameraComponent.targetTexture = target;
            cameraComponent.cullingMask = cullingMask;
            cameraComponent.allowHDR = false;
            cameraComponent.allowMSAA = false;
            cameraComponent.clearFlags = CameraClearFlags.SolidColor;
            cameraComponent.backgroundColor = depthOnly ? Color.clear : backgroundColor;
            if (depthOnly)
                cameraComponent.SetReplacementShader(metricDepthShader, string.Empty);
            return cameraComponent;
        }

        private void UpdateCameraPoseAndProjection()
        {
            Vector3 forward = opticalForward.sqrMagnitude > 0.0001f
                ? opticalForward.normalized
                : Vector3.up;
            Vector3 up = opticalUp.sqrMagnitude > 0.0001f
                ? opticalUp.normalized
                : Vector3.left;
            if (Mathf.Abs(Vector3.Dot(forward, up)) > 0.999f)
                up = Vector3.left;
            Quaternion opticalRotation = Quaternion.LookRotation(forward, up);
            ConfigureCamera(
                rgbCamera,
                rgbTarget,
                opticalRotation,
                rgbHorizontalFieldOfView,
                rgbVerticalFieldOfView);
            ConfigureCamera(
                depthCamera,
                depthTarget,
                opticalRotation,
                depthHorizontalFieldOfView,
                depthVerticalFieldOfView);
            if (PortableGraspSimulation.Requested)
                PortableGraspSimulation.ConfigureDepthCamera(rgbCamera.transform, depthCamera.transform);
            robotFrames?.RegisterCamera(rgbCamera.transform, frameId);
            if (PortableGraspSimulation.Requested)
                robotFrames?.RegisterCamera(depthCamera.transform, frameId + "_depth");
        }

        private void ConfigureCamera(
            Camera cameraComponent,
            RenderTexture target,
            Quaternion opticalRotation,
            float horizontalFieldOfView,
            float verticalFieldOfView)
        {
            Transform cameraTransform = cameraComponent.transform;
            cameraTransform.localPosition = Vector3.zero;
            cameraTransform.localRotation = opticalRotation;
            cameraComponent.targetTexture = target;
            cameraComponent.cullingMask = cullingMask;
            cameraComponent.nearClipPlane = minimumRange;
            cameraComponent.farClipPlane = maximumRange;
            float halfWidth = minimumRange
                * Mathf.Tan(horizontalFieldOfView * Mathf.Deg2Rad * 0.5f);
            float halfHeight = minimumRange
                * Mathf.Tan(verticalFieldOfView * Mathf.Deg2Rad * 0.5f);
            cameraComponent.projectionMatrix = Matrix4x4.Frustum(
                -halfWidth,
                halfWidth,
                -halfHeight,
                halfHeight,
                minimumRange,
                maximumRange);
        }

        private static RenderTexture CreateRenderTexture(
            string textureName,
            int width,
            int height,
            RenderTextureFormat format,
            RenderTextureReadWrite readWrite)
        {
            RenderTexture texture = new RenderTexture(
                width, height, 24, format, readWrite)
            {
                name = textureName,
                antiAliasing = 1,
                useMipMap = false,
                autoGenerateMips = false,
            };
            texture.Create();
            return texture;
        }

        private static byte[] EncodeTopDownRgb(Texture2D texture)
        {
            return EncodeTopDownRgb(texture.GetPixels32(), texture.width, texture.height);
        }

        private static byte[] EncodeTopDownRgb(Color32[] pixels, int width, int height)
        {
            byte[] output = new byte[width * height * 3];
            for (int y = 0; y < height; y++)
            {
                int sourceRow = (height - 1 - y) * width;
                int destination = y * width * 3;
                for (int x = 0; x < width; x++)
                {
                    Color32 pixel = pixels[sourceRow + x];
                    output[destination++] = pixel.r;
                    output[destination++] = pixel.g;
                    output[destination++] = pixel.b;
                }
            }
            return output;
        }

        private static byte[] EncodeTopDownDepth(
            Texture2D texture,
            float minimumRange,
            float maximumRange,
            out int validPixels,
            out ushort minimumDepth,
            out ushort maximumDepth)
        {
            return EncodeTopDownDepth(texture.GetRawTextureData<float>(), texture.width, texture.height,
                minimumRange, maximumRange, out validPixels, out minimumDepth, out maximumDepth);
        }

        private static byte[] EncodeTopDownDepth(Unity.Collections.NativeArray<float> pixels,
            int width, int height, float minimumRange, float maximumRange,
            out int validPixels, out ushort minimumDepth, out ushort maximumDepth)
        {
            byte[] output = new byte[width * height * 2];
            validPixels = 0;
            minimumDepth = ushort.MaxValue;
            maximumDepth = 0;
            for (int y = 0; y < height; y++)
            {
                int sourceRow = (height - 1 - y) * width;
                int destination = y * width * 2;
                for (int x = 0; x < width; x++)
                {
                    float meters = pixels[sourceRow + x];
                    ushort millimeters = 0;
                    if (float.IsFinite(meters)
                        && meters >= minimumRange
                        && meters <= maximumRange)
                    {
                        millimeters = (ushort)Mathf.Clamp(
                            Mathf.RoundToInt(meters * 1000f), 1, ushort.MaxValue);
                        validPixels++;
                        minimumDepth = Math.Min(minimumDepth, millimeters);
                        maximumDepth = Math.Max(maximumDepth, millimeters);
                    }
                    output[destination++] = (byte)(millimeters & 0xff);
                    output[destination++] = (byte)(millimeters >> 8);
                }
            }
            if (validPixels == 0)
                minimumDepth = 0;
            return output;
        }

        private static double FocalLength(int pixels, float fieldOfViewDegrees)
        {
            double radians = Mathf.Clamp(fieldOfViewDegrees, 1f, 179f)
                * Math.PI / 180.0;
            return pixels / (2.0 * Math.Tan(radians * 0.5));
        }

        private void OnDestroy()
        {
            ReleaseResources();
        }

        private void OnDisable()
        {
            CancelPendingCaptures();
        }

        private void CancelPendingCaptures()
        {
            captureGeneration++;
            if (pendingCaptures.Count > 0) AsyncGPUReadback.WaitAllRequests();
            foreach (RgbdFrameEncodingJobs encoder in encoders)
                encoder?.Reset();
            pendingCaptures.Clear();
        }

        private void ReleaseResources()
        {
            hasPreviewFrame = false;
            CancelPendingCaptures();
            for (int i = 0; i < encoders.Length; i++)
            {
                encoders[i]?.Dispose();
                encoders[i] = null;
            }
            DestroyObject(rgbCamera != null ? rgbCamera.gameObject : null);
            DestroyObject(depthCamera != null ? depthCamera.gameObject : null);
            DestroyObject(rgbReadback);
            DestroyObject(depthReadback);
            ReleaseRenderTexture(rgbTarget);
            ReleaseRenderTexture(depthTarget);
            rgbCamera = null;
            depthCamera = null;
            rgbReadback = null;
            depthReadback = null;
            rgbTarget = null;
            depthTarget = null;
        }

        private static void ReleaseRenderTexture(RenderTexture texture)
        {
            if (texture == null)
                return;
            texture.Release();
            DestroyObject(texture);
        }

        private static void DestroyObject(UnityEngine.Object value)
        {
            if (value == null)
                return;
            if (Application.isPlaying)
                Destroy(value);
            else
                DestroyImmediate(value);
        }
    }
}
