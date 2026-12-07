using System;
using System.Runtime.InteropServices;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>
    /// Publishes a deterministic 2D proximity field from Unity Physics for
    /// Nav2 obstacle layers. This is local collision perception only: it does
    /// not provide localization, mapping, or LiDAR/IMU measurements.
    /// </summary>
    public sealed class UnityPhysicsObstaclePublisher : MonoBehaviour
    {
        private const int PointStepBytes = 12;

        private static readonly PointFieldMsg[] PointFields =
        {
            new PointFieldMsg("x", 0, PointFieldMsg.FLOAT32, 1),
            new PointFieldMsg("y", 4, PointFieldMsg.FLOAT32, 1),
            new PointFieldMsg("z", 8, PointFieldMsg.FLOAT32, 1),
        };

        [StructLayout(LayoutKind.Explicit)]
        private struct FloatBytes
        {
            [FieldOffset(0)] public float value;
            [FieldOffset(0)] public byte b0;
            [FieldOffset(1)] public byte b1;
            [FieldOffset(2)] public byte b2;
            [FieldOffset(3)] public byte b3;
        }

        [Header("ROS Configuration")]
        public string topicName = "/unity/obstacles";
        [Tooltip("RViz mirror containing real hits only, without clearing endpoints.")]
        public string visualizationTopicName = "/unity/obstacle_hits";
        public string frameId = "x2_measured/pelvis";
        [Min(1f)] public float publishFrequency = 10f;

        [Header("Planar Proximity Field")]
        [Range(36, 720)] public int horizontalSamples = 360;
        [Min(0.05f)] public float minimumRange = 0.05f;
        [Min(0.1f)] public float obstacleRange = 3.5f;
        [Tooltip(
            "No-hit endpoints are placed beyond obstacleRange so Nav2 uses "
            + "them for clearing without marking a false obstacle ring.")]
        [Min(0.2f)] public float clearingRange = 4.0f;
        [Tooltip(
            "Ray heights relative to the tracked pelvis. A direction is occupied "
            + "when any height hits a collider.")]
        public float[] sampleHeightOffsets = { -0.55f, -0.45f, 0f, 0.55f };

        [Header("Unity Physics")]
        public Transform trackedTransform;
        public Transform selfCollisionRoot;
        public LayerMask obstacleLayers = ~0;
        [Min(4)] public int raycastHitBufferSize = 24;

        private ROSConnection ros;
        private RaycastHit[] hitBuffer;
        private float timeUntilPublish;
        private int cachedHitBufferSize;
        private AimdkLocalizationPublisher localization;

        private void Start()
        {
            localization = GetComponent<AimdkLocalizationPublisher>();
            ResolveReferences();
            EnsureBuffers();
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<PointCloud2Msg>(topicName, 1);
            if (!string.IsNullOrWhiteSpace(visualizationTopicName)
                && visualizationTopicName != topicName)
            {
                ros.RegisterPublisher<PointCloud2Msg>(visualizationTopicName, 1);
            }
            timeUntilPublish = 1f / Mathf.Max(1f, publishFrequency);
        }

        private void FixedUpdate()
        {
            float period = 1f / Mathf.Max(1f, publishFrequency);
            timeUntilPublish -= Time.fixedDeltaTime;
            if (timeUntilPublish > 0f)
            {
                return;
            }

            PublishObstacles();
            timeUntilPublish = Mathf.Max(0f, timeUntilPublish + period);
        }

        private void PublishObstacles()
        {
            Transform tracked = ResolveReferences();
            EnsureBuffers();
            int samples = Mathf.Clamp(horizontalSamples, 36, 720);
            byte[] data = new byte[samples * PointStepBytes];
            byte[] hitDataBuffer = new byte[samples * PointStepBytes];
            int hitPointCount = 0;
            var q = tracked.rotation.To<FLU>();
            Quaternion yawRotation = Quaternion.AngleAxis(
                (float)(-MapLocalization.Yaw(q) * Mathf.Rad2Deg), Vector3.up);
            Transform collisionRoot = selfCollisionRoot != null
                ? selfCollisionRoot
                : transform.root;
            float markRange = Mathf.Max(minimumRange, obstacleRange);
            float clearRange = Mathf.Max(markRange + 0.1f, clearingRange);
            float queryRange = clearRange;
            float[] heights = sampleHeightOffsets != null
                && sampleHeightOffsets.Length > 0
                ? sampleHeightOffsets
                : new[] { 0f };

            for (int sample = 0; sample < samples; sample++)
            {
                float angleRadians = sample * Mathf.PI * 2f / samples;
                Vector3 localDirection = new Vector3(
                    Mathf.Sin(angleRadians), 0f, Mathf.Cos(angleRadians));
                Vector3 worldDirection = yawRotation * localDirection;
                float nearestDistance = float.PositiveInfinity;
                float nearestHeight = tracked.position.y;

                foreach (float heightOffset in heights)
                {
                    Vector3 origin = tracked.position + Vector3.up * heightOffset;
                    if (TryGetNearestObstacle(
                            origin,
                            worldDirection,
                            queryRange,
                            collisionRoot,
                            out float distance)
                        && distance < nearestDistance)
                    {
                        nearestDistance = distance;
                        nearestHeight = origin.y;
                    }
                }

                // Points beyond obstacleRange participate in clearing but are
                // rejected by ObstacleLayer's marking range.
                float outputDistance = nearestDistance <= markRange
                    ? Mathf.Max(minimumRange, nearestDistance)
                    : clearRange;
                int byteOffset = sample * PointStepBytes;
                Vector3 worldPoint = tracked.position + worldDirection * outputDistance;
                worldPoint.y = nearestHeight;
                Vector3 point = tracked.InverseTransformPoint(worldPoint);
                float rosX = point.z, rosY = -point.x, rosZ = point.y;
                WritePoint(data, byteOffset, rosX, rosY, rosZ);
                if (nearestDistance <= markRange)
                {
                    WritePoint(
                        hitDataBuffer,
                        hitPointCount * PointStepBytes,
                        rosX,
                        rosY, rosZ);
                    hitPointCount++;
                }
            }

            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp = RosTime.FixedNow();
            localization?.PublishBodyTransforms(stamp);
            ros.Publish(topicName, CreateCloud(data, samples, stamp));
            if (!string.IsNullOrWhiteSpace(visualizationTopicName)
                && visualizationTopicName != topicName)
            {
                byte[] hitData = new byte[hitPointCount * PointStepBytes];
                if (hitData.Length > 0)
                {
                    Buffer.BlockCopy(
                        hitDataBuffer, 0, hitData, 0, hitData.Length);
                }
                ros.Publish(
                    visualizationTopicName,
                    CreateCloud(hitData, hitPointCount, stamp));
            }
        }

        private PointCloud2Msg CreateCloud(
            byte[] data,
            int pointCount,
            RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
        {
            return new PointCloud2Msg
            {
                header = new HeaderMsg
                {
                    frame_id = frameId,
                    stamp = stamp,
                },
                height = 1,
                width = (uint)pointCount,
                fields = PointFields,
                is_bigendian = !BitConverter.IsLittleEndian,
                point_step = PointStepBytes,
                row_step = (uint)data.Length,
                data = data,
                is_dense = true,
            };
        }

        private bool TryGetNearestObstacle(
            Vector3 origin,
            Vector3 direction,
            float maximumDistance,
            Transform collisionRoot,
            out float nearestDistance)
        {
            int hitCount = Physics.RaycastNonAlloc(
                origin,
                direction,
                hitBuffer,
                maximumDistance,
                obstacleLayers.value,
                QueryTriggerInteraction.Ignore);

            if (hitCount < hitBuffer.Length)
            {
                return SelectNearestValidHit(
                    hitBuffer,
                    hitCount,
                    collisionRoot,
                    out nearestDistance);
            }

            // Saturation is unusual, but silently ignoring a nearer obstacle is
            // unsafe. Allocate only on that exceptional path.
            RaycastHit[] allHits = Physics.RaycastAll(
                origin,
                direction,
                maximumDistance,
                obstacleLayers.value,
                QueryTriggerInteraction.Ignore);
            return SelectNearestValidHit(
                allHits,
                allHits.Length,
                collisionRoot,
                out nearestDistance);
        }

        private static bool SelectNearestValidHit(
            RaycastHit[] hits,
            int count,
            Transform collisionRoot,
            out float nearestDistance)
        {
            nearestDistance = float.PositiveInfinity;
            for (int index = 0; index < count; index++)
            {
                Collider candidate = hits[index].collider;
                if (candidate == null
                    || !candidate.enabled
                    || !candidate.gameObject.activeInHierarchy
                    || candidate.isTrigger
                    || (collisionRoot != null
                        && candidate.transform.IsChildOf(collisionRoot)))
                {
                    continue;
                }

                nearestDistance = Mathf.Min(
                    nearestDistance, hits[index].distance);
            }
            return !float.IsPositiveInfinity(nearestDistance);
        }

        private Transform ResolveReferences()
        {
            if (trackedTransform == null)
            {
                foreach (Transform child in GetComponentsInChildren<Transform>(true))
                {
                    if (child.name == "pelvis")
                    {
                        trackedTransform = child;
                        break;
                    }
                }
            }

            if (selfCollisionRoot == null)
            {
                selfCollisionRoot = transform.root;
            }
            return trackedTransform != null ? trackedTransform : transform;
        }

        private void EnsureBuffers()
        {
            int requestedSize = Mathf.Max(4, raycastHitBufferSize);
            if (hitBuffer == null || cachedHitBufferSize != requestedSize)
            {
                hitBuffer = new RaycastHit[requestedSize];
                cachedHitBufferSize = requestedSize;
            }
        }

        private static void WriteFloat(byte[] target, int offset, float value)
        {
            FloatBytes bytes = new FloatBytes { value = value };
            if (BitConverter.IsLittleEndian)
            {
                target[offset] = bytes.b0;
                target[offset + 1] = bytes.b1;
                target[offset + 2] = bytes.b2;
                target[offset + 3] = bytes.b3;
            }
            else
            {
                target[offset] = bytes.b3;
                target[offset + 1] = bytes.b2;
                target[offset + 2] = bytes.b1;
                target[offset + 3] = bytes.b0;
            }
        }

        private static void WritePoint(
            byte[] target,
            int offset,
            float rosX,
            float rosY,
            float rosZ)
        {
            WriteFloat(target, offset, rosX);
            WriteFloat(target, offset + 4, rosY);
            WriteFloat(target, offset + 8, rosZ);
        }

        private void OnValidate()
        {
            horizontalSamples = Mathf.Clamp(horizontalSamples, 36, 720);
            minimumRange = Mathf.Max(0.05f, minimumRange);
            obstacleRange = Mathf.Max(minimumRange, obstacleRange);
            clearingRange = Mathf.Max(obstacleRange + 0.1f, clearingRange);
            publishFrequency = Mathf.Max(1f, publishFrequency);
            raycastHitBufferSize = Mathf.Max(4, raycastHitBufferSize);
        }
    }
}
