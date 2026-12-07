using System;
using System.Collections.Generic;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>
    /// Marks a floor obstacle assembly as dynamically movable between seeded episodes
    /// and excluded from the baked static Nav2 skeleton map.
    /// </summary>
    [DisallowMultipleComponent]
    public sealed class MovableObstacleItem : MonoBehaviour
    {
        [Tooltip("Stable identifier reported in operator status responses.")]
        public string obstacleId = string.Empty;

        [Tooltip("Allowed Unity world X min/max range for seeded relocation.")]
        public Vector2 allowedUnityXRange = new Vector2(-2.25f, 2.25f);

        [Tooltip("Allowed Unity world Z min/max range for seeded relocation.")]
        public Vector2 allowedUnityZRange = new Vector2(-1.30f, 1.30f);

        [Tooltip("Whether seeded layouts may also rotate this obstacle around world +Y.")]
        public bool allowYawRotation = true;

        [Tooltip("Optional outer horizontal clearance radius (m). Leave 0 to derive from colliders.")]
        [Min(0f)]
        public float clearanceRadiusM;

        [Tooltip("Sibling or companion transforms (e.g. imported FBX lids/rims) that move rigidly with this obstacle.")]
        public Transform[] linkedParts = Array.Empty<Transform>();

        public string EffectiveId =>
            string.IsNullOrWhiteSpace(obstacleId) ? name : obstacleId.Trim();

        void Awake()
        {
            // Runtime safeguard matching ElderCareTargetItem: static batching is already
            // cleared in the saved scene and build processor, ensuring visuals move with colliders.
            foreach (Transform part in CollectHierarchyTransforms())
            {
                part.gameObject.isStatic = false;
            }
        }

        public List<Transform> CollectHierarchyTransforms()
        {
            var result = new List<Transform>();
            var seen = new HashSet<Transform>();
            AddHierarchy(transform, seen, result);
            if (linkedParts != null)
            {
                foreach (Transform linked in linkedParts)
                {
                    AddHierarchy(linked, seen, result);
                }
            }
            return result;
        }

        /// <summary>
        /// Returns independent linked root transforms that are not already descendants of this
        /// obstacle or of another linked part, avoiding double-application of rigid transforms.
        /// </summary>
        public List<Transform> CollectRigidLinkedRoots()
        {
            var candidates = new List<Transform>();
            var seen = new HashSet<Transform>();
            if (linkedParts == null)
            {
                return candidates;
            }

            foreach (Transform linked in linkedParts)
            {
                if (linked == null || linked == transform || linked.IsChildOf(transform))
                {
                    continue;
                }
                if (seen.Add(linked))
                {
                    candidates.Add(linked);
                }
            }

            var roots = new List<Transform>(candidates.Count);
            foreach (Transform candidate in candidates)
            {
                bool nested = false;
                foreach (Transform other in candidates)
                {
                    if (other != candidate && candidate.IsChildOf(other))
                    {
                        nested = true;
                        break;
                    }
                }
                if (!nested)
                {
                    roots.Add(candidate);
                }
            }
            return roots;
        }

        public bool OwnsTransform(Transform candidate)
        {
            if (candidate == null)
            {
                return false;
            }
            if (candidate.IsChildOf(transform))
            {
                return true;
            }
            if (linkedParts == null)
            {
                return false;
            }
            foreach (Transform linked in linkedParts)
            {
                if (linked != null && candidate.IsChildOf(linked))
                {
                    return true;
                }
            }
            return false;
        }

        public List<Collider> CollectSolidColliders()
        {
            var colliders = new List<Collider>();
            var seen = new HashSet<Collider>();
            foreach (Transform part in CollectHierarchyTransforms())
            {
                foreach (Collider collider in part.GetComponents<Collider>())
                {
                    if (collider != null && collider.enabled && !collider.isTrigger
                        && collider.gameObject.activeInHierarchy && seen.Add(collider))
                    {
                        colliders.Add(collider);
                    }
                }
            }
            return colliders;
        }

        /// <summary>
        /// Computes a tight horizontal 2D oriented bounding box relative to this transform's
        /// current Unity XZ position, handling both Y-up meshes and Z-up imported FBX props.
        /// </summary>
        public void ComputeFootprint(
            out Vector2 centerOffset,
            out Vector2 halfExtents,
            out float baseBoxYawRad,
            out float clearanceRadius)
        {
            Vector3 pivot = transform.position;
            var points = new List<Vector2>();
            var candidateAngles = new List<float> { 0f };
            List<Collider> colliders = CollectSolidColliders();

            foreach (Collider collider in colliders)
            {
                if (collider is BoxCollider box)
                {
                    AppendBoxHorizontalCorners(box, pivot, points);
                    AppendHorizontalAxisAngle(box.transform.right, candidateAngles);
                    AppendHorizontalAxisAngle(box.transform.up, candidateAngles);
                    AppendHorizontalAxisAngle(box.transform.forward, candidateAngles);
                }
                else
                {
                    AppendBoundsHorizontalCorners(collider.bounds, pivot, points);
                }
            }

            if (points.Count == 0)
            {
                foreach (Transform part in CollectHierarchyTransforms())
                {
                    Renderer renderer = part.GetComponent<Renderer>();
                    if (renderer != null && renderer.enabled && renderer.gameObject.activeInHierarchy)
                    {
                        AppendBoundsHorizontalCorners(renderer.bounds, pivot, points);
                    }
                }
            }

            if (points.Count == 0)
            {
                centerOffset = Vector2.zero;
                halfExtents = Vector2.zero;
                baseBoxYawRad = 0f;
                clearanceRadius = Mathf.Max(0f, clearanceRadiusM);
                return;
            }

            float bestArea = float.PositiveInfinity;
            float bestAngle = 0f;
            Vector2 bestHalf = Vector2.zero;
            Vector2 bestCenter = Vector2.zero;

            foreach (float angle in candidateAngles)
            {
                float cos = Mathf.Cos(angle);
                float sin = Mathf.Sin(angle);
                float minX = float.PositiveInfinity;
                float maxX = float.NegativeInfinity;
                float minZ = float.PositiveInfinity;
                float maxZ = float.NegativeInfinity;

                foreach (Vector2 point in points)
                {
                    // Inverse of Unity left-handed +Y rotation by angle.
                    float localX = point.x * cos - point.y * sin;
                    float localZ = point.x * sin + point.y * cos;
                    if (localX < minX) minX = localX;
                    if (localX > maxX) maxX = localX;
                    if (localZ < minZ) minZ = localZ;
                    if (localZ > maxZ) maxZ = localZ;
                }

                float sizeX = maxX - minX;
                float sizeZ = maxZ - minZ;
                float area = sizeX * sizeZ;
                if (area < bestArea - 1.0e-5f)
                {
                    bestArea = area;
                    bestAngle = angle;
                    bestHalf = new Vector2(sizeX * 0.5f, sizeZ * 0.5f);
                    float midX = (minX + maxX) * 0.5f;
                    float midZ = (minZ + maxZ) * 0.5f;
                    // Forward Unity left-handed +Y rotation back into world XZ offset.
                    bestCenter = new Vector2(
                        midX * cos + midZ * sin,
                        -midX * sin + midZ * cos);
                }
            }

            float maxDistanceSq = 0f;
            foreach (Vector2 point in points)
            {
                float distSq = point.sqrMagnitude;
                if (distSq > maxDistanceSq)
                {
                    maxDistanceSq = distSq;
                }
            }

            centerOffset = bestCenter;
            halfExtents = bestHalf;
            baseBoxYawRad = bestAngle;
            clearanceRadius = clearanceRadiusM > 0f
                ? clearanceRadiusM
                : Mathf.Sqrt(maxDistanceSq);
        }

        static void AddHierarchy(Transform root, HashSet<Transform> seen, List<Transform> result)
        {
            if (root == null)
            {
                return;
            }
            foreach (Transform node in root.GetComponentsInChildren<Transform>(true))
            {
                if (node != null && seen.Add(node))
                {
                    result.Add(node);
                }
            }
        }

        static void AppendBoxHorizontalCorners(BoxCollider box, Vector3 pivot, List<Vector2> output)
        {
            Vector3 center = box.center;
            Vector3 half = box.size * 0.5f;
            for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2)
            for (int sz = -1; sz <= 1; sz += 2)
            {
                Vector3 local = new Vector3(
                    center.x + sx * half.x,
                    center.y + sy * half.y,
                    center.z + sz * half.z);
                Vector3 world = box.transform.TransformPoint(local);
                output.Add(new Vector2(world.x - pivot.x, world.z - pivot.z));
            }
        }

        static void AppendBoundsHorizontalCorners(Bounds bounds, Vector3 pivot, List<Vector2> output)
        {
            output.Add(new Vector2(bounds.min.x - pivot.x, bounds.min.z - pivot.z));
            output.Add(new Vector2(bounds.min.x - pivot.x, bounds.max.z - pivot.z));
            output.Add(new Vector2(bounds.max.x - pivot.x, bounds.min.z - pivot.z));
            output.Add(new Vector2(bounds.max.x - pivot.x, bounds.max.z - pivot.z));
        }

        static void AppendHorizontalAxisAngle(Vector3 worldAxis, List<float> angles)
        {
            float lengthSq = worldAxis.x * worldAxis.x + worldAxis.z * worldAxis.z;
            if (lengthSq < 1.0e-4f)
            {
                return;
            }
            // Angle around +Y sending local +X (1, 0) to (worldAxis.x, worldAxis.z).
            float angle = Mathf.Atan2(-worldAxis.z, worldAxis.x);
            angles.Add(angle);
        }

        void OnValidate()
        {
            clearanceRadiusM = Mathf.Max(0f, clearanceRadiusM);
            if (allowedUnityXRange.y < allowedUnityXRange.x)
            {
                allowedUnityXRange = new Vector2(allowedUnityXRange.y, allowedUnityXRange.x);
            }
            if (allowedUnityZRange.y < allowedUnityZRange.x)
            {
                allowedUnityZRange = new Vector2(allowedUnityZRange.y, allowedUnityZRange.x);
            }
        }
    }
}
