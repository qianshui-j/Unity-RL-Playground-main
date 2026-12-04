using System;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Optional visible calibration stickers, no mass or collider changes.</summary>
    public static class AprilTagBenchFixtures
    {
        public static bool Requested => GraspBenchController.EnabledByCommandLine &&
            Array.IndexOf(Environment.GetCommandLineArgs(), "--apriltag-fixtures") >= 0;

        public static void Install()
        {
            if (!Requested) return;
            foreach (ElderCareTargetItem target in UnityEngine.Object.FindObjectsByType<ElderCareTargetItem>(FindObjectsSortMode.None))
            {
                int id;
                float size, yaw;
                switch (target.name.Trim().ToLowerInvariant())
                {
                    case "cup": id = 0; size = .05f; yaw = -Mathf.PI / 2; break;
                    case "medicinebottle": id = 1; size = .04f; yaw = -Mathf.PI / 2; break;
                    case "medicinebox": id = 2; size = .03f; yaw = 0; break;
                    case "milk": id = 3; size = .04f; yaw = -.35f; break;
                    default: continue;
                }
                Renderer[] renderers = target.GetComponentsInChildren<Renderer>();
                if (renderers.Length == 0) throw new InvalidOperationException("Tag target has no visible bounds");
                Bounds bounds = renderers[0].bounds;
                foreach (Renderer renderer in renderers) bounds.Encapsulate(renderer.bounds);
                Vector3 normal = new Vector3(Mathf.Sin(yaw), 0, -Mathf.Cos(yaw));
                float distance = Mathf.Abs(normal.x) * bounds.extents.x + Mathf.Abs(normal.z) * bounds.extents.z + .0005f;
                GameObject marker = GameObject.CreatePrimitive(PrimitiveType.Quad);
                marker.name = "AprilTag36h11_" + id;
                Collider collider = marker.GetComponent<Collider>();
                collider.enabled = false;
                UnityEngine.Object.Destroy(collider);
                marker.transform.position = bounds.center + normal * distance;
                marker.transform.rotation = Quaternion.LookRotation(-normal, Vector3.up);
                marker.transform.localScale = Vector3.one * (size * 1.25f);
                marker.transform.SetParent(target.transform, true);
                var material = new Material(Shader.Find("X2Bench/TagUnlit"));
                Texture texture = Resources.Load<Texture>("X2Bench/Tag" + id);
                if (texture == null) throw new InvalidOperationException("Missing AprilTag texture " + id);
                texture.filterMode = FilterMode.Point;
                material.mainTexture = texture;
                marker.GetComponent<Renderer>().material = material;
                Debug.Log($"AprilTag fixture id={id}, black-square={size:F3}m, target={target.name}, center-depth={distance:F6}m");
            }
        }
    }
}
