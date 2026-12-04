using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using NavigationSimulation;
using System;
using System.Collections.Generic;
using System.IO;
using System.Xml;
using X02.Robotics.ROS2ZenohConnector.ROSGeometry;

public static class X2GeometryDump
{
    private static string RosSourcePath(string relativePath)
    {
        return Path.GetFullPath(Path.Combine(
            Application.dataPath, "../../example/ros2_ws/src", relativePath));
    }

    public static HashSet<string> LoadRobotLinkNames()
    {
        var urdf = new XmlDocument();
        urdf.Load(Directory.GetFiles(
            RosSourcePath("x2_grasp/urdf"), "*.urdf")[0]);
        var names = new HashSet<string>();
        foreach (XmlNode node in urdf.SelectNodes("/robot/link"))
            names.Add(node.Attributes["name"].Value);
        // Imported picker meshes also contain base_link; the robot root is pelvis.
        names.Remove("base_link");
        return names;
    }

    public static Transform FindRobotLink(Transform child, HashSet<string> linkNames)
    {
        while (child != null && !linkNames.Contains(child.name))
            child = child.parent;
        return child;
    }

    public static string ComponentPath(Component component, Transform link)
    {
        var parts = new List<string>();
        Transform child = component.transform;
        while (child != link)
        {
            parts.Add($"{child.name}[{child.GetSiblingIndex()}]");
            child = child.parent;
        }
        parts.Reverse();
        int index = Array.IndexOf(component.GetComponents(component.GetType()), component);
        parts.Add($"{component.GetType().Name}[{index}]");
        return string.Join("/", parts);
    }

    static Vector3 BoundsSizeInLink(Transform source, Transform link, Bounds bounds)
    {
        Quaternion inverseRotation = Quaternion.Inverse(
            Quaternion.Inverse(link.rotation) * source.rotation);
        Vector3 extents = Vector3.zero;
        for (int axis = 0; axis < 3; axis++)
        {
            Vector3 halfAxis = Vector3.zero;
            halfAxis[axis] = bounds.extents[axis];
            halfAxis = inverseRotation *
                link.InverseTransformVector(source.TransformVector(halfAxis));
            extents.x += Mathf.Abs(halfAxis.x);
            extents.y += Mathf.Abs(halfAxis.y);
            extents.z += Mathf.Abs(halfAxis.z);
        }
        return extents * 2;
    }

    [Serializable] public class CollisionBox
    {
        public string link, collider, collider_path, mesh, geometry_source = "enabled_physical_collider";
        public double[] center, rotation_xyzw, size;
    }
    [Serializable] public class GeometryExport
    {
        public string source = "Unity ElderCareSimulation.unity enabled collider bounds; rendered envelopes where a body link has no physical collider; physical robot link FLU frames";
        public List<CollisionBox> boxes = new List<CollisionBox>();
    }

    [Serializable] public class Vertex
    {
        public double x, y, z;
    }
    [Serializable] public class TargetColliderGeometry
    {
        public string name, type, mesh;
        public bool enabled, runtime_convex;
        public List<Vertex> vertices = new List<Vertex>();
    }
    [Serializable] public class TargetGeometry
    {
        public string name;
        public float mass_kg;
        public List<TargetColliderGeometry> colliders = new List<TargetColliderGeometry>();
    }
    [Serializable] public class TargetGeometryExport
    {
        public string source = "Read-only ElderCareSimulation.unity target collider vertices; metric FLU offsets from visible bounds center in authored world orientation. Meshes become convex in ElderCareTargetItem.Awake. Geometry calibration only, not live object poses.";
        public List<TargetGeometry> targets = new List<TargetGeometry>();
    }

    public static void ExportTargetGeometry()
    {
        EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        var result = new TargetGeometryExport();
        foreach (var target in UnityEngine.Object.FindObjectsOfType<ElderCareTargetItem>(true))
        {
            var renderers = target.GetComponentsInChildren<Renderer>();
            if (renderers.Length == 0) throw new InvalidOperationException("Target has no visible geometry");
            Bounds visible = renderers[0].bounds;
            foreach (var renderer in renderers) visible.Encapsulate(renderer.bounds);
            var item = new TargetGeometry { name = target.name.Trim().ToLowerInvariant(), mass_kg = target.physicalMass };
            foreach (var collider in target.GetComponentsInChildren<Collider>())
            {
                var shape = new TargetColliderGeometry { name = collider.name, type = collider.GetType().Name,
                    enabled = collider.enabled, runtime_convex = collider is MeshCollider };
                var vertices = new HashSet<Vector3>();
                if (collider is MeshCollider mesh)
                {
                    shape.mesh = AssetDatabase.GetAssetPath(mesh.sharedMesh);
                    foreach (var vertex in mesh.sharedMesh.vertices) vertices.Add(vertex);
                }
                else if (collider is BoxCollider box)
                {
                    for (int i = 0; i < 8; i++) vertices.Add(box.center + Vector3.Scale(box.size * .5f,
                        new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)));
                }
                else throw new InvalidOperationException("Unsupported target collider: " + collider.GetType().Name);
                foreach (var vertex in vertices)
                {
                    Vector3 offset = collider.transform.TransformPoint(vertex) - visible.center;
                    shape.vertices.Add(new Vertex { x = offset.z, y = -offset.x, z = offset.y });
                }
                item.colliders.Add(shape);
            }
            result.targets.Add(item);
        }
        File.WriteAllText(RosSourcePath("x2_grasp/urdf/simulation/target_geometry.json"), JsonUtility.ToJson(result, true) + "\n");
        Debug.Log($"Exported {result.targets.Count} target geometries without saving the scene");
    }

    public static void ExportRobotGeometry()
    {
        EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        var result = new GeometryExport();
        var linkNames = LoadRobotLinkNames();
        foreach (var collider in UnityEngine.Object.FindObjectsOfType<Collider>(true))
        {
            Transform link = FindRobotLink(collider.transform, linkNames);
            if (link == null) continue;
            if (!collider.enabled || collider.isTrigger) continue;
            Bounds bounds;
            string meshPath = collider.GetType().Name;
            if (collider is MeshCollider mesh)
            {
                bounds = mesh.sharedMesh.bounds;
                meshPath = AssetDatabase.GetAssetPath(mesh.sharedMesh);
            }
            else if (collider is BoxCollider box) bounds = new Bounds(box.center, box.size);
            else if (collider is SphereCollider sphere) bounds = new Bounds(sphere.center, Vector3.one * sphere.radius * 2);
            else if (collider is CapsuleCollider capsule)
            {
                Vector3 capsuleSize = Vector3.one * capsule.radius * 2;
                capsuleSize[capsule.direction] = Mathf.Max(capsule.height, capsule.radius * 2);
                bounds = new Bounds(capsule.center, capsuleSize);
            }
            else throw new InvalidOperationException("Unsupported robot collider: " + collider.GetType().Name);
            Vector3 center = link.InverseTransformPoint(collider.transform.TransformPoint(bounds.center));
            Vector3 size = BoundsSizeInLink(collider.transform, link, bounds);
            var rotation = (Quaternion.Inverse(link.rotation) * collider.transform.rotation).To<FLU>();
            result.boxes.Add(new CollisionBox { link = link.name, collider = collider.name,
                collider_path = ComponentPath(collider, link),
                mesh = meshPath,
                center = new[] { (double)center.z, -center.x, center.y },
                rotation_xyzw = new[] { (double)rotation.x, rotation.y, rotation.z, rotation.w },
                size = new[] { (double)Mathf.Abs(size.z), Mathf.Abs(size.x), Mathf.Abs(size.y) } });
        }
        var physicalLinks = new HashSet<string>();
        foreach (var box in result.boxes) physicalLinks.Add(box.link);
        foreach (var renderer in UnityEngine.Object.FindObjectsOfType<MeshRenderer>(true))
        {
            Transform link = FindRobotLink(renderer.transform, linkNames);
            if (!renderer.enabled || link == null || physicalLinks.Contains(link.name)) continue;
            var filter = renderer.GetComponent<MeshFilter>();
            if (filter == null || filter.sharedMesh == null) continue;
            Bounds bounds = filter.sharedMesh.bounds;
            Vector3 center = link.InverseTransformPoint(renderer.transform.TransformPoint(bounds.center));
            Vector3 size = BoundsSizeInLink(renderer.transform, link, bounds);
            var rotation = (Quaternion.Inverse(link.rotation) * renderer.transform.rotation).To<FLU>();
            result.boxes.Add(new CollisionBox { link = link.name, collider = renderer.name,
                collider_path = ComponentPath(renderer, link),
                mesh = AssetDatabase.GetAssetPath(filter.sharedMesh), geometry_source = "rendered_envelope_no_physical_collider",
                center = new[] { (double)center.z, -center.x, center.y },
                rotation_xyzw = new[] { (double)rotation.x, rotation.y, rotation.z, rotation.w },
                size = new[] { (double)Mathf.Abs(size.z), Mathf.Abs(size.x), Mathf.Abs(size.y) } });
        }
        result.boxes.Sort((a, b) => string.CompareOrdinal(
            a.link + a.collider + a.collider_path, b.link + b.collider + b.collider_path));
        File.WriteAllText(RosSourcePath("x2_grasp/urdf/simulation/unity_robot_geometry.json"), JsonUtility.ToJson(result, true) + "\n");
        Debug.Log($"Exported {result.boxes.Count} robot collider boxes");
    }
    public static void SetCameraFiveHertz()
    {
        var scene = EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        foreach (var camera in UnityEngine.Object.FindObjectsOfType<AimdkRgbdCameraPublisher>(true))
        {
            camera.publishFrequency = 5f;
            EditorUtility.SetDirty(camera);
            Debug.Log($"X2_GEOMETRY RGBD camera limited to {camera.publishFrequency} Hz");
        }
        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
    }

    public static void Run()
    {
        EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        foreach (var body in UnityEngine.Object.FindObjectsOfType<ArticulationBody>(true))
            Debug.Log($"X2_BODY {body.name} parent={body.transform.parent?.name} local={body.transform.localPosition.ToString("F6")} rotation={body.transform.localRotation.ToString("F6")} world={body.transform.position.ToString("F6")} worldRotation={body.transform.rotation.ToString("F6")}");
        foreach (var collider in UnityEngine.Object.FindObjectsOfType<Collider>(true))
        {
            Transform parent = collider.transform;
            while (parent != null && !parent.name.EndsWith("_omnipicker_base_link")) parent = parent.parent;
            if (parent == null) continue;
            string shape = collider is MeshCollider mesh ? $"mesh-center={mesh.sharedMesh.bounds.center.ToString("F6")} mesh-size={mesh.sharedMesh.bounds.size.ToString("F6")}" : collider.GetType().Name;
            Debug.Log($"X2_PAD base={parent.name} name={collider.name} enabled={collider.enabled} local-center={parent.InverseTransformPoint(collider.bounds.center).ToString("F6")} bounds-size={collider.bounds.size.ToString("F6")} {shape} lossy-scale={collider.transform.lossyScale.ToString("F6")}");
        }
        foreach (var controller in UnityEngine.Object.FindObjectsOfType<CompetitionRuntimeController>(true))
        {
            var tray = controller.deliveryCenter;
            if (tray == null)
            {
                Debug.Log("X2_GEOMETRY tray missing");
                continue;
            }
            Debug.Log($"X2_GEOMETRY tray transform {tray.position}");
            foreach (var collider in tray.GetComponentsInChildren<BoxCollider>(true))
            {
                Debug.Log($"X2_GEOMETRY collider {collider.name} center={collider.bounds.center} size={collider.bounds.size} local-center={collider.center} local-size={collider.size} rotation={collider.transform.rotation}");
            }
        }
        foreach (var target in UnityEngine.Object.FindObjectsOfType<ElderCareTargetItem>(true))
        {
            bool found = false;
            Bounds visible = default;
            foreach (var renderer in target.GetComponentsInChildren<Renderer>(true))
            {
                if (!renderer.enabled)
                {
                    continue;
                }
                if (!found)
                {
                    visible = renderer.bounds;
                    found = true;
                }
                else
                {
                    visible.Encapsulate(renderer.bounds);
                }
            }
            if (found)
            {
                Debug.Log($"X2_GEOMETRY target {target.name} visible-center={visible.center} visible-size={visible.size}");
            }
        }
        foreach (var camera in UnityEngine.Object.FindObjectsOfType<AimdkRgbdCameraPublisher>(true))
        {
            Debug.Log($"X2_CAMERA mount={camera.sensorMount?.name} parent={camera.sensorMount?.parent?.name} local={camera.sensorMount?.localPosition.ToString("F6")} rotation={camera.sensorMount?.localRotation.ToString("F6")} forward={camera.opticalForward} up={camera.opticalUp}");
            Debug.Log($"X2_GEOMETRY RGBD camera frequency={camera.publishFrequency} rgb={camera.rgbWidth}x{camera.rgbHeight} depth={camera.depthWidth}x{camera.depthHeight} queue={camera.publisherQueueSize} compressed={camera.publishCompressedRgb}");
        }
    }

    public static void InspectAndBuild()
    {
        Run();
        CompetitionPlayerBuilder.BuildLinux();
    }
}
