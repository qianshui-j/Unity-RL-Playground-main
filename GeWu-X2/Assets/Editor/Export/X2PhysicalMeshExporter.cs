using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Read-only diagnostic: retain actual convex mesh vertices instead of bounds.
public static class X2PhysicalMeshExporter
{
    [Serializable] public class Point { public float x, y, z; }
    [Serializable] public class Shape
    {
        public string link, collider, collider_path, mesh;
        public bool convex;
        public List<Point> vertices = new List<Point>();
    }
    [Serializable] public class Export { public List<Shape> shapes = new List<Shape>(); }

    public static void Dump()
    {
        EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
        Export result = Capture();
        string path = Path.Combine(Path.GetTempPath(), "x2_physical_meshes.json");
        File.WriteAllText(path, JsonUtility.ToJson(result, true));
        Debug.Log($"Exported {result.shapes.Count} physical meshes to {path} without saving the scene");
    }

    public static Export Capture()
    {
        var result = new Export();
        var linkNames = X2GeometryDump.LoadRobotLinkNames();
        foreach (var collider in UnityEngine.Object.FindObjectsOfType<MeshCollider>(true))
        {
            if (!collider.enabled || collider.isTrigger || collider.sharedMesh == null) continue;
            Transform link = X2GeometryDump.FindRobotLink(collider.transform, linkNames);
            if (link == null || collider.GetComponentInParent<ArticulationBody>() == null) continue;
            var shape = new Shape { link = link.name, collider = collider.name,
                collider_path = X2GeometryDump.ComponentPath(collider, link),
                mesh = AssetDatabase.GetAssetPath(collider.sharedMesh), convex = collider.convex };
            foreach (var vertex in new HashSet<Vector3>(collider.sharedMesh.vertices))
            {
                Vector3 local = link.InverseTransformPoint(collider.transform.TransformPoint(vertex));
                shape.vertices.Add(new Point { x = local.z, y = -local.x, z = local.y });
            }
            result.shapes.Add(shape);
        }
        return result;
    }
}
