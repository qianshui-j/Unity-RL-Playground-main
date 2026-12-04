using System.Collections.Generic;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public class RobotCollisionMeshTests
{
    static readonly string[] RepairedMeshes =
    {
        "left_hip_roll_link_0", "torso_plus_link_1", "torso_plus_link_2",
        "torso_plus_link_5", "torso_plus_link_6", "right_shoulder_roll_link_1",
        "right_knee_link_3"
    };

    static Mesh CollisionMesh(string name)
    {
        return AssetDatabase.LoadAssetAtPath<Mesh>(
            $"Assets/RobotModel/Geometry/TaskSupportMeshes/meshes/{name}.asset");
    }

    [TestCaseSource(nameof(RepairedMeshes))]
    public void CollisionHullFitsConvexCookingBudget(string name)
    {
        Mesh mesh = CollisionMesh(name);
        Assert.IsNotNull(mesh);
        Assert.That(mesh.vertexCount, Is.LessThanOrEqualTo(122));
        Assert.That(mesh.triangles.Length / 3, Is.LessThanOrEqualTo(240));
        Assert.DoesNotThrow(() => Physics.BakeMesh(mesh.GetInstanceID(), true));
    }

    [TestCaseSource(nameof(RepairedMeshes))]
    public void CollisionHullContainsOriginalVisualGeometry(string name)
    {
        Mesh collision = CollisionMesh(name);
        Mesh visual = AssetDatabase.LoadAssetAtPath<Mesh>(
            $"Assets/RobotModel/Geometry/X2/meshes/{name}.asset");
        Assert.IsNotNull(collision);
        Assert.IsNotNull(visual);
        Assert.AreNotSame(visual, collision);
        Assert.That(visual.vertexCount, Is.EqualTo(65535));
        Assert.That(Vector3.Distance(collision.bounds.center, visual.bounds.center),
            Is.LessThan(0.000001f));
        Assert.That(Vector3.Distance(collision.bounds.size, visual.bounds.size),
            Is.LessThan(0.000001f));

        Vector3[] source = visual.vertices;
        Vector3[] vertices = collision.vertices;
        int[] triangles = collision.triangles;
        Vector3 interior = Vector3.zero;
        foreach (Vector3 vertex in vertices)
            interior += vertex / vertices.Length;

        float maximumOutsideDistance = float.NegativeInfinity;
        for (int index = 0; index < triangles.Length; index += 3)
        {
            Vector3 a = vertices[triangles[index]];
            Vector3 b = vertices[triangles[index + 1]];
            Vector3 c = vertices[triangles[index + 2]];
            Vector3 normal = Vector3.Cross(b - a, c - a);
            float magnitude = normal.magnitude;
            Assert.That(magnitude, Is.GreaterThan(0f), "Hull faces must not be degenerate.");
            normal /= magnitude;
            if (Vector3.Dot(normal, interior - a) > 0f)
                normal = -normal;
            foreach (Vector3 point in source)
                maximumOutsideDistance = Mathf.Max(
                    maximumOutsideDistance, Vector3.Dot(normal, point - a));
        }
        Assert.That(maximumOutsideDistance, Is.LessThanOrEqualTo(0.000001f),
            "The simplified collision envelope must contain the original visual geometry.");
    }

    [Test]
    public void SavedSceneCooksAllEnabledRobotConvexMeshesWithoutPartialHulls()
    {
        var warnings = new List<string>();
        var repairedColliders = new Dictionary<string, int>();
        foreach (string name in RepairedMeshes)
            repairedColliders.Add(name, 0);
        Application.LogCallback capture = (message, stackTrace, type) =>
        {
            if (message.Contains("Couldn't create a Convex Mesh"))
                warnings.Add(message);
        };
        Application.logMessageReceived += capture;
        try
        {
            EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity");
            int cookedColliders = 0;
            foreach (MeshCollider collider in Object.FindObjectsOfType<MeshCollider>(true))
            {
                if (!collider.enabled || !collider.convex || collider.isTrigger ||
                    collider.GetComponentInParent<ArticulationBody>() == null)
                    continue;
                Mesh mesh = collider.sharedMesh;
                Assert.IsNotNull(mesh);
                Physics.BakeMesh(mesh.GetInstanceID(), true);
                cookedColliders++;
                if (!repairedColliders.ContainsKey(mesh.name))
                    continue;
                Assert.AreSame(CollisionMesh(mesh.name), mesh);
                repairedColliders[mesh.name]++;
            }
            Assert.That(cookedColliders, Is.GreaterThanOrEqualTo(RepairedMeshes.Length));
            foreach (var entry in repairedColliders)
                Assert.That(entry.Value, Is.EqualTo(1), entry.Key);
            Assert.IsEmpty(warnings, string.Join("\n", warnings));
        }
        finally
        {
            Application.logMessageReceived -= capture;
        }
    }
}
