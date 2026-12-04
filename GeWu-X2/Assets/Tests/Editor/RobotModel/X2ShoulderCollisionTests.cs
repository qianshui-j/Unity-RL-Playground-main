using System;
using System.Linq;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public class X2ShoulderCollisionTests
{
    const string ScenePath = "Assets/Scenes/ElderCareSimulation.unity";
    const string CollisionDirectory = "Assets/RobotModel/Geometry/TaskSupportMeshes/meshes/";

    [Test]
    public void SavedSceneHasNoDependencyOnG1RobotModel()
    {
        CollectionAssert.DoesNotContain(AssetDatabase.GetDependencies(ScenePath, true),
            "Assets/SceneEnvironment/Characters/G1.fbx");
    }

    [TestCase("left")]
    [TestCase("right")]
    public void ShoulderUsesStandaloneX2HullWithinConvexCookingBudget(string side)
    {
        EditorSceneManager.OpenScene(ScenePath);
        string link = side + "_shoulder_roll_link";
        Mesh mesh = AssetDatabase.LoadAssetAtPath<Mesh>(CollisionDirectory + link + "_0.asset");
        Assert.IsNotNull(mesh);
        MeshCollider[] colliders = UnityEngine.Object.FindObjectsOfType<MeshCollider>(true)
            .Where(collider => collider.sharedMesh == mesh).ToArray();
        Assert.AreEqual(1, colliders.Length);
        Assert.AreEqual(link, colliders[0].GetComponentInParent<ArticulationBody>().name);
        Assert.IsTrue(colliders[0].enabled && colliders[0].convex && !colliders[0].isTrigger);
        Assert.LessOrEqual(mesh.vertexCount, 122);
        Assert.LessOrEqual(mesh.triangles.Length / 3, 240);
        Assert.DoesNotThrow(() => Physics.BakeMesh(mesh.GetInstanceID(), true));
    }

    [TestCase("left")]
    [TestCase("right")]
    public void CollisionHullContainsTheAuthoredX2VisualInItsActualColliderFrame(string side)
    {
        EditorSceneManager.OpenScene(ScenePath);
        string linkName = side + "_shoulder_roll_link";
        Mesh collision = AssetDatabase.LoadAssetAtPath<Mesh>(CollisionDirectory + linkName + "_0.asset");
        MeshCollider collider = UnityEngine.Object.FindObjectsOfType<MeshCollider>(true)
            .Single(component => component.sharedMesh == collision);
        ArticulationBody link = collider.GetComponentInParent<ArticulationBody>();
        string visualPath = "Assets/RobotModel/Geometry/X2/meshes/" + linkName + "_0.asset";
        MeshFilter visual = link.GetComponentsInChildren<MeshFilter>(true).Single(filter =>
            filter.GetComponentInParent<ArticulationBody>() == link &&
            AssetDatabase.GetAssetPath(filter.sharedMesh) == visualPath);
        Vector3[] original = visual.sharedMesh.vertices.Select(point =>
            collider.transform.InverseTransformPoint(visual.transform.TransformPoint(point))).ToArray();
        Assert.AreEqual(65535, original.Length);
        Vector3[] vertices = collision.vertices;
        int[] triangles = collision.triangles;
        Vector3 interior = Vector3.zero;
        foreach (Vector3 vertex in vertices) interior += vertex / vertices.Length;
        float outside = float.NegativeInfinity;
        for (int index = 0; index < triangles.Length; index += 3)
        {
            Vector3 a = vertices[triangles[index]];
            Vector3 b = vertices[triangles[index + 1]];
            Vector3 c = vertices[triangles[index + 2]];
            Vector3 normal = Vector3.Cross(b - a, c - a);
            Assert.Greater(normal.magnitude, 0);
            normal.Normalize();
            if (Vector3.Dot(normal, interior - a) > 0) normal = -normal;
            foreach (Vector3 point in original)
                outside = Mathf.Max(outside, Vector3.Dot(normal, point - a));
        }
        Assert.LessOrEqual(outside, .000001f);
    }
}
