using System;
using System.IO;
using System.Reflection;
using System.Security.Cryptography;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

public class AimdkStoredMapTests
{
    string directory;
    object definition;
    static Type Runtime(string name) =>
        Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);
    static object Field(object value, string name) => value.GetType().GetField(name).GetValue(value);
    static T Property<T>(object value, string name) =>
        (T)value.GetType().GetProperty(name).GetValue(value);
    static object Call(object value, string method, params object[] args) =>
        value.GetType().GetMethod(method).Invoke(value, args);
    void Set(string name, object value) => definition.GetType().GetField(name).SetValue(definition, value);
    object Load() => Activator.CreateInstance(Runtime("StoredMap"), JsonUtility.ToJson(definition), directory);

    [SetUp]
    public void SetUp()
    {
        directory = Path.Combine(Path.GetTempPath(), "x02-stored-map-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        var texture = new Texture2D(2, 2, TextureFormat.RGBA32, false);
        texture.SetPixels32(new[]
        {
            new Color32(254,254,254,255), new Color32(0,0,0,255),
            new Color32(205,205,205,255), new Color32(254,254,254,255)
        });
        texture.Apply();
        byte[] png = texture.EncodeToPNG();
        UnityEngine.Object.DestroyImmediate(texture);
        File.WriteAllBytes(Path.Combine(directory, "map.png"), png);
        definition = Activator.CreateInstance(Runtime("StoredMapDefinition"));
        Set("name", "test"); Set("id", 7L); Set("version", 2L);
        Set("width", 2); Set("height", 2); Set("resolution", 0.5f);
        Set("origin", new Vector3(-1, -2, 0)); Set("image", "map.png");
        Set("cells", new[] { 0, 100, -1, 0 });
        using (SHA256 hash = SHA256.Create())
            Set("imageSha256", BitConverter.ToString(hash.ComputeHash(png)).Replace("-", "").ToLowerInvariant());
    }

    [TearDown]
    public void TearDown() => Directory.Delete(directory, true);

    [Test]
    public void MapPreservesStableIdentityAndReturnsIndependentGridCopies()
    {
        object map = Load();
        Assert.AreEqual("test", Property<string>(map, "Name"));
        Assert.AreEqual(7UL, Property<ulong>(map, "Id"));
        Assert.AreEqual(2UL, Property<ulong>(map, "Version"));
        var copy = (sbyte[])Call(map, "CopyCells");
        CollectionAssert.AreEqual(new sbyte[] { 0, 100, -1, 0 }, copy);
        copy[0] = 100;
        Assert.AreEqual(0, ((sbyte[])Call(map, "CopyCells"))[0]);
        Assert.AreEqual(7UL, Property<ulong>(Load(), "Id"));
    }

    [Test]
    public void PixelConversionUsesImageRowsCellCentresAndRotatedMapOrigin()
    {
        Set("originYaw", Mathf.PI / 2);
        object map = Load();
        Vector3 converted = (Vector3)Call(map, "PixelToMap", 1.0, 0.0);
        Assert.That(converted.x, Is.EqualTo(-1.75).Within(1e-6));
        Assert.That(converted.y, Is.EqualTo(-1.25).Within(1e-6));
        Assert.IsTrue((bool)Call(map, "IsFreePixel", 0.0, 1.0));
        Assert.IsFalse((bool)Call(map, "IsFreePixel", 1.0, 1.0));
        Assert.IsFalse((bool)Call(map, "IsFreePixel", 0.0, 0.0));
        Assert.IsFalse((bool)Call(map, "IsFreePixel", double.NaN, 1.0));
        Assert.IsFalse((bool)Call(map, "IsFreePixel", 2.0, 1.0));
    }

    [TestCase(17f, 30f, 11f)]
    [TestCase(-20f, -130f, 45f)]
    [TestCase(0f, 90f, 0f)]
    public void WorldRegistrationTransformsActualPositionAndFullOrientation(float pitch, float yaw, float roll)
    {
        Set("mapFromWorldTranslation", new Vector3(10, 20, 3));
        Set("mapFromWorldYaw", Mathf.PI / 2);
        Quaternion unityRotation = Quaternion.Euler(pitch, yaw, roll);
        object pose = Call(Load(), "WorldPose", new Vector3(2, 4, 1), unityRotation);
        object position = Field(pose, "position");
        Assert.That((double)Field(position, "x"), Is.EqualTo(12).Within(1e-5));
        Assert.That((double)Field(position, "y"), Is.EqualTo(21).Within(1e-5));
        Assert.That((double)Field(position, "z"), Is.EqualTo(7).Within(1e-5));
        object q = Field(pose, "orientation");
        Assert.That((double)Field(q, "w") * (double)Field(q, "w") +
            (double)Field(q, "x") * (double)Field(q, "x") +
            (double)Field(q, "y") * (double)Field(q, "y") +
            (double)Field(q, "z") * (double)Field(q, "z"), Is.EqualTo(1).Within(1e-6));
        var actual = new Quaternion((float)(double)Field(q, "x"), (float)(double)Field(q, "y"),
            (float)(double)Field(q, "z"), (float)(double)Field(q, "w"));
        Vector3 forward = unityRotation * Vector3.forward;
        Vector3 up = unityRotation * Vector3.up;
        Quaternion registration = Quaternion.AngleAxis(90, Vector3.forward);
        Vector3 expectedForward = registration * new Vector3(forward.z, -forward.x, forward.y);
        Vector3 expectedUp = registration * new Vector3(up.z, -up.x, up.y);
        Assert.That(Vector3.Distance(actual * Vector3.right, expectedForward), Is.LessThan(1e-5));
        Assert.That(Vector3.Distance(actual * Vector3.forward, expectedUp), Is.LessThan(1e-5));
    }

    [Test]
    public void CorruptGridDimensionsChecksumImageAndPathFailClosed()
    {
        Set("cells", new[] { 0 });
        Assert.Throws<TargetInvocationException>(() => Load());
        Set("cells", new[] { 0, 100, -1, 42 });
        Assert.Throws<TargetInvocationException>(() => Load());
        Set("cells", new[] { 0, 100, -1, 100 });
        Assert.Throws<TargetInvocationException>(() => Load(), "Valid cells but disagreeing PNG must fail.");
        Set("cells", new[] { 0, 100, -1, 0 });
        Set("width", 1); Set("height", 4);
        Assert.Throws<TargetInvocationException>(() => Load(), "PNG dimensions must match even with equal cell count.");
        Set("width", 2); Set("height", 2);
        Set("imageSha256", "corrupt");
        Assert.Throws<TargetInvocationException>(() => Load());
        Set("image", "../map.png");
        Assert.Throws<TargetInvocationException>(() => Load());
    }

    [Test]
    public void CatalogFindsByNameAndIdAndRejectsAmbiguousResources()
    {
        File.WriteAllText(Path.Combine(directory, "test.json"), JsonUtility.ToJson(definition));
        object catalog = Activator.CreateInstance(Runtime("StoredMapCatalog"), directory);
        object byName = Call(catalog, "FindByName", "test");
        Assert.AreSame(byName, Call(catalog, "FindById", 7UL));
        Assert.IsNull(Call(catalog, "FindByName", "unknown"));
        Assert.IsNull(Call(catalog, "FindById", 8UL));
        File.WriteAllText(Path.Combine(directory, "duplicate.json"), JsonUtility.ToJson(definition));
        Assert.Throws<TargetInvocationException>(() =>
            Activator.CreateInstance(Runtime("StoredMapCatalog"), directory));
        Set("name", "other");
        File.WriteAllText(Path.Combine(directory, "duplicate.json"), JsonUtility.ToJson(definition));
        Assert.Throws<TargetInvocationException>(() =>
            Activator.CreateInstance(Runtime("StoredMapCatalog"), directory), "Duplicate ID must also fail.");
    }

    [Test]
    public void PackagedMapMatchesExistingRosMapAndSurvivesReload()
    {
        string maps = Path.Combine(Application.streamingAssetsPath, "AimdkMaps");
        object catalog = Activator.CreateInstance(Runtime("StoredMapCatalog"), maps);
        object map = Call(catalog, "FindByName", "eldercare");
        Assert.AreEqual(1UL, Property<ulong>(map, "Id"));
        Assert.AreEqual(82, Property<int>(map, "Width"));
        Assert.AreEqual(122, Property<int>(map, "Height"));
        Assert.AreEqual(0.05f, Property<float>(map, "Resolution"));
        Assert.IsTrue((bool)Call(map, "IsFreePixel", 51.0, 26.0));
        object second = Call(Activator.CreateInstance(Runtime("StoredMapCatalog"), maps),
            "FindById", 1UL);
        CollectionAssert.AreEqual((sbyte[])Call(map, "CopyCells"), (sbyte[])Call(second, "CopyCells"));
    }

    [Test]
    public void ServiceQueriesPackagedMapRejectsUnknownNameAndReleasesRegistration()
    {
        Type serverType = Runtime("AimdkMapServer");
        Type connectionType = Type.GetType(
            "X02.Robotics.ROS2ZenohConnector.ROSConnection, X02.Robotics.ROS2ZenohConnector", true);
        Component existing = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
        Component connection = null;
        var host = new GameObject("Stored map service test");
        host.SetActive(false);
        Component server = host.AddComponent(serverType);
        try
        {
            MethodInfo query = serverType.GetMethod("Query");
            object request = Activator.CreateInstance(query.GetParameters()[0].ParameterType);
            request.GetType().GetField("map_name").SetValue(request, "eldercare");
            Assert.AreEqual(2UL, Field(query.Invoke(server, new[] { request }), "code"));
            Call(server, "RegisterTransport");
            Call(server, "RegisterTransport");
            object response = query.Invoke(server, new[] { request });
            Assert.AreEqual(0UL, Field(response, "code"));
            Assert.AreEqual(1UL, Field(response, "map_id"));
            Assert.AreEqual(82 * 122, ((sbyte[])Field(response, "data")).Length);
            Assert.IsTrue(File.Exists((string)Field(response, "map_path")));
            foreach (string field in new[] { "navi_points", "qr_points", "hr_points", "paths", "regions" })
                Assert.AreEqual(0, ((Array)Field(response, field)).Length);
            ((sbyte[])Field(response, "data"))[0] = 37;
            Assert.AreNotEqual(37, ((sbyte[])Field(query.Invoke(server, new[] { request }), "data"))[0]);
            request.GetType().GetField("map_name").SetValue(request, "unknown");
            response = query.Invoke(server, new[] { request });
            Assert.AreEqual(1UL, Field(response, "code"));
            Assert.AreEqual(0UL, Field(response, "map_id"));
            Assert.AreEqual(0, ((Array)Field(response, "data")).Length);
            connection = UnityEngine.Object.FindFirstObjectByType(connectionType) as Component;
            object topic = connectionType.GetMethod("GetTopic").Invoke(connection,
                new object[] { "/aimdk_5Fmsgs/srv/GetStoredMapByName" });
            Assert.IsTrue(Property<bool>(topic, "IsUnityService"));
            Call(server, "ReleaseTransport");
            Assert.IsFalse(Property<bool>(topic, "IsUnityService"));
            Call(server, "RegisterTransport");
            Assert.IsTrue(Property<bool>(topic, "IsUnityService"));
            request.GetType().GetField("map_name").SetValue(request, "eldercare");
            File.WriteAllText(Path.Combine(directory, "corrupt.json"), "{}");
            LogAssert.Expect(LogType.Error, "AIMDK stored map catalog unavailable: Invalid stored map metadata or cell count.");
            serverType.GetMethod("LoadCatalog", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(server, new object[] { directory });
            Assert.IsTrue(Property<bool>(topic, "IsUnityService"), "A corrupt catalog must leave the endpoint available.");
            response = query.Invoke(server, new[] { request });
            Assert.AreEqual(2UL, Field(response, "code"));
            Assert.AreEqual(0UL, Field(response, "map_id"));
            Assert.AreEqual(0, ((Array)Field(response, "data")).Length);
            var duplicateHost = new GameObject("Duplicate stored map server test");
            duplicateHost.SetActive(false);
            try
            {
                Component duplicate = duplicateHost.AddComponent(serverType);
                var error = Assert.Throws<TargetInvocationException>(() => Call(duplicate, "RegisterTransport"));
                Assert.IsInstanceOf<InvalidOperationException>(error.InnerException);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(duplicateHost);
            }
            Assert.IsTrue(Property<bool>(topic, "IsUnityService"),
                "Destroying an unregistered duplicate must not release the live owner's service.");
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            if (existing == null && connection != null) UnityEngine.Object.DestroyImmediate(connection.gameObject);
        }
    }
}
