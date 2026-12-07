using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public class ObstacleLayoutPlannerTests
{
    static Type Runtime(string name) =>
        Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);

    static readonly Type PlannerType = Runtime("ObstacleLayoutPlanner");
    static readonly Type GridMapType = PlannerType.GetNestedType("GridMap");
    static readonly Type KeyPointType = PlannerType.GetNestedType("KeyPoint");
    static readonly Type SpecType = PlannerType.GetNestedType("ObstacleSpec");
    static readonly Type PlacementType = PlannerType.GetNestedType("ObstaclePlacement");
    static readonly Type SettingsType = PlannerType.GetNestedType("Settings");
    static readonly Type MovableType = Runtime("MovableObstacleItem");
    static readonly Type RuntimeControllerType = Runtime("CompetitionRuntimeController");
    static readonly Type CatalogType = Runtime("StoredMapCatalog");
    static readonly Type ObstaclePublisherType = Runtime("UnityPhysicsObstaclePublisher");

    static object Field(object target, string name) => target.GetType().GetField(name).GetValue(target);
    static T Prop<T>(object target, string name) => (T)target.GetType().GetProperty(name).GetValue(target);

    static object MakeGrid(int width, int height, float resolution, float originRosX, float originRosY, bool[] occupied) =>
        Activator.CreateInstance(GridMapType, width, height, resolution, originRosX, originRosY, occupied);

    static object MakeKeyPoint(string name, float ux, float uz, float keepOut) =>
        Activator.CreateInstance(KeyPointType, name, ux, uz, keepOut);

    static object MakeSpec(
        string id,
        Vector3 basePos,
        Vector2 halfExtents,
        Vector2 xRange,
        Vector2 zRange,
        bool allowYaw = true,
        float clearanceRadius = 0f,
        Vector2 centerOffset = default,
        float baseBoxYawRad = 0f) =>
        Activator.CreateInstance(
            SpecType,
            id,
            basePos,
            halfExtents,
            xRange,
            zRange,
            allowYaw,
            clearanceRadius,
            centerOffset,
            baseBoxYawRad);

    static object MakePlacement(string id, Vector3 pos, float deltaYawDeg, float movedDist) =>
        Activator.CreateInstance(PlacementType, id, pos, deltaYawDeg, movedDist);

    static Array TypedArray(Type elementType, params object[] items)
    {
        Array array = Array.CreateInstance(elementType, items.Length);
        for (int i = 0; i < items.Length; i++)
            array.SetValue(items[i], i);
        return array;
    }

    static object Plan(object grid, Array specs, Array keyPoints, uint seed, object settings = null) =>
        PlannerType.GetMethod("Plan").Invoke(null, new object[] { grid, specs, keyPoints, seed, settings });

    static bool CheckReachability(
        object grid,
        Array specs,
        Array placements,
        Array keyPoints,
        float inflationRadius = 0.45f,
        float rasterSafetyMargin = 0.02f,
        float anchorTolerance = 0.50f) =>
        (bool)PlannerType.GetMethod("CheckReachability").Invoke(
            null,
            new object[] { grid, specs, placements, keyPoints, inflationRadius, rasterSafetyMargin, anchorTolerance });

    static void SetCell(bool[] occupied, int width, int height, float res, float originRosX, float originRosY, float ux, float uz)
    {
        int col = Mathf.FloorToInt((uz - originRosX) / res);
        int row = Mathf.FloorToInt((-ux - originRosY) / res);
        if (col >= 0 && col < width && row >= 0 && row < height)
            occupied[row * width + col] = true;
    }

    static object LoadPackagedElderCareGrid()
    {
        string mapsDir = Path.Combine(Application.streamingAssetsPath, "AimdkMaps");
        object catalog = Activator.CreateInstance(CatalogType, mapsDir);
        object map = CatalogType.GetMethod("FindByName").Invoke(catalog, new object[] { "eldercare" });
        Assert.IsNotNull(map, "Packaged eldercare map missing.");
        return GridMapType.GetMethod("FromStoredMap").Invoke(null, new object[] { map });
    }

    [Test]
    public void BaselineSeedFortyTwoKeepsExactOriginalPositionsAndZeroYaw()
    {
        bool[] occupied = new bool[60 * 60];
        object grid = MakeGrid(60, 60, 0.05f, -1.5f, -1.5f, occupied);
        Vector3 baseA = new Vector3(-0.5f, 0.47f, -0.2f);
        Vector3 baseB = new Vector3(0.4f, 0.01f, 0.3f);
        Array specs = TypedArray(
            SpecType,
            MakeSpec("chair_0", baseA, new Vector2(0.22f, 0.25f), new Vector2(-1.2f, 1.2f), new Vector2(-1.2f, 1.2f)),
            MakeSpec("trashcan_0", baseB, new Vector2(0.14f, 0.10f), new Vector2(-1.2f, 1.2f), new Vector2(-1.2f, 1.2f)));
        Array keyPoints = TypedArray(
            KeyPointType,
            MakeKeyPoint("start", -1.0f, 0.0f, 0.4f),
            MakeKeyPoint("goal", 1.0f, 0.0f, 0.4f));

        object result = Plan(grid, specs, keyPoints, 42u);
        Assert.IsTrue(Prop<bool>(result, "Valid"));
        Assert.IsTrue(Prop<bool>(result, "IsBaseline"));
        Assert.AreEqual(0, Prop<int>(result, "AttemptCount"));
        IList placements = (IList)Prop<object>(result, "Placements");
        Assert.AreEqual(2, placements.Count);
        Assert.AreEqual(baseA, (Vector3)Field(placements[0], "PositionUnity"));
        Assert.AreEqual(0f, (float)Field(placements[0], "DeltaYawDegrees"));
        Assert.AreEqual(baseB, (Vector3)Field(placements[1], "PositionUnity"));
        Assert.AreEqual(0f, (float)Field(placements[1], "DeltaYawDegrees"));
    }

    [Test]
    public void CheckReachabilityRejectsBlockedCorridorAndAcceptsOpenBypass()
    {
        // Build a 4m x 4m room with a central dividing wall at ux = 0 containing a 1.3m doorway (uz in [-0.65, +0.65]).
        int w = 80, h = 80;
        float res = 0.05f, ox = -2f, oy = -2f;
        bool[] occ = new bool[w * h];
        for (int i = 0; i < w; i++)
        {
            occ[i] = occ[(h - 1) * w + i] = true;
            occ[i * w] = occ[i * w + (w - 1)] = true;
        }
        for (float uz = -2f; uz <= 2f; uz += 0.025f)
        {
            if (Mathf.Abs(uz) > 0.65f)
                SetCell(occ, w, h, res, ox, oy, 0f, uz);
        }

        object grid = MakeGrid(w, h, res, ox, oy, occ);
        Array keyPoints = TypedArray(
            KeyPointType,
            MakeKeyPoint("start", -1.2f, 0f, 0.4f),
            MakeKeyPoint("goal", 1.2f, 0f, 0.4f));
        Array specs = TypedArray(
            SpecType,
            MakeSpec("blocker", new Vector3(0f, 0f, -1.2f), new Vector2(0.25f, 0.25f),
                new Vector2(-1.5f, 1.5f), new Vector2(-1.5f, 1.5f)));

        // Open doorway passes with 0.45 m inflation (1.30 m > 2 * 0.45 m).
        Array openPlacement = TypedArray(
            PlacementType,
            MakePlacement("blocker", new Vector3(-0.8f, 0f, -1.2f), 0f, 0.8f));
        Assert.IsTrue(CheckReachability(grid, specs, openPlacement, keyPoints, 0.45f));

        // Plugging doorway center at (0, 0) reduces each side gap to 0.40 m < 2 * 0.45 m -> must reject.
        Array blockedPlacement = TypedArray(
            PlacementType,
            MakePlacement("blocker", new Vector3(0f, 0f, 0f), 0f, 1.2f));
        Assert.IsFalse(CheckReachability(grid, specs, blockedPlacement, keyPoints, 0.45f));
    }

    [Test]
    public void CheckReachabilityRejectsGoalAcrossThinWallEvenWithinTolerance()
    {
        // Thin sealed wall at ux = 0 separates start (-0.8, 0) and goal (+0.15, 0).
        // Even though anchorTolerance = 0.80 m crosses ux = 0, line-of-sight guard must reject.
        int w = 80, h = 80;
        float res = 0.05f, ox = -2f, oy = -2f;
        bool[] occ = new bool[w * h];
        for (float uz = -2f; uz <= 2f; uz += 0.025f)
            SetCell(occ, w, h, res, ox, oy, 0f, uz);

        object grid = MakeGrid(w, h, res, ox, oy, occ);
        Array keyPoints = TypedArray(
            KeyPointType,
            MakeKeyPoint("start", -1.0f, 0f, 0.3f),
            MakeKeyPoint("goal", 0.15f, 0f, 0.3f));

        Assert.IsFalse(CheckReachability(
            grid,
            TypedArray(SpecType),
            TypedArray(PlacementType),
            keyPoints,
            inflationRadius: 0.45f,
            anchorTolerance: 0.80f));
    }

    [Test]
    public void ImpossibleSingleChokepointReturnsInvalidAndRevertsToBaseline()
    {
        // Corridor width is 1.10 m (uz in [-0.55, +0.55]); obstacle is forced inside doorway ux in [-0.05, 0.05], uz in [-0.05, 0.05].
        int w = 80, h = 80;
        float res = 0.05f, ox = -2f, oy = -2f;
        bool[] occ = new bool[w * h];
        for (float ux = -2f; ux <= 2f; ux += 0.025f)
        {
            SetCell(occ, w, h, res, ox, oy, ux, -0.58f);
            SetCell(occ, w, h, res, ox, oy, ux, 0.58f);
        }

        object grid = MakeGrid(w, h, res, ox, oy, occ);
        Vector3 original = new Vector3(-1.3f, 0.47f, 0.0f);
        Array specs = TypedArray(
            SpecType,
            MakeSpec("chair_0", original, new Vector2(0.22f, 0.22f),
                new Vector2(-0.05f, 0.05f), new Vector2(-0.05f, 0.05f)));
        Array keyPoints = TypedArray(
            KeyPointType,
            MakeKeyPoint("start", -1.3f, 0f, 0.4f),
            MakeKeyPoint("goal", 1.3f, 0f, 0.4f));
        object settings = Activator.CreateInstance(SettingsType);
        SettingsType.GetField("MaxAttempts").SetValue(settings, 12);

        object result = Plan(grid, specs, keyPoints, 99u, settings);
        Assert.IsFalse(Prop<bool>(result, "Valid"));
        Assert.AreEqual(12, Prop<int>(result, "AttemptCount"));
        Assert.IsNotEmpty(Prop<string>(result, "FailureReason"));
        IList placements = (IList)Prop<object>(result, "Placements");
        Assert.AreEqual(original, (Vector3)Field(placements[0], "PositionUnity"));
        Assert.AreEqual(0f, (float)Field(placements[0], "DeltaYawDegrees"));
    }

    [Test]
    public void NonBaselineSeedsAreReproducibleDistinctAndRespectConstraintsOnPackagedElderCareMap()
    {
        object grid = LoadPackagedElderCareGrid();
        Array specs = TypedArray(
            SpecType,
            MakeSpec("chair_0", new Vector3(-1.179f, 0.470f, -0.367f), new Vector2(0.227f, 0.259f),
                new Vector2(-2.25f, 2.25f), new Vector2(-1.30f, 1.30f)),
            MakeSpec("laundry_basket_0", new Vector3(0.332f, 0.018f, -1.152f), new Vector2(0.182f, 0.182f),
                new Vector2(-2.25f, 2.25f), new Vector2(-1.30f, 1.30f)),
            MakeSpec("trashcan_0", new Vector3(-0.087f, 0.006f, 0.017f), new Vector2(0.136f, 0.098f),
                new Vector2(-2.25f, 2.25f), new Vector2(-1.30f, 1.30f)),
            MakeSpec("trashcan_1", new Vector3(1.286f, 0.006f, -0.347f), new Vector2(0.136f, 0.098f),
                new Vector2(-2.25f, 2.25f), new Vector2(-1.30f, 1.30f)));
        Array keyPoints = (Array)PlannerType.GetMethod("DefaultElderCareKeyPoints")
            .Invoke(null, new object[] { new Vector3(-1.743f, 0.7f, 0.508f) });

        uint[] testSeeds = { 1u, 7u, 13u, 24u, 77u, 100u, 123u, 256u, 512u, 999u, 1024u, 2026u, 31415u, 65535u, 77777u, 99999u };
        Vector3[] previousChairPositions = new Vector3[testSeeds.Length];

        for (int s = 0; s < testSeeds.Length; s++)
        {
            uint seed = testSeeds[s];
            object first = Plan(grid, specs, keyPoints, seed);
            object second = Plan(grid, specs, keyPoints, seed);
            Assert.IsTrue(Prop<bool>(first, "Valid"), $"Seed {seed} failed: {Prop<string>(first, "FailureReason")}");
            Assert.IsFalse(Prop<bool>(first, "IsBaseline"));
            Assert.GreaterOrEqual(Prop<int>(first, "AttemptCount"), 1);

            IList p1 = (IList)Prop<object>(first, "Placements");
            IList p2 = (IList)Prop<object>(second, "Placements");
            Assert.AreEqual(4, p1.Count);
            Array typedPlacements = TypedArray(PlacementType, p1[0], p1[1], p1[2], p1[3]);
            Assert.IsTrue(CheckReachability(grid, specs, typedPlacements, keyPoints, 0.45f),
                $"Seed {seed} must pass independent inflated BFS reachability check.");

            for (int i = 0; i < 4; i++)
            {
                Vector3 pos1 = (Vector3)Field(p1[i], "PositionUnity");
                Vector3 pos2 = (Vector3)Field(p2[i], "PositionUnity");
                Assert.AreEqual(pos1, pos2, $"Seed {seed} obstacle {i} is not reproducible.");
                Assert.AreEqual((float)Field(p1[i], "DeltaYawDegrees"), (float)Field(p2[i], "DeltaYawDegrees"));

                object specI = specs.GetValue(i);
                Vector3 basePos = (Vector3)Field(specI, "BasePosition");
                float radI = (float)Field(specI, "ClearanceRadiusM");
                Assert.AreEqual(basePos.y, pos1.y, 1e-5f, "Vertical Y height must stay unchanged.");
                float moved = Vector2.Distance(new Vector2(pos1.x, pos1.z), new Vector2(basePos.x, basePos.z));
                Assert.GreaterOrEqual(moved, 0.25f - 1e-4f, $"Seed {seed} obstacle {i} barely moved.");

                for (int k = 0; k < keyPoints.Length; k++)
                {
                    object kp = keyPoints.GetValue(k);
                    float distKp = Vector2.Distance(
                        new Vector2(pos1.x, pos1.z),
                        new Vector2((float)Field(kp, "UnityX"), (float)Field(kp, "UnityZ")));
                    float minKp = (float)Field(kp, "KeepOutRadiusM") + radI;
                    Assert.GreaterOrEqual(distKp, minKp - 1e-4f,
                        $"Seed {seed} obstacle {i} violated keep-out zone {Field(kp, "Name")}.");
                }

                for (int j = i + 1; j < 4; j++)
                {
                    Vector3 posJ = (Vector3)Field(p1[j], "PositionUnity");
                    float radJ = (float)Field(specs.GetValue(j), "ClearanceRadiusM");
                    float sep = Vector2.Distance(new Vector2(pos1.x, pos1.z), new Vector2(posJ.x, posJ.z));
                    Assert.GreaterOrEqual(sep, radI + radJ + 0.10f - 1e-4f,
                        $"Seed {seed} obstacles {i} and {j} overlap or lack 0.10 m margin.");
                }
            }

            previousChairPositions[s] = (Vector3)Field(p1[0], "PositionUnity");
        }

        // Confirm seeds actually produce diverse layouts rather than collapsing to one pose.
        int distinctPairs = 0;
        for (int i = 1; i < previousChairPositions.Length; i++)
        {
            if (Vector3.Distance(previousChairPositions[i], previousChairPositions[0]) > 0.15f)
                distinctPairs++;
        }
        Assert.GreaterOrEqual(distinctPairs, testSeeds.Length - 2);
    }

    [Test]
    public void SavedSceneMovableObstaclesAreConfiguredNonStaticAndExcludedFromStaticMap()
    {
        Scene scene = EditorSceneManager.OpenScene("Assets/Scenes/ElderCareSimulation.unity", OpenSceneMode.Single);
        var foundIds = new HashSet<string>(StringComparer.Ordinal);
        foreach (GameObject root in scene.GetRootGameObjects())
        {
            foreach (Component obstacle in root.GetComponentsInChildren(MovableType, true))
            {
                string id = Prop<string>(obstacle, "EffectiveId");
                Assert.IsTrue(foundIds.Add(id), "Duplicate MovableObstacleItem id: " + id);
                var parts = (IEnumerable<Transform>)MovableType.GetMethod("CollectHierarchyTransforms")
                    .Invoke(obstacle, null);
                foreach (Transform part in parts)
                {
                    StaticEditorFlags flags = GameObjectUtility.GetStaticEditorFlags(part.gameObject);
                    Assert.AreEqual(0, (int)(flags & StaticEditorFlags.BatchingStatic),
                        $"Movable obstacle part '{part.name}' must not have BatchingStatic enabled.");
                    Assert.IsFalse(part.gameObject.isStatic,
                        $"Movable obstacle part '{part.name}' must not be marked static.");
                }
            }

            foreach (Transform child in root.GetComponentsInChildren<Transform>(true))
            {
                if (child.name == "Chair (1)")
                {
                    Assert.IsNull(child.GetComponent(MovableType),
                        "Chair (1) supports seated santa inside the walled alcove and must remain fixed.");
                }
            }
        }

        CollectionAssert.AreEquivalent(
            new[] { "chair_0", "trashcan_0", "trashcan_1", "laundry_basket_0" },
            foundIds);

        Component publisher = UnityEngine.Object.FindObjectOfType(ObstaclePublisherType, true) as Component;
        Assert.IsNotNull(publisher);
        Assert.AreEqual(360, (int)Field(publisher, "horizontalSamples"));
        float[] heights = (float[])Field(publisher, "sampleHeightOffsets");
        Assert.IsTrue(Array.Exists(heights, h => Mathf.Abs(h - (-0.55f)) < 1e-4f),
            "Obstacle publisher should include a low -0.55 m ray for short trash cans.");

        // Verify the 4 dynamic obstacles were removed from the baked static skeleton map
        // while Chair (1) and fixed tables remain occupied.
        object grid = LoadPackagedElderCareGrid();
        bool[] occ = (bool[])Field(grid, "Occupied");
        MethodInfo toCell = GridMapType.GetMethod("UnityToCell");
        int width = (int)Field(grid, "Width");

        bool IsOccupied(float ux, float uz)
        {
            object[] args = { ux, uz, 0, 0 };
            toCell.Invoke(grid, args);
            return occ[(int)args[3] * width + (int)args[2]];
        }

        Assert.IsFalse(IsOccupied(-1.179f, -0.367f), "Old Chair ghost still baked into static map.");
        Assert.IsFalse(IsOccupied(-0.087f, 0.017f), "Old TrashCan ghost still baked into static map.");
        Assert.IsFalse(IsOccupied(1.286f, -0.347f), "Old TrashCan (1) ghost still baked into static map.");
        Assert.IsFalse(IsOccupied(0.332f, -1.152f), "Old LaundryBasket ghost still baked into static map.");
        Assert.IsTrue(IsOccupied(-1.758f, 1.278f), "Fixed Chair (1) beneath santa must stay in static map.");
        Assert.IsTrue(IsOccupied(2.387f, 0.500f), "Fixed Table must stay in static map.");
        Assert.IsTrue(IsOccupied(1.750f, 1.387f), "Fixed Table1 must stay in static map.");
        Assert.IsTrue(IsOccupied(1.750f, -0.381f), "Fixed Table2 must stay in static map.");
    }

    [Test]
    public void LinkedSiblingPartsMoveRigidlyAroundWorldUpWithoutTiltingZUpFbxProps()
    {
        var host = new GameObject("RuntimeObstacleHost");
        var root = new GameObject("TrashCanRoot");
        var lid = new GameObject("TrashCanLid");
        try
        {
            host.SetActive(false);
            // Z-up FBX style rotation where local +Z points world +Y.
            Quaternion zUpRot = new Quaternion(-0.33960873f, 0.6202144f, 0.6202144f, 0.33960873f).normalized;
            Vector3 rootBase = new Vector3(-0.087f, 0.006f, 0.017f);
            Vector3 lidOffset = new Vector3(0.05f, 0.12f, -0.04f);
            root.transform.SetPositionAndRotation(rootBase, zUpRot);
            lid.transform.SetPositionAndRotation(rootBase + lidOffset, zUpRot);
            BoxCollider box = root.AddComponent<BoxCollider>();
            box.size = new Vector3(0.20f, 0.20f, 0.29f);
            box.center = new Vector3(0f, 0f, 0.145f);
            Component movable = root.AddComponent(MovableType);
            MovableType.GetField("obstacleId").SetValue(movable, "trashcan_test");
            MovableType.GetField("linkedParts").SetValue(movable, new[] { lid.transform });

            Physics.SyncTransforms();
            object[] fpArgs = { Vector2.zero, Vector2.zero, 0f, 0f };
            MovableType.GetMethod("ComputeFootprint").Invoke(movable, fpArgs);
            Vector2 half = (Vector2)fpArgs[1];
            Assert.That(half.x, Is.EqualTo(0.10f).Within(0.01f));
            Assert.That(half.y, Is.EqualTo(0.10f).Within(0.01f));

            Component runtime = host.AddComponent(RuntimeControllerType);
            const BindingFlags priv = BindingFlags.Instance | BindingFlags.NonPublic;
            RuntimeControllerType.GetMethod("CaptureMovableObstacles", priv).Invoke(runtime, null);
            RuntimeControllerType.GetProperty("Seed").SetValue(runtime, 123u);
            RuntimeControllerType.GetField("initialAgentPosition", priv)
                .SetValue(runtime, new Vector3(-1.743f, 0.7f, 0.508f));
            RuntimeControllerType.GetMethod("ApplySeededPlacements", priv).Invoke(runtime, null);

            Assert.IsTrue(Prop<bool>(runtime, "ObstacleLayoutValid"));
            Vector3 movedRoot = root.transform.position;
            Assert.Greater(Vector3.Distance(movedRoot, rootBase), 0.25f);
            // Local +Z of the Z-up prop must still point world +Y (never tipped sideways).
            Assert.That(Vector3.Dot(root.transform.forward, Vector3.up), Is.GreaterThan(0.999f));
            Assert.That(Vector3.Dot(lid.transform.forward, Vector3.up), Is.GreaterThan(0.999f));
            // Relative distance and vertical offset between body and sibling lid remain exact.
            Assert.That(Vector3.Distance(lid.transform.position, movedRoot),
                Is.EqualTo(lidOffset.magnitude).Within(1e-4f));
            Assert.That(lid.transform.position.y - movedRoot.y,
                Is.EqualTo(lidOffset.y).Within(1e-4f));

            // Restoring seed 42 snaps both body and lid back to baseline.
            RuntimeControllerType.GetProperty("Seed").SetValue(runtime, 42u);
            RuntimeControllerType.GetMethod("ApplySeededPlacements", priv).Invoke(runtime, null);
            Assert.That(Vector3.Distance(root.transform.position, rootBase), Is.LessThan(1e-5f));
            Assert.That(Vector3.Distance(lid.transform.position, rootBase + lidOffset), Is.LessThan(1e-5f));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(host);
            UnityEngine.Object.DestroyImmediate(root);
            UnityEngine.Object.DestroyImmediate(lid);
        }
    }
}
