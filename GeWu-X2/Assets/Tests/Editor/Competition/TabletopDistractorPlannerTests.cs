using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class TabletopDistractorPlannerTests
{
    static Type Runtime(string name) =>
        Type.GetType("NavigationSimulation." + name + ", Assembly-CSharp", true);

    static readonly Type PlannerType = Runtime("TabletopDistractorPlanner");
    static readonly Type TableSurfaceType = PlannerType.GetNestedType("TableSurface");
    static readonly Type FootprintType = PlannerType.GetNestedType("Footprint2D");
    static readonly Type UpstreamSceneType = Runtime("UpstreamTestScene");

    static object Field(object target, string name) => target.GetType().GetField(name).GetValue(target);

    static Array DefaultTables()
    {
        object settings = UpstreamSceneType.GetProperty("Settings").GetValue(null);
        object rawTables = settings.GetType().GetField("tables").GetValue(settings);
        return (Array)PlannerType.GetMethod("BuildElderCareTables")
            .Invoke(null, new object[] { rawTables, 0f });
    }

    static object TypicalTargets()
    {
        Type listType = typeof(List<>).MakeGenericType(FootprintType);
        IList list = (IList)Activator.CreateInstance(listType);
        list.Add(Activator.CreateInstance(FootprintType, 2.373f, 0.313f, 0.040f, 0.040f)); // cup
        list.Add(Activator.CreateInstance(FootprintType, 2.387f, 0.653f, 0.030f, 0.030f)); // medicinebottle
        list.Add(Activator.CreateInstance(FootprintType, 1.881f, -0.444f, 0.045f, 0.030f)); // medicinebox
        list.Add(Activator.CreateInstance(FootprintType, 1.760f, 1.334f, 0.038f, 0.038f)); // milk
        return list;
    }

    static IList Plan(Array tables, object specs, object targets, uint seed)
    {
        MethodInfo plan = PlannerType.GetMethod("Plan");
        return (IList)plan.Invoke(null, new object[]
        {
            tables,
            specs,
            targets,
            seed,
            0.015f,
            0.065f,
            0.035f
        });
    }

    [Test]
    public void PlannerPlacesDistractorsOnAllThreeTablesWithinBoundsAndClearOfTargets()
    {
        Array tables = DefaultTables();
        object specs = PlannerType.GetMethod("DefaultElderCareSpecs").Invoke(null, null);
        IList targets = (IList)TypicalTargets();

        uint[] seeds = { 42u, 7u, 123u, 2026u };
        foreach (uint seed in seeds)
        {
            IList placements = Plan(tables, specs, targets, seed);
            Assert.That(placements.Count, Is.GreaterThanOrEqualTo(3),
                $"Expected distractors across all workstations for seed={seed}");

            var tablesCovered = new HashSet<int>();
            foreach (object item in placements)
            {
                object spec = Field(item, "Spec");
                int tableIndex = (int)Field(spec, "TableIndex");
                Vector3 size = (Vector3)Field(spec, "SizeMeters");
                string id = (string)Field(spec, "Id");
                Vector3 pos = (Vector3)Field(item, "PositionUnity");

                tablesCovered.Add(tableIndex);
                object table = tables.GetValue(tableIndex);
                float centerX = (float)Field(table, "CenterX");
                float centerZ = (float)Field(table, "CenterZ");
                float halfX = (float)Field(table, "HalfSizeX");
                float halfZ = (float)Field(table, "HalfSizeZ");
                float topY = (float)Field(table, "TopY");

                float bottomY = pos.y - size.y * 0.5f;
                Assert.That(bottomY, Is.EqualTo(topY).Within(1e-4f));
                Assert.That(Mathf.Abs(pos.x - centerX), Is.LessThanOrEqualTo(halfX));
                Assert.That(Mathf.Abs(pos.z - centerZ), Is.LessThanOrEqualTo(halfZ));

                foreach (object target in targets)
                {
                    float tx = (float)Field(target, "CenterX");
                    float tz = (float)Field(target, "CenterZ");
                    float dx = Mathf.Abs(pos.x - tx);
                    float dz = Mathf.Abs(pos.z - tz);
                    Assert.That(Mathf.Max(dx, dz), Is.GreaterThan(0.08f),
                        $"Distractor {id} too close to target for seed={seed}");
                }
            }

            Assert.That(tablesCovered, Is.EquivalentTo(new[] { 0, 1, 2 }),
                $"All 3 tables must have at least one distractor for seed={seed}");
        }
    }

    [Test]
    public void PlannerIsDeterministicPerSeedAndVariesAcrossSeeds()
    {
        Array tables = DefaultTables();
        object specs = PlannerType.GetMethod("DefaultElderCareSpecs").Invoke(null, null);
        object targets = TypicalTargets();

        IList a1 = Plan(tables, specs, targets, 7u);
        IList a2 = Plan(tables, specs, targets, 7u);
        IList b = Plan(tables, specs, targets, 123u);

        Assert.That(a1.Count, Is.EqualTo(a2.Count));
        for (int i = 0; i < a1.Count; i++)
        {
            Assert.That(Field(Field(a1[i], "Spec"), "Id"), Is.EqualTo(Field(Field(a2[i], "Spec"), "Id")));
            Assert.That((Vector3)Field(a1[i], "PositionUnity"),
                Is.EqualTo((Vector3)Field(a2[i], "PositionUnity")));
            Assert.That((float)Field(a1[i], "YawDegrees"),
                Is.EqualTo((float)Field(a2[i], "YawDegrees")));
        }

        bool moved = false;
        int shared = Mathf.Min(a1.Count, b.Count);
        for (int i = 0; i < shared; i++)
        {
            if (Vector3.Distance((Vector3)Field(a1[i], "PositionUnity"),
                (Vector3)Field(b[i], "PositionUnity")) > 0.005f)
                moved = true;
        }
        Assert.That(moved, Is.True, "Different seeds should generate distinct distractor positions");
    }
}
