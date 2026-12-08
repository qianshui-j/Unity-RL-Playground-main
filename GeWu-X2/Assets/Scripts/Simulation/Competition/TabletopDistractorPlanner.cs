using System;
using System.Collections.Generic;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>
    /// Deterministic seeded layout generator for non-target tabletop distractors.
    /// Ensures distractors stay inside table bounds, keep collision-free clearance
    /// from target items, and leave each target's front approach corridor unobstructed.
    /// </summary>
    public static class TabletopDistractorPlanner
    {
        public enum ShapeKind
        {
            Box,
            Cylinder
        }

        public readonly struct TableSurface
        {
            public readonly int TableIndex;
            public readonly float CenterX;
            public readonly float CenterZ;
            public readonly float HalfSizeX;
            public readonly float HalfSizeZ;
            public readonly float TopY;
            // Unit 2D vector pointing from table center toward the robot's docking side.
            public readonly float ApproachDirX;
            public readonly float ApproachDirZ;

            public TableSurface(
                int tableIndex,
                float centerX,
                float centerZ,
                float halfSizeX,
                float halfSizeZ,
                float topY,
                float approachDirX,
                float approachDirZ)
            {
                TableIndex = tableIndex;
                CenterX = centerX;
                CenterZ = centerZ;
                HalfSizeX = halfSizeX;
                HalfSizeZ = halfSizeZ;
                TopY = topY;
                ApproachDirX = approachDirX;
                ApproachDirZ = approachDirZ;
            }
        }

        public readonly struct Footprint2D
        {
            public readonly float CenterX;
            public readonly float CenterZ;
            public readonly float HalfExtentX;
            public readonly float HalfExtentZ;

            public Footprint2D(float centerX, float centerZ, float halfExtentX, float halfExtentZ)
            {
                CenterX = centerX;
                CenterZ = centerZ;
                HalfExtentX = halfExtentX;
                HalfExtentZ = halfExtentZ;
            }
        }

        public readonly struct DistractorSpec
        {
            public readonly string Id;
            public readonly int TableIndex;
            public readonly ShapeKind Shape;
            public readonly Vector3 SizeMeters;
            public readonly Color Color;
            public readonly float MassKg;

            public DistractorSpec(
                string id,
                int tableIndex,
                ShapeKind shape,
                Vector3 sizeMeters,
                Color color,
                float massKg = 0.25f)
            {
                Id = id;
                TableIndex = tableIndex;
                Shape = shape;
                SizeMeters = sizeMeters;
                Color = color;
                MassKg = massKg;
            }
        }

        public readonly struct DistractorPlacement
        {
            public readonly DistractorSpec Spec;
            public readonly Vector3 PositionUnity;
            public readonly float YawDegrees;

            public DistractorPlacement(DistractorSpec spec, Vector3 positionUnity, float yawDegrees)
            {
                Spec = spec;
                PositionUnity = positionUnity;
                YawDegrees = yawDegrees;
            }
        }

        public const float DefaultEdgeMarginM = 0.015f;
        public const float DefaultTargetClearanceM = 0.065f;
        public const float DefaultDistractorClearanceM = 0.035f;
        public const float DefaultCorridorHalfWidthM = 0.065f;
        public const int MaxAttemptsPerItem = 96;

        public static TableSurface[] BuildElderCareTables(
            UpstreamTestScene.Table[] tables,
            float supportRaiseM)
        {
            if (tables == null || tables.Length == 0)
                return Array.Empty<TableSurface>();

            var result = new TableSurface[tables.Length];
            for (int i = 0; i < tables.Length; i++)
            {
                UpstreamTestScene.Table table = tables[i];
                // ROS FLU -> Unity mapping: Unity (-y, z, x).
                float centerX = -table.center[1];
                float centerZ = table.center[0];
                float halfX = table.size[1] * 0.5f;
                float halfZ = table.size[0] * 0.5f;
                float topY = table.center[2] + table.size[2] * 0.5f + supportRaiseM;

                // Determine which side the robot docks at for each workstation.
                float dirX = 0f;
                float dirZ = 0f;
                if (halfX >= halfZ)
                {
                    // Long axis along Unity X (medicinebox at Z < 0, milk at Z > 0).
                    dirZ = centerZ < 0f ? 1f : -1f;
                }
                else
                {
                    // Long axis along Unity Z (cup & medicinebottle table at X > 2).
                    dirX = -1f;
                }

                result[i] = new TableSurface(i, centerX, centerZ, halfX, halfZ, topY, dirX, dirZ);
            }
            return result;
        }

        public static DistractorSpec[] DefaultElderCareSpecs()
        {
            return new[]
            {
                // Table 0: medicinebox table (open space on low-X end)
                new DistractorSpec(
                    "distractor_box_book",
                    0,
                    ShapeKind.Box,
                    new Vector3(0.095f, 0.032f, 0.075f),
                    new Color(0.18f, 0.34f, 0.62f)),
                new DistractorSpec(
                    "distractor_box_can",
                    0,
                    ShapeKind.Cylinder,
                    new Vector3(0.054f, 0.092f, 0.054f),
                    new Color(0.16f, 0.56f, 0.54f)),
                // Table 1: milk table (open space on both X ends)
                new DistractorSpec(
                    "distractor_milk_mug",
                    1,
                    ShapeKind.Cylinder,
                    new Vector3(0.058f, 0.088f, 0.058f),
                    new Color(0.72f, 0.22f, 0.25f)),
                new DistractorSpec(
                    "distractor_milk_case",
                    1,
                    ShapeKind.Box,
                    new Vector3(0.088f, 0.042f, 0.068f),
                    new Color(0.28f, 0.54f, 0.33f)),
                // Table 2: cup + medicinebottle table (space between cup and bottle)
                new DistractorSpec(
                    "distractor_cup_can",
                    2,
                    ShapeKind.Cylinder,
                    new Vector3(0.052f, 0.082f, 0.052f),
                    new Color(0.24f, 0.42f, 0.68f)),
                new DistractorSpec(
                    "distractor_cup_coaster",
                    2,
                    ShapeKind.Box,
                    new Vector3(0.064f, 0.030f, 0.064f),
                    new Color(0.62f, 0.44f, 0.26f)),
            };
        }

        public static List<DistractorPlacement> Plan(
            TableSurface[] tables,
            DistractorSpec[] specs,
            IReadOnlyList<Footprint2D> targetFootprints,
            uint seed,
            float edgeMarginM = DefaultEdgeMarginM,
            float targetClearanceM = DefaultTargetClearanceM,
            float distractorClearanceM = DefaultDistractorClearanceM)
        {
            var placements = new List<DistractorPlacement>();
            if (tables == null || specs == null || tables.Length == 0 || specs.Length == 0)
                return placements;

            var placedFootprintsByTable = new Dictionary<int, List<Footprint2D>>();

            for (int specIndex = 0; specIndex < specs.Length; specIndex++)
            {
                DistractorSpec spec = specs[specIndex];
                if (spec.TableIndex < 0 || spec.TableIndex >= tables.Length)
                    continue;
                TableSurface table = tables[spec.TableIndex];

                if (!placedFootprintsByTable.TryGetValue(spec.TableIndex, out List<Footprint2D> tablePlaced))
                {
                    tablePlaced = new List<Footprint2D>();
                    placedFootprintsByTable[spec.TableIndex] = tablePlaced;
                }

                // Collect targets belonging to this table.
                var tableTargets = new List<Footprint2D>();
                if (targetFootprints != null)
                {
                    for (int t = 0; t < targetFootprints.Count; t++)
                    {
                        Footprint2D fp = targetFootprints[t];
                        if (Mathf.Abs(fp.CenterX - table.CenterX) <= table.HalfSizeX + 0.05f &&
                            Mathf.Abs(fp.CenterZ - table.CenterZ) <= table.HalfSizeZ + 0.05f)
                        {
                            tableTargets.Add(fp);
                        }
                    }
                }

                uint itemSeed = MixSeed(seed, spec.TableIndex, specIndex);
                var rng = new System.Random(unchecked((int)itemSeed));

                bool placed = false;
                for (int attempt = 0; attempt < MaxAttemptsPerItem; attempt++)
                {
                    float yawDeg = spec.Shape == ShapeKind.Cylinder
                        ? 0f
                        : (float)rng.NextDouble() * 360f;
                    ComputeRotatedHalfExtents(spec.SizeMeters.x, spec.SizeMeters.z, yawDeg,
                        out float halfX, out float halfZ);

                    float minX = table.CenterX - table.HalfSizeX + edgeMarginM + halfX;
                    float maxX = table.CenterX + table.HalfSizeX - edgeMarginM - halfX;
                    float minZ = table.CenterZ - table.HalfSizeZ + edgeMarginM + halfZ;
                    float maxZ = table.CenterZ + table.HalfSizeZ - edgeMarginM - halfZ;
                    if (minX > maxX || minZ > maxZ)
                        break;

                    float candidateX = Mathf.Lerp(minX, maxX, (float)rng.NextDouble());
                    float candidateZ = Mathf.Lerp(minZ, maxZ, (float)rng.NextDouble());
                    var candidate = new Footprint2D(candidateX, candidateZ, halfX, halfZ);

                    if (!IsValidPlacement(
                        table,
                        candidate,
                        tableTargets,
                        tablePlaced,
                        targetClearanceM,
                        distractorClearanceM))
                    {
                        continue;
                    }

                    Vector3 position = new Vector3(
                        candidateX,
                        table.TopY + spec.SizeMeters.y * 0.5f,
                        candidateZ);
                    placements.Add(new DistractorPlacement(spec, position, yawDeg));
                    tablePlaced.Add(candidate);
                    placed = true;
                    break;
                }

                // Deterministic fallback scan across a coarse grid if random sampling missed a tight gap.
                if (!placed)
                {
                    float yawDeg = 0f;
                    float halfX = spec.SizeMeters.x * 0.5f;
                    float halfZ = spec.SizeMeters.z * 0.5f;
                    float minX = table.CenterX - table.HalfSizeX + edgeMarginM + halfX;
                    float maxX = table.CenterX + table.HalfSizeX - edgeMarginM - halfX;
                    float minZ = table.CenterZ - table.HalfSizeZ + edgeMarginM + halfZ;
                    float maxZ = table.CenterZ + table.HalfSizeZ - edgeMarginM - halfZ;
                    if (minX <= maxX && minZ <= maxZ)
                    {
                        const int steps = 9;
                        for (int ix = 0; ix < steps && !placed; ix++)
                        {
                            float tx = steps == 1 ? 0.5f : ix / (float)(steps - 1);
                            float cx = Mathf.Lerp(minX, maxX, tx);
                            for (int iz = 0; iz < steps && !placed; iz++)
                            {
                                float tz = steps == 1 ? 0.5f : iz / (float)(steps - 1);
                                float cz = Mathf.Lerp(minZ, maxZ, tz);
                                var candidate = new Footprint2D(cx, cz, halfX, halfZ);
                                if (!IsValidPlacement(
                                    table,
                                    candidate,
                                    tableTargets,
                                    tablePlaced,
                                    targetClearanceM,
                                    distractorClearanceM))
                                {
                                    continue;
                                }
                                Vector3 position = new Vector3(
                                    cx,
                                    table.TopY + spec.SizeMeters.y * 0.5f,
                                    cz);
                                placements.Add(new DistractorPlacement(spec, position, yawDeg));
                                tablePlaced.Add(candidate);
                                placed = true;
                            }
                        }
                    }
                }
            }

            return placements;
        }

        static bool IsValidPlacement(
            TableSurface table,
            Footprint2D candidate,
            List<Footprint2D> tableTargets,
            List<Footprint2D> tablePlaced,
            float targetClearanceM,
            float distractorClearanceM)
        {
            for (int i = 0; i < tableTargets.Count; i++)
            {
                Footprint2D target = tableTargets[i];
                if (RectanglesCloserThan(candidate, target, targetClearanceM))
                    return false;
                if (BlocksApproachCorridor(table, candidate, target, DefaultCorridorHalfWidthM))
                    return false;
            }

            for (int i = 0; i < tablePlaced.Count; i++)
            {
                if (RectanglesCloserThan(candidate, tablePlaced[i], distractorClearanceM))
                    return false;
            }

            return true;
        }

        static bool RectanglesCloserThan(Footprint2D a, Footprint2D b, float clearance)
        {
            float dx = Mathf.Abs(a.CenterX - b.CenterX) - (a.HalfExtentX + b.HalfExtentX);
            float dz = Mathf.Abs(a.CenterZ - b.CenterZ) - (a.HalfExtentZ + b.HalfExtentZ);
            return dx < clearance && dz < clearance;
        }

        static bool BlocksApproachCorridor(
            TableSurface table,
            Footprint2D candidate,
            Footprint2D target,
            float corridorHalfWidth)
        {
            if (Mathf.Abs(table.ApproachDirX) > 0.5f)
            {
                // Robot approaches along X: keep lateral Z band in front of target clear.
                float lateralDist = Mathf.Abs(candidate.CenterZ - target.CenterZ) - candidate.HalfExtentZ;
                if (lateralDist >= target.HalfExtentZ + corridorHalfWidth)
                    return false;
                float signedFront = (candidate.CenterX - target.CenterX) * table.ApproachDirX;
                return signedFront + candidate.HalfExtentX > -target.HalfExtentX;
            }
            if (Mathf.Abs(table.ApproachDirZ) > 0.5f)
            {
                // Robot approaches along Z: keep lateral X band in front of target clear.
                float lateralDist = Mathf.Abs(candidate.CenterX - target.CenterX) - candidate.HalfExtentX;
                if (lateralDist >= target.HalfExtentX + corridorHalfWidth)
                    return false;
                float signedFront = (candidate.CenterZ - target.CenterZ) * table.ApproachDirZ;
                return signedFront + candidate.HalfExtentZ > -target.HalfExtentZ;
            }
            return false;
        }

        static void ComputeRotatedHalfExtents(
            float sizeX,
            float sizeZ,
            float yawDegrees,
            out float halfX,
            out float halfZ)
        {
            float rad = yawDegrees * Mathf.Deg2Rad;
            float c = Mathf.Abs(Mathf.Cos(rad));
            float s = Mathf.Abs(Mathf.Sin(rad));
            halfX = 0.5f * (sizeX * c + sizeZ * s);
            halfZ = 0.5f * (sizeX * s + sizeZ * c);
        }

        static uint MixSeed(uint seed, int tableIndex, int specIndex)
        {
            uint mixed = seed ^ 0x517CC1B7u;
            mixed ^= unchecked((uint)(tableIndex + 1)) * 0x9E3779B9u;
            mixed ^= unchecked((uint)(specIndex + 1)) * 0x85EBCA6Bu;
            mixed ^= mixed >> 16;
            mixed *= 0x7FEB352Du;
            mixed ^= mixed >> 15;
            return mixed;
        }
    }
}
