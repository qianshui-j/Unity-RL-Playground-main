using System;
using System.Collections.Generic;
using RosMessageTypes.Nav;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>
    /// Deterministic seeded layout generator for movable floor obstacles with full-room
    /// 2D inflated-grid BFS reachability validation prior to episode start.
    /// </summary>
    public static class ObstacleLayoutPlanner
    {
        public readonly struct GridMap
        {
            public readonly int Width;
            public readonly int Height;
            public readonly float Resolution;
            public readonly float OriginRosX;
            public readonly float OriginRosY;
            public readonly bool[] Occupied;

            public GridMap(
                int width,
                int height,
                float resolution,
                float originRosX,
                float originRosY,
                bool[] occupied)
            {
                if (width <= 0 || height <= 0)
                    throw new ArgumentOutOfRangeException(nameof(width), "Grid dimensions must be positive.");
                if (resolution <= 0f || !float.IsFinite(resolution))
                    throw new ArgumentOutOfRangeException(nameof(resolution), "Grid resolution must be finite and positive.");
                if (occupied == null || occupied.Length != width * height)
                    throw new ArgumentException("Occupied array length must equal width * height.", nameof(occupied));

                Width = width;
                Height = height;
                Resolution = resolution;
                OriginRosX = originRosX;
                OriginRosY = originRosY;
                Occupied = occupied;
            }

            public static GridMap FromStoredMap(StoredMap map)
            {
                if (map == null)
                    throw new ArgumentNullException(nameof(map));

                MapMetaDataMsg metadata = map.Metadata();
                sbyte[] rawCells = map.CopyCells();
                bool[] occupied = new bool[rawCells.Length];
                for (int i = 0; i < rawCells.Length; i++)
                {
                    // Treat both occupied (100) and unknown (-1) cells as impassable.
                    occupied[i] = rawCells[i] != 0;
                }

                return new GridMap(
                    map.Width,
                    map.Height,
                    map.Resolution,
                    (float)metadata.origin.position.x,
                    (float)metadata.origin.position.y,
                    occupied);
            }

            public bool InBounds(int col, int rosRow) =>
                col >= 0 && col < Width && rosRow >= 0 && rosRow < Height;

            public int Index(int col, int rosRow) => rosRow * Width + col;

            public void UnityToCell(float unityX, float unityZ, out int col, out int rosRow)
            {
                // Matches the repository convention: ROS x = Unity z, ROS y = -Unity x.
                float rosX = unityZ;
                float rosY = -unityX;
                col = Mathf.FloorToInt((rosX - OriginRosX) / Resolution);
                rosRow = Mathf.FloorToInt((rosY - OriginRosY) / Resolution);
            }

            public void CellCenterToUnity(int col, int rosRow, out float unityX, out float unityZ)
            {
                float rosX = OriginRosX + (col + 0.5f) * Resolution;
                float rosY = OriginRosY + (rosRow + 0.5f) * Resolution;
                unityX = -rosY;
                unityZ = rosX;
            }
        }

        public readonly struct KeyPoint
        {
            public readonly string Name;
            public readonly float UnityX;
            public readonly float UnityZ;
            public readonly float KeepOutRadiusM;

            public KeyPoint(string name, float unityX, float unityZ, float keepOutRadiusM)
            {
                Name = name ?? string.Empty;
                UnityX = unityX;
                UnityZ = unityZ;
                KeepOutRadiusM = Mathf.Max(0f, keepOutRadiusM);
            }
        }

        public readonly struct ObstacleSpec
        {
            public readonly string Id;
            public readonly Vector3 BasePosition;
            public readonly Vector2 HalfExtents;
            public readonly Vector2 CenterOffset;
            public readonly float BaseBoxYawRad;
            public readonly float ClearanceRadiusM;
            public readonly Vector2 AllowedUnityXRange;
            public readonly Vector2 AllowedUnityZRange;
            public readonly bool AllowYawRotation;

            public ObstacleSpec(
                string id,
                Vector3 basePosition,
                Vector2 halfExtents,
                Vector2 allowedUnityXRange,
                Vector2 allowedUnityZRange,
                bool allowYawRotation = true,
                float clearanceRadiusM = 0f,
                Vector2 centerOffset = default,
                float baseBoxYawRad = 0f)
            {
                Id = string.IsNullOrWhiteSpace(id) ? "obstacle" : id;
                BasePosition = basePosition;
                HalfExtents = new Vector2(Mathf.Max(0f, halfExtents.x), Mathf.Max(0f, halfExtents.y));
                CenterOffset = centerOffset;
                BaseBoxYawRad = baseBoxYawRad;
                float derivedRadius = centerOffset.magnitude + HalfExtents.magnitude;
                ClearanceRadiusM = clearanceRadiusM > 0f ? clearanceRadiusM : derivedRadius;
                AllowedUnityXRange = allowedUnityXRange.x <= allowedUnityXRange.y
                    ? allowedUnityXRange
                    : new Vector2(allowedUnityXRange.y, allowedUnityXRange.x);
                AllowedUnityZRange = allowedUnityZRange.x <= allowedUnityZRange.y
                    ? allowedUnityZRange
                    : new Vector2(allowedUnityZRange.y, allowedUnityZRange.x);
                AllowYawRotation = allowYawRotation;
            }
        }

        public readonly struct ObstaclePlacement
        {
            public readonly string Id;
            public readonly Vector3 PositionUnity;
            public readonly float DeltaYawDegrees;
            public readonly float MovedDistanceM;

            public ObstaclePlacement(
                string id,
                Vector3 positionUnity,
                float deltaYawDegrees,
                float movedDistanceM)
            {
                Id = id ?? string.Empty;
                PositionUnity = positionUnity;
                DeltaYawDegrees = deltaYawDegrees;
                MovedDistanceM = movedDistanceM;
            }
        }

        public sealed class Settings
        {
            public uint BaselineSeed = 42u;
            public uint SeedSalt = 0x517CC1B7u;
            public int MaxAttempts = 64;
            public int MaxSamplesPerObstacle = 32;
            public int MaxCoordinateDrawsPerObstacle = 256;
            public float MinDisplacementM = 0.25f;
            public float WallClearanceMarginM = 0.05f;
            public float ObstacleSeparationMarginM = 0.10f;
            public float RasterSafetyMarginM = 0.02f;
            public float InflationRadiusM = 0.45f;
            public float KeyPointAnchorToleranceM = 0.50f;
        }

        public sealed class LayoutResult
        {
            public uint Seed { get; }
            public bool Valid { get; }
            public bool IsBaseline { get; }
            public int AttemptCount { get; }
            public string FailureReason { get; }
            public IReadOnlyList<ObstaclePlacement> Placements { get; }

            public LayoutResult(
                uint seed,
                bool valid,
                bool isBaseline,
                int attemptCount,
                string failureReason,
                ObstaclePlacement[] placements)
            {
                Seed = seed;
                Valid = valid;
                IsBaseline = isBaseline;
                AttemptCount = attemptCount;
                FailureReason = failureReason ?? string.Empty;
                Placements = placements ?? Array.Empty<ObstaclePlacement>();
            }
        }

        readonly struct CellOffset
        {
            public readonly int Col;
            public readonly int Row;

            public CellOffset(int col, int row)
            {
                Col = col;
                Row = row;
            }
        }

        static readonly CellOffset[] CardinalNeighbors =
        {
            new CellOffset(-1, 0),
            new CellOffset(1, 0),
            new CellOffset(0, -1),
            new CellOffset(0, 1),
        };

        /// <summary>
        /// Standard ElderCare room key points converted from ROS map coordinates
        /// (Unity x = -ROS y, Unity z = ROS x): robot start, 0.60 m reverse clearance,
        /// return home (0.50, 1.93), and the 4 delivery table goals from delivery.py.
        /// </summary>
        public static KeyPoint[] DefaultElderCareKeyPoints(Vector3 robotStartUnity)
        {
            return new[]
            {
                new KeyPoint("robot_start", robotStartUnity.x, robotStartUnity.z, 0.65f),
                new KeyPoint("departure_clearance", robotStartUnity.x, robotStartUnity.z - 0.60f, 0.45f),
                new KeyPoint("home", -1.93f, 0.50f, 0.65f),
                new KeyPoint("cup", 1.97f, 0.55f, 0.55f),
                new KeyPoint("medicinebottle", 2.04f, 0.7918f, 0.55f),
                new KeyPoint("medicinebox", 2.06f, -0.02f, 0.55f),
                new KeyPoint("milk", 1.52f, 0.91f, 0.55f),
            };
        }

        public static LayoutResult Plan(
            GridMap staticGrid,
            IReadOnlyList<ObstacleSpec> obstacles,
            IReadOnlyList<KeyPoint> keyPoints,
            uint seed,
            Settings settings = null)
        {
            settings = settings ?? new Settings();
            int count = obstacles?.Count ?? 0;
            if (count == 0)
            {
                return new LayoutResult(seed, true, seed == settings.BaselineSeed, 0,
                    string.Empty, Array.Empty<ObstaclePlacement>());
            }

            if (seed == settings.BaselineSeed)
            {
                return new LayoutResult(seed, true, true, 0,
                    string.Empty, BuildBaselinePlacements(obstacles));
            }

            if (keyPoints == null || keyPoints.Count == 0)
            {
                return new LayoutResult(seed, false, false, 0,
                    "no reachability key points configured", BuildBaselinePlacements(obstacles));
            }

            bool[] staticWalkable = ComputeStaticWalkable(staticGrid, keyPoints[0]);
            CellOffset[] disk = BuildDiskOffsets(settings.InflationRadiusM, staticGrid.Resolution);
            int totalCells = staticGrid.Width * staticGrid.Height;
            bool[] staticInflated = new bool[totalCells];
            for (int r = 0; r < staticGrid.Height; r++)
            {
                int rowOffset = r * staticGrid.Width;
                for (int c = 0; c < staticGrid.Width; c++)
                {
                    if (staticGrid.Occupied[rowOffset + c])
                    {
                        StampDisk(staticInflated, staticGrid.Width, staticGrid.Height, c, r, disk);
                    }
                }
            }

            // Place larger footprints first so narrow spaces are satisfied early, while preserving output order.
            int[] order = new int[count];
            for (int i = 0; i < count; i++)
            {
                order[i] = i;
            }
            Array.Sort(order, (left, right) =>
            {
                int radiusCompare = obstacles[right].ClearanceRadiusM.CompareTo(obstacles[left].ClearanceRadiusM);
                return radiusCompare != 0
                    ? radiusCompare
                    : string.CompareOrdinal(obstacles[left].Id, obstacles[right].Id);
            });

            uint mixed = MixSeed(seed ^ settings.SeedSalt);
            var random = new System.Random(unchecked((int)mixed));

            int maxAttempts = Mathf.Max(1, settings.MaxAttempts);
            int maxBfsChecks = Mathf.Max(1, settings.MaxSamplesPerObstacle);
            int maxDraws = Mathf.Max(maxBfsChecks, settings.MaxCoordinateDrawsPerObstacle);
            float minDisplacementSq = settings.MinDisplacementM * settings.MinDisplacementM;
            float gridMinUnityZ = staticGrid.OriginRosX;
            float gridMaxUnityZ = staticGrid.OriginRosX + staticGrid.Width * staticGrid.Resolution;
            float gridMaxUnityX = -staticGrid.OriginRosY;
            float gridMinUnityX = gridMaxUnityX - staticGrid.Height * staticGrid.Resolution;

            var candidatePlacements = new ObstaclePlacement[count];
            var placedIndices = new int[count];
            bool[] combined = new bool[totalCells];
            bool[] inflated = new bool[totalCells];
            bool[] visited = new bool[totalCells];
            int[] bfsQueue = new int[totalCells];
            var addedCombined = new List<int>(128);
            var addedInflated = new List<int>(512);

            for (int attempt = 1; attempt <= maxAttempts; attempt++)
            {
                Array.Copy(staticGrid.Occupied, combined, totalCells);
                Array.Copy(staticInflated, inflated, totalCells);
                int placedCount = 0;
                bool allPlaced = true;

                for (int slot = 0; slot < count; slot++)
                {
                    int index = order[slot];
                    ObstacleSpec spec = obstacles[index];
                    float minX = Mathf.Max(spec.AllowedUnityXRange.x, gridMinUnityX + spec.ClearanceRadiusM);
                    float maxX = Mathf.Min(spec.AllowedUnityXRange.y, gridMaxUnityX - spec.ClearanceRadiusM);
                    float minZ = Mathf.Max(spec.AllowedUnityZRange.x, gridMinUnityZ + spec.ClearanceRadiusM);
                    float maxZ = Mathf.Min(spec.AllowedUnityZRange.y, gridMaxUnityZ - spec.ClearanceRadiusM);
                    if (maxX < minX || maxZ < minZ)
                    {
                        allPlaced = false;
                        break;
                    }

                    bool placed = false;
                    int bfsChecks = 0;
                    for (int draw = 0; draw < maxDraws && bfsChecks < maxBfsChecks; draw++)
                    {
                        float x = minX + (float)random.NextDouble() * (maxX - minX);
                        float z = minZ + (float)random.NextDouble() * (maxZ - minZ);

                        float moveDx = x - spec.BasePosition.x;
                        float moveDz = z - spec.BasePosition.z;
                        float moveDistSq = moveDx * moveDx + moveDz * moveDz;
                        if (moveDistSq < minDisplacementSq)
                        {
                            continue;
                        }

                        staticGrid.UnityToCell(x, z, out int col, out int row);
                        if (!staticGrid.InBounds(col, row) || !staticWalkable[staticGrid.Index(col, row)])
                        {
                            continue;
                        }

                        if (!ClearsKeyPoints(x, z, spec.ClearanceRadiusM, keyPoints))
                        {
                            continue;
                        }

                        if (!ClearsPlacedObstacles(
                                x,
                                z,
                                spec.ClearanceRadiusM,
                                obstacles,
                                candidatePlacements,
                                placedIndices,
                                placedCount,
                                settings.ObstacleSeparationMarginM))
                        {
                            continue;
                        }

                        if (!ClearsStaticMap(
                                staticGrid,
                                x,
                                z,
                                spec.ClearanceRadiusM + settings.WallClearanceMarginM))
                        {
                            continue;
                        }

                        float deltaYawDeg = spec.AllowYawRotation
                            ? (float)(random.NextDouble() * 360.0)
                            : 0f;
                        var candidate = new ObstaclePlacement(
                            spec.Id,
                            new Vector3(x, spec.BasePosition.y, z),
                            deltaYawDeg,
                            Mathf.Sqrt(moveDistSq));

                        // Validate inflated BFS incrementally after each obstacle so one
                        // chokepoint candidate is rejected immediately instead of discarding
                        // the whole layout at once.
                        addedCombined.Clear();
                        addedInflated.Clear();
                        RasterizeObstacleObb(
                            staticGrid,
                            combined,
                            addedCombined,
                            spec,
                            candidate,
                            settings.RasterSafetyMarginM);
                        for (int i = 0; i < addedCombined.Count; i++)
                        {
                            int cellIndex = addedCombined[i];
                            int cellRow = cellIndex / staticGrid.Width;
                            int cellCol = cellIndex - cellRow * staticGrid.Width;
                            StampDiskRecorded(
                                inflated,
                                staticGrid.Width,
                                staticGrid.Height,
                                cellCol,
                                cellRow,
                                disk,
                                addedInflated);
                        }

                        bfsChecks++;
                        if (CheckReachabilityCore(
                                staticGrid,
                                combined,
                                inflated,
                                visited,
                                bfsQueue,
                                keyPoints,
                                settings.KeyPointAnchorToleranceM))
                        {
                            candidatePlacements[index] = candidate;
                            placedIndices[placedCount++] = index;
                            placed = true;
                            break;
                        }

                        for (int i = 0; i < addedCombined.Count; i++)
                        {
                            combined[addedCombined[i]] = false;
                        }
                        for (int i = 0; i < addedInflated.Count; i++)
                        {
                            inflated[addedInflated[i]] = false;
                        }
                    }

                    if (!placed)
                    {
                        allPlaced = false;
                        break;
                    }
                }

                if (allPlaced)
                {
                    var finalPlacements = new ObstaclePlacement[count];
                    Array.Copy(candidatePlacements, finalPlacements, count);
                    return new LayoutResult(seed, true, false, attempt, string.Empty, finalPlacements);
                }
            }

            return new LayoutResult(
                seed,
                false,
                false,
                maxAttempts,
                $"no reachable obstacle layout found within {maxAttempts} attempts",
                BuildBaselinePlacements(obstacles));
        }

        public static bool CheckReachability(
            GridMap staticGrid,
            IReadOnlyList<ObstacleSpec> obstacles,
            IReadOnlyList<ObstaclePlacement> placements,
            IReadOnlyList<KeyPoint> keyPoints,
            float inflationRadiusM = 0.45f,
            float rasterSafetyMarginM = 0.02f,
            float anchorToleranceM = 0.50f)
        {
            if (keyPoints == null || keyPoints.Count == 0)
            {
                return true;
            }

            int totalCells = staticGrid.Width * staticGrid.Height;
            bool[] combined = new bool[totalCells];
            Array.Copy(staticGrid.Occupied, combined, totalCells);

            int obstacleCount = obstacles?.Count ?? 0;
            if (obstacleCount > 0)
            {
                if (placements == null || placements.Count != obstacleCount)
                {
                    throw new ArgumentException("Placements count must match obstacles count.", nameof(placements));
                }
                var added = new List<int>(256);
                for (int i = 0; i < obstacleCount; i++)
                {
                    RasterizeObstacleObb(
                        staticGrid,
                        combined,
                        added,
                        obstacles[i],
                        placements[i],
                        rasterSafetyMarginM);
                }
            }

            CellOffset[] disk = BuildDiskOffsets(inflationRadiusM, staticGrid.Resolution);
            bool[] inflated = new bool[totalCells];
            for (int r = 0; r < staticGrid.Height; r++)
            {
                int rowOffset = r * staticGrid.Width;
                for (int c = 0; c < staticGrid.Width; c++)
                {
                    if (combined[rowOffset + c])
                    {
                        StampDisk(inflated, staticGrid.Width, staticGrid.Height, c, r, disk);
                    }
                }
            }

            return CheckReachabilityCore(
                staticGrid,
                combined,
                inflated,
                new bool[totalCells],
                new int[totalCells],
                keyPoints,
                anchorToleranceM);
        }

        static ObstaclePlacement[] BuildBaselinePlacements(IReadOnlyList<ObstacleSpec> obstacles)
        {
            var result = new ObstaclePlacement[obstacles.Count];
            for (int i = 0; i < obstacles.Count; i++)
            {
                result[i] = new ObstaclePlacement(obstacles[i].Id, obstacles[i].BasePosition, 0f, 0f);
            }
            return result;
        }

        static bool[] ComputeStaticWalkable(GridMap grid, KeyPoint start)
        {
            int total = grid.Width * grid.Height;
            bool[] walkable = new bool[total];
            grid.UnityToCell(start.UnityX, start.UnityZ, out int startCol, out int startRow);
            if (!grid.InBounds(startCol, startRow))
            {
                return walkable;
            }

            int startIdx = grid.Index(startCol, startRow);
            if (grid.Occupied[startIdx])
            {
                return walkable;
            }

            int[] queue = new int[total];
            int head = 0;
            int tail = 0;
            walkable[startIdx] = true;
            queue[tail++] = startIdx;

            while (head < tail)
            {
                int current = queue[head++];
                int r = current / grid.Width;
                int c = current - r * grid.Width;
                for (int i = 0; i < CardinalNeighbors.Length; i++)
                {
                    int nc = c + CardinalNeighbors[i].Col;
                    int nr = r + CardinalNeighbors[i].Row;
                    if (!grid.InBounds(nc, nr))
                    {
                        continue;
                    }
                    int nIdx = nr * grid.Width + nc;
                    if (!walkable[nIdx] && !grid.Occupied[nIdx])
                    {
                        walkable[nIdx] = true;
                        queue[tail++] = nIdx;
                    }
                }
            }
            return walkable;
        }

        static bool ClearsKeyPoints(float x, float z, float radius, IReadOnlyList<KeyPoint> keyPoints)
        {
            for (int i = 0; i < keyPoints.Count; i++)
            {
                KeyPoint kp = keyPoints[i];
                float minDistance = kp.KeepOutRadiusM + radius;
                float dx = x - kp.UnityX;
                float dz = z - kp.UnityZ;
                if (dx * dx + dz * dz < minDistance * minDistance)
                {
                    return false;
                }
            }
            return true;
        }

        static bool ClearsPlacedObstacles(
            float x,
            float z,
            float radius,
            IReadOnlyList<ObstacleSpec> specs,
            ObstaclePlacement[] placements,
            int[] placedIndices,
            int placedCount,
            float separationMargin)
        {
            for (int i = 0; i < placedCount; i++)
            {
                int otherIndex = placedIndices[i];
                Vector3 otherPos = placements[otherIndex].PositionUnity;
                float minDistance = radius + specs[otherIndex].ClearanceRadiusM + separationMargin;
                float dx = x - otherPos.x;
                float dz = z - otherPos.z;
                if (dx * dx + dz * dz < minDistance * minDistance)
                {
                    return false;
                }
            }
            return true;
        }

        static bool ClearsStaticMap(GridMap grid, float x, float z, float requiredRadius)
        {
            grid.UnityToCell(x, z, out int centerCol, out int centerRow);
            int span = Mathf.CeilToInt(requiredRadius / grid.Resolution);
            float radiusSq = requiredRadius * requiredRadius;

            for (int dr = -span; dr <= span; dr++)
            {
                int row = centerRow + dr;
                if (row < 0 || row >= grid.Height)
                {
                    return false;
                }
                int rowOffset = row * grid.Width;
                for (int dc = -span; dc <= span; dc++)
                {
                    int col = centerCol + dc;
                    if (col < 0 || col >= grid.Width)
                    {
                        return false;
                    }
                    if (!grid.Occupied[rowOffset + col])
                    {
                        continue;
                    }
                    grid.CellCenterToUnity(col, row, out float cellX, out float cellZ);
                    float dx = cellX - x;
                    float dz = cellZ - z;
                    if (dx * dx + dz * dz < radiusSq)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        static void RasterizeObstacleObb(
            GridMap grid,
            bool[] combined,
            List<int> addedCells,
            ObstacleSpec spec,
            ObstaclePlacement placement,
            float rasterSafetyMargin)
        {
            float deltaRad = placement.DeltaYawDegrees * Mathf.Deg2Rad;
            float deltaCos = Mathf.Cos(deltaRad);
            float deltaSin = Mathf.Sin(deltaRad);
            // Forward Unity left-handed +Y rotation of the footprint center offset.
            float centerX = placement.PositionUnity.x
                + spec.CenterOffset.x * deltaCos + spec.CenterOffset.y * deltaSin;
            float centerZ = placement.PositionUnity.z
                - spec.CenterOffset.x * deltaSin + spec.CenterOffset.y * deltaCos;

            float pad = Mathf.Max(0f, rasterSafetyMargin) + grid.Resolution * 0.5f;
            float halfX = spec.HalfExtents.x + pad;
            float halfZ = spec.HalfExtents.y + pad;
            float totalAngle = spec.BaseBoxYawRad + deltaRad;
            float cos = Mathf.Cos(totalAngle);
            float sin = Mathf.Sin(totalAngle);

            float boundX = Mathf.Abs(cos) * halfX + Mathf.Abs(sin) * halfZ;
            float boundZ = Mathf.Abs(sin) * halfX + Mathf.Abs(cos) * halfZ;
            grid.UnityToCell(centerX - boundX, centerZ - boundZ, out int minCol, out int maxRow);
            grid.UnityToCell(centerX + boundX, centerZ + boundZ, out int maxCol, out int minRow);
            minCol = Mathf.Clamp(minCol - 1, 0, grid.Width - 1);
            maxCol = Mathf.Clamp(maxCol + 1, 0, grid.Width - 1);
            minRow = Mathf.Clamp(minRow - 1, 0, grid.Height - 1);
            maxRow = Mathf.Clamp(maxRow + 1, 0, grid.Height - 1);

            for (int r = minRow; r <= maxRow; r++)
            {
                int rowOffset = r * grid.Width;
                for (int c = minCol; c <= maxCol; c++)
                {
                    int idx = rowOffset + c;
                    if (combined[idx])
                    {
                        continue;
                    }
                    grid.CellCenterToUnity(c, r, out float cellX, out float cellZ);
                    float dx = cellX - centerX;
                    float dz = cellZ - centerZ;
                    // Inverse of Unity left-handed +Y rotation by totalAngle.
                    float localX = dx * cos - dz * sin;
                    float localZ = dx * sin + dz * cos;
                    if (Mathf.Abs(localX) <= halfX && Mathf.Abs(localZ) <= halfZ)
                    {
                        combined[idx] = true;
                        addedCells.Add(idx);
                    }
                }
            }
        }

        static bool CheckReachabilityCore(
            GridMap grid,
            bool[] combined,
            bool[] inflated,
            bool[] visited,
            int[] queue,
            IReadOnlyList<KeyPoint> keyPoints,
            float anchorToleranceM)
        {
            if (!TryFindAnchorCell(grid, combined, inflated, null, keyPoints[0], anchorToleranceM, out int startIdx))
            {
                return false;
            }

            Array.Clear(visited, 0, visited.Length);
            int head = 0;
            int tail = 0;
            visited[startIdx] = true;
            queue[tail++] = startIdx;

            while (head < tail)
            {
                int current = queue[head++];
                int r = current / grid.Width;
                int c = current - r * grid.Width;
                for (int i = 0; i < CardinalNeighbors.Length; i++)
                {
                    int nc = c + CardinalNeighbors[i].Col;
                    int nr = r + CardinalNeighbors[i].Row;
                    if (!grid.InBounds(nc, nr))
                    {
                        continue;
                    }
                    int nIdx = nr * grid.Width + nc;
                    if (!visited[nIdx] && !inflated[nIdx])
                    {
                        visited[nIdx] = true;
                        queue[tail++] = nIdx;
                    }
                }
            }

            for (int i = 1; i < keyPoints.Count; i++)
            {
                if (!TryFindAnchorCell(grid, combined, inflated, visited, keyPoints[i], anchorToleranceM, out _))
                {
                    return false;
                }
            }
            return true;
        }

        static bool TryFindAnchorCell(
            GridMap grid,
            bool[] combined,
            bool[] inflated,
            bool[] requiredVisited,
            KeyPoint keyPoint,
            float toleranceM,
            out int anchorIndex)
        {
            anchorIndex = -1;
            grid.UnityToCell(keyPoint.UnityX, keyPoint.UnityZ, out int keyCol, out int keyRow);
            if (!grid.InBounds(keyCol, keyRow))
            {
                return false;
            }
            if (combined[grid.Index(keyCol, keyRow)])
            {
                return false;
            }

            int span = Mathf.CeilToInt(Mathf.Max(0f, toleranceM) / grid.Resolution);
            float maxDistSq = toleranceM * toleranceM + 1.0e-5f;
            float bestDistSq = float.PositiveInfinity;

            for (int dr = -span; dr <= span; dr++)
            {
                int r = keyRow + dr;
                if (r < 0 || r >= grid.Height)
                {
                    continue;
                }
                int rowOffset = r * grid.Width;
                for (int dc = -span; dc <= span; dc++)
                {
                    int c = keyCol + dc;
                    if (c < 0 || c >= grid.Width)
                    {
                        continue;
                    }
                    int idx = rowOffset + c;
                    if (inflated[idx])
                    {
                        continue;
                    }
                    if (requiredVisited != null && !requiredVisited[idx])
                    {
                        continue;
                    }

                    grid.CellCenterToUnity(c, r, out float cellX, out float cellZ);
                    float dx = cellX - keyPoint.UnityX;
                    float dz = cellZ - keyPoint.UnityZ;
                    float distSq = dx * dx + dz * dz;
                    if (distSq > maxDistSq || distSq >= bestDistSq)
                    {
                        continue;
                    }
                    if (!HasFreeNeighbor(grid, inflated, c, r))
                    {
                        continue;
                    }
                    if (!HasClearLineOfSight(grid, combined, keyCol, keyRow, c, r))
                    {
                        continue;
                    }

                    bestDistSq = distSq;
                    anchorIndex = idx;
                }
            }
            return anchorIndex >= 0;
        }

        static bool HasFreeNeighbor(GridMap grid, bool[] inflated, int col, int row)
        {
            for (int i = 0; i < CardinalNeighbors.Length; i++)
            {
                int nc = col + CardinalNeighbors[i].Col;
                int nr = row + CardinalNeighbors[i].Row;
                if (grid.InBounds(nc, nr) && !inflated[nr * grid.Width + nc])
                {
                    return true;
                }
            }
            return false;
        }

        static bool HasClearLineOfSight(GridMap grid, bool[] occupied, int c0, int r0, int c1, int r1)
        {
            int dc = Math.Abs(c1 - c0);
            int dr = Math.Abs(r1 - r0);
            int sc = c0 < c1 ? 1 : -1;
            int sr = r0 < r1 ? 1 : -1;
            int err = dc - dr;
            int c = c0;
            int r = r0;

            while (true)
            {
                if (occupied[r * grid.Width + c])
                {
                    return false;
                }
                if (c == c1 && r == r1)
                {
                    return true;
                }
                int e2 = 2 * err;
                if (e2 > -dr)
                {
                    err -= dr;
                    c += sc;
                }
                if (e2 < dc)
                {
                    err += dc;
                    r += sr;
                }
            }
        }

        static CellOffset[] BuildDiskOffsets(float radiusM, float resolution)
        {
            if (radiusM <= 0f)
            {
                return new[] { new CellOffset(0, 0) };
            }

            float radiusCells = radiusM / resolution;
            float limitSq = radiusCells * radiusCells + 1.0e-4f;
            int span = Mathf.CeilToInt(radiusCells);
            var offsets = new List<CellOffset>((2 * span + 1) * (2 * span + 1));
            for (int dr = -span; dr <= span; dr++)
            {
                for (int dc = -span; dc <= span; dc++)
                {
                    if (dr * dr + dc * dc <= limitSq)
                    {
                        offsets.Add(new CellOffset(dc, dr));
                    }
                }
            }
            return offsets.ToArray();
        }

        static void StampDisk(bool[] target, int width, int height, int col, int row, CellOffset[] disk)
        {
            for (int i = 0; i < disk.Length; i++)
            {
                int nc = col + disk[i].Col;
                int nr = row + disk[i].Row;
                if (nc >= 0 && nc < width && nr >= 0 && nr < height)
                {
                    target[nr * width + nc] = true;
                }
            }
        }

        static void StampDiskRecorded(
            bool[] target,
            int width,
            int height,
            int col,
            int row,
            CellOffset[] disk,
            List<int> recorded)
        {
            for (int i = 0; i < disk.Length; i++)
            {
                int nc = col + disk[i].Col;
                int nr = row + disk[i].Row;
                if (nc >= 0 && nc < width && nr >= 0 && nr < height)
                {
                    int idx = nr * width + nc;
                    if (!target[idx])
                    {
                        target[idx] = true;
                        recorded.Add(idx);
                    }
                }
            }
        }

        static uint MixSeed(uint value)
        {
            value ^= value >> 16;
            value *= 0x7FEB352Du;
            value ^= value >> 15;
            value *= 0x846CA68Bu;
            value ^= value >> 16;
            return value;
        }
    }
}
