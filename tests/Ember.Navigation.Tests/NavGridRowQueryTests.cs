using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 网格邻居查询整行紧凑路径与旧式逐格契约的对拍：
    /// 以独立参考实现（原逐格扫描 + 稳定距离插入）为 oracle，比较数量、索引顺序与距离平方原始位。
    /// </summary>
    [TestFixture]
    public unsafe class NavGridRowQueryTests
    {
        private const int BlockSize = 64;
        private const int IntGuard = 0x5A5A5A5A;
        private const float FloatGuard = 12345.678f;

        private static int3 BuildGrid(
            float3[] positions, float cellSize, CollisionDimension dimension,
            out float3 origin, out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents)
        {
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);
            for (int i = 0; i < positions.Length; i++)
            {
                min = math.min(min, positions[i]);
                max = math.max(max, positions[i]);
            }

            origin = min;
            int3 gridSize = NavNeighborGrid.ResolveGridSize(min, max, cellSize, dimension);
            BuildInto(gridSize, origin, cellSize, dimension, positions,
                out cellStarts, out cellCounts, out sortedAgents);
            return gridSize;
        }

        private static void BuildInto(
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            float3[] positions, out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents)
        {
            int cellCount = NavNeighborGrid.CellCount(gridSize);
            var cellIndices = new int[positions.Length];
            cellCounts = new int[cellCount];
            cellStarts = new int[cellCount];
            var cursors = new int[cellCount];
            var blockTotals = new int[(cellCount + BlockSize - 1) / BlockSize + 1];
            sortedAgents = new int[positions.Length];

            fixed (float3* p = positions)
            fixed (int* indices = cellIndices)
            fixed (int* counts = cellCounts)
            fixed (int* starts = cellStarts)
            fixed (int* cursorPtr = cursors)
            fixed (int* totals = blockTotals)
            fixed (int* sorted = sortedAgents)
            {
                NavNeighborGrid.Build(gridSize, origin, cellSize, dimension, p, positions.Length,
                    indices, counts, starts, cursorPtr, totals, BlockSize, sorted);
            }
        }

        private static int ClipReach(float reach, int size)
        {
            if (reach >= size) return size;
            if (!(reach >= -size)) return -size;
            return (int)reach;
        }

        /// <summary>参考实现：按旧式逐格范围 (cellStarts[cell], +cellCounts[cell]) 扫描并稳定插入。</summary>
        private static int ReferenceQuery(
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            int[] cellStarts, int[] cellCounts, int[] sortedAgents,
            float3[] positions, float[] radii, float[] neighborDists,
            int self, int maxNeighbors, float maxRadius,
            out int[] neighbors, out float[] distancesSq)
        {
            neighbors = new int[maxNeighbors];
            distancesSq = new float[maxNeighbors];
            if (maxNeighbors <= 0 || cellSize <= 0f) return 0;

            float3 position = positions[self];
            float radius = radii[self];
            float neighborDist = neighborDists[self];
            float3 planeNormal = NavPlane.Normal(dimension);
            int3 center = NavNeighborGrid.CellOf(origin, cellSize, gridSize, position, dimension);
            float reachValue = math.ceil(math.max(neighborDist, radius + maxRadius) / cellSize);

            int reachX = ClipReach(reachValue, gridSize.x);
            int reachY = ClipReach(reachValue, gridSize.y);
            int reachZ = ClipReach(reachValue, gridSize.z);
            if (reachX < 0 || reachY < 0 || reachZ < 0) return 0;

            int xMin = reachX < center.x ? center.x - reachX : 0;
            int yMin = reachY < center.y ? center.y - reachY : 0;
            int zMin = reachZ < center.z ? center.z - reachZ : 0;
            int xMax = center.x + (reachX < gridSize.x - 1 - center.x
                ? reachX : gridSize.x - 1 - center.x);
            int yMax = center.y + (reachY < gridSize.y - 1 - center.y
                ? reachY : gridSize.y - 1 - center.y);
            int zMax = center.z + (reachZ < gridSize.z - 1 - center.z
                ? reachZ : gridSize.z - 1 - center.z);

            int found = 0;
            for (int z = zMin; z <= zMax; z++)
            {
                for (int y = yMin; y <= yMax; y++)
                {
                    for (int x = xMin; x <= xMax; x++)
                    {
                        int cell = NavNeighborGrid.Index(gridSize, new int3(x, y, z));
                        int start = cellStarts[cell];
                        int end = start + cellCounts[cell];
                        for (int slot = start; slot < end; slot++)
                        {
                            int other = sortedAgents[slot];
                            if (other == self) continue;

                            float3 delta = NavPlane.Flatten(positions[other] - position, planeNormal);
                            float distanceSq = math.lengthsq(delta);
                            float threshold = math.max(neighborDist, radius + radii[other]);
                            if (distanceSq >= threshold * threshold) continue;
                            if (found == maxNeighbors && distanceSq >= distancesSq[maxNeighbors - 1]) continue;

                            int positionIndex = found < maxNeighbors ? found : maxNeighbors - 1;
                            while (positionIndex > 0 && distancesSq[positionIndex - 1] > distanceSq)
                            {
                                distancesSq[positionIndex] = distancesSq[positionIndex - 1];
                                neighbors[positionIndex] = neighbors[positionIndex - 1];
                                positionIndex--;
                            }
                            distancesSq[positionIndex] = distanceSq;
                            neighbors[positionIndex] = other;
                            if (found < maxNeighbors) found++;
                        }
                    }
                }
            }
            return found;
        }

        private static void CompareWithReference(
            bool compact,
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            int[] cellStarts, int[] cellCounts, int[] sortedAgents,
            float3[] positions, float[] radii, float[] neighborDists,
            int self, int maxNeighbors, float maxRadius,
            int expectedCount, int[] expectedNeighbors, float[] expectedDistancesSq,
            string label)
        {
            var actualNeighbors = new int[maxNeighbors + 2];
            var actualDistances = new float[maxNeighbors + 2];
            for (int i = 0; i < actualNeighbors.Length; i++)
            {
                actualNeighbors[i] = IntGuard;
                actualDistances[i] = FloatGuard;
            }

            int actualCount;
            fixed (int* starts = cellStarts)
            fixed (int* counts = cellCounts)
            fixed (int* sorted = sortedAgents)
            fixed (float3* positionPtr = positions)
            fixed (float* radiusPtr = radii)
            fixed (float* distPtr = neighborDists)
            fixed (int* rawNeighbors = actualNeighbors)
            fixed (float* rawDistances = actualDistances)
            {
                int* outNeighbors = rawNeighbors + 1;
                float* outDistances = rawDistances + 1;
                actualCount = compact
                    ? NavNeighborGrid.QueryNeighbors(gridSize, origin, cellSize, starts, counts, sorted,
                        positionPtr, radiusPtr, distPtr, self, maxNeighbors, maxRadius, dimension,
                        outNeighbors, outDistances, true)
                    : NavNeighborGrid.QueryNeighbors(gridSize, origin, cellSize, starts, counts, sorted,
                        positionPtr, radiusPtr, distPtr, self, maxNeighbors, maxRadius, dimension,
                        outNeighbors, outDistances);
            }

            Assert.That(actualNeighbors[0], Is.EqualTo(IntGuard), label + ": 左侧指针越界写");
            Assert.That(actualNeighbors[maxNeighbors + 1], Is.EqualTo(IntGuard), label + ": 右侧指针越界写");
            Assert.That(System.BitConverter.SingleToInt32Bits(actualDistances[0]),
                Is.EqualTo(System.BitConverter.SingleToInt32Bits(FloatGuard)), label + ": 左侧距离越界写");
            Assert.That(System.BitConverter.SingleToInt32Bits(actualDistances[maxNeighbors + 1]),
                Is.EqualTo(System.BitConverter.SingleToInt32Bits(FloatGuard)), label + ": 右侧距离越界写");
            Assert.That(actualCount, Is.EqualTo(expectedCount), label + ": 邻居数量不符");
            for (int k = 0; k < actualCount; k++)
            {
                Assert.That(actualNeighbors[k + 1], Is.EqualTo(expectedNeighbors[k]),
                    label + ": 第 " + k + " 个邻居索引/顺序不符");
                Assert.That(System.BitConverter.SingleToInt32Bits(actualDistances[k + 1]),
                    Is.EqualTo(System.BitConverter.SingleToInt32Bits(expectedDistancesSq[k])),
                    label + ": 第 " + k + " 个距离平方位不同");
            }
        }

        private static void AssertBothPathsMatchReference(
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            int[] cellStarts, int[] cellCounts, int[] sortedAgents,
            float3[] positions, float[] radii, float[] neighborDists,
            int self, int maxNeighbors, float maxRadius, string label)
        {
            int expectedCount = ReferenceQuery(gridSize, origin, cellSize, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                self, maxNeighbors, maxRadius, out int[] expectedNeighbors, out float[] expectedDistances);

            CompareWithReference(false, gridSize, origin, cellSize, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                self, maxNeighbors, maxRadius, expectedCount, expectedNeighbors, expectedDistances,
                label + " public");
            CompareWithReference(true, gridSize, origin, cellSize, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                self, maxNeighbors, maxRadius, expectedCount, expectedNeighbors, expectedDistances,
                label + " compact");
        }

        private static void AssertAllAgentsBothPaths(
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            int[] cellStarts, int[] cellCounts, int[] sortedAgents,
            float3[] positions, float[] radii, float[] neighborDists,
            int maxNeighbors, float maxRadius, string label)
        {
            for (int self = 0; self < positions.Length; self++)
            {
                AssertBothPathsMatchReference(gridSize, origin, cellSize, dimension,
                    cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                    self, maxNeighbors, maxRadius, label + " self=" + self);
            }
        }

        private static void AssertPublicMatchesReference(
            int3 gridSize, float3 origin, float cellSize, CollisionDimension dimension,
            int[] cellStarts, int[] cellCounts, int[] sortedAgents,
            float3[] positions, float[] radii, float[] neighborDists,
            int self, int maxNeighbors, float maxRadius, string label)
        {
            int expectedCount = ReferenceQuery(gridSize, origin, cellSize, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                self, maxNeighbors, maxRadius, out int[] expectedNeighbors, out float[] expectedDistances);
            CompareWithReference(false, gridSize, origin, cellSize, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                self, maxNeighbors, maxRadius, expectedCount, expectedNeighbors, expectedDistances, label);
        }

        [TestCase(CollisionDimension.XY)]
        [TestCase(CollisionDimension.XZ)]
        [TestCase(CollisionDimension.XYZ)]
        public void Query_RowCompact_MatchesReference_AllDimensions(CollisionDimension dimension)
        {
            const int agentCount = 48;
            var rng = new Random((uint)(20261215 + (int)dimension * 977));
            var positions = new float3[agentCount];
            var radii = new float[agentCount];
            var neighborDists = new float[agentCount];
            float maxRadius = 0f;
            for (int i = 0; i < agentCount; i++)
            {
                positions[i] = new float3(
                    rng.NextFloat(-3f, 4.5f), rng.NextFloat(-2f, 4f), rng.NextFloat(-1.5f, 4f));
                radii[i] = (i % 3 == 0) ? 0.4f : rng.NextFloat(0.1f, 0.9f);
                neighborDists[i] = rng.NextFloat(0.2f, 3.2f);
                maxRadius = math.max(maxRadius, radii[i]);
            }

            int3 gridSize = BuildGrid(positions, 0.85f, dimension,
                out float3 origin, out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents);
            AssertAllAgentsBothPaths(gridSize, origin, 0.85f, dimension,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                5, maxRadius, "dims=" + dimension);
        }

        [Test]
        public void Query_FarReach_Boundaries_EmptyRows_AndOverflowGuard()
        {
            var gridSize = new int3(5, 4, 3);
            float3 origin = float3.zero;
            const float cellSize = 1f;
            var positions = new[]
            {
                new float3(0.05f, 0.05f, 0.05f),
                new float3(4.95f, 0.05f, 0.05f),
                new float3(0.05f, 3.95f, 0.05f),
                new float3(4.95f, 3.95f, 2.95f),
                new float3(0.05f, 0.05f, 2.95f),
            };
            var radii = new[] { 0f, 0.2f, 0.4f, 0.6f, 0.8f };
            var neighborDists = new[] { 1e12f, 1e12f, 1e12f, 1e12f, 1e12f };
            BuildInto(gridSize, origin, cellSize, CollisionDimension.XYZ, positions,
                out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents);

            Assert.That(cellCounts[NavNeighborGrid.Index(gridSize, new int3(1, 1, 0))], Is.EqualTo(0));
            AssertAllAgentsBothPaths(gridSize, origin, cellSize, CollisionDimension.XYZ,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                8, 0.8f, "boundary-far-reach");
        }

        [Test]
        public void Query_ZeroRadius_SingleCell_AndZeroThreshold()
        {
            var gridSize = new int3(1, 1, 1);
            var origin = new float3(-2f, 3f, 0f);
            const float cellSize = 5f;
            var positions = new[]
            {
                new float3(-1.9f, 3.1f, 2.4f),
                new float3(0f, 4f, 1f),
                new float3(2f, 7f, -1f),
            };
            var radii = new[] { 0f, 0f, 0f };
            var neighborDists = new[] { 2.5f, 2.5f, 2.5f };
            BuildInto(gridSize, origin, cellSize, CollisionDimension.XY, positions,
                out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents);

            AssertAllAgentsBothPaths(gridSize, origin, cellSize, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                4, 0f, "zero-radius-single-cell");

            var zeroDists = new[] { 0f, 0f, 0f };
            AssertAllAgentsBothPaths(gridSize, origin, cellSize, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, zeroDists,
                4, 0f, "zero-threshold");
        }

        [Test]
        public void Query_EqualDistanceOverCapacity_KeepsEarlierCandidates()
        {
            var positions = new[]
            {
                new float3(0f, 0f, 0f),
                new float3(-1f, 0f, 0f),
                new float3(1f, 0f, 0f),
                new float3(0f, -1f, 0f),
                new float3(0f, 1f, 0f),
            };
            var radii = new[] { 0.25f, 0.25f, 0.25f, 0.25f, 0.25f };
            var neighborDists = new[] { 2f, 2f, 2f, 2f, 2f };
            int3 gridSize = BuildGrid(positions, 1f, CollisionDimension.XY,
                out float3 origin, out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents);

            int expectedCount = ReferenceQuery(gridSize, origin, 1f, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 2, 0.25f, out int[] expectedNeighbors, out float[] expectedDistances);
            Assert.That(expectedCount, Is.EqualTo(2));
            Assert.That(expectedNeighbors, Is.EqualTo(new[] { 3, 1 }),
                "等距容量截断时先扫描到的候选保留，后来的等距候选不挤掉更早的");
            Assert.That(expectedDistances, Is.EqualTo(new[] { 1f, 1f }));
            CompareWithReference(false, gridSize, origin, 1f, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 2, 0.25f, expectedCount, expectedNeighbors, expectedDistances, "equal-cap2 public");
            CompareWithReference(true, gridSize, origin, 1f, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 2, 0.25f, expectedCount, expectedNeighbors, expectedDistances, "equal-cap2 compact");

            expectedCount = ReferenceQuery(gridSize, origin, 1f, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 3, 0.25f, out expectedNeighbors, out expectedDistances);
            Assert.That(expectedNeighbors, Is.EqualTo(new[] { 3, 1, 2 }));
            CompareWithReference(true, gridSize, origin, 1f, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 3, 0.25f, expectedCount, expectedNeighbors, expectedDistances, "equal-cap3 compact");
        }

        [Test]
        public void Query_HandcraftedNonCompact_KeepsLegacyPerCellContract()
        {
            var gridSize = new int3(2, 2, 1);
            float3 origin = float3.zero;
            const float cellSize = 1f;
            var positions = new[]
            {
                new float3(0.5f, 0.5f, 0f),
                new float3(1.5f, 0.5f, 0f),
                new float3(0.4f, 1.4f, 0f),
                new float3(1.4f, 1.4f, 0f),
                new float3(1.9f, 0.9f, 0f),
            };
            var radii = new[] { 0.3f, 0.5f, 0.2f, 0.4f, 0.6f };
            var neighborDists = new[] { 10f, 10f, 10f, 10f, 10f };
            // 手工构造：cellStarts 非单调、区间间有空洞且含诱饵，cellCounts 非前缀和布局。
            int[] cellStarts = { 4, 0, 7, 2 };
            int[] cellCounts = { 2, 1, 2, 0 };
            int[] sortedAgents = { 3, 1, 2, 3, 1, 2, 4, 4, 0 };

            int expectedCount = ReferenceQuery(gridSize, origin, cellSize, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 10, 0.6f, out int[] expectedNeighbors, out float[] expectedDistances);
            Assert.That(expectedCount, Is.EqualTo(4));
            // ReferenceQuery 返回 maxNeighbors 定长缓冲，仅前 expectedCount 项是有效结果，
            // 尾部零是未初始化填充而非被读入的诱饵；只比较有效前缀，保留原契约覆盖。
            var scannedNeighbors = new int[expectedCount];
            for (int i = 0; i < expectedCount; i++) scannedNeighbors[i] = expectedNeighbors[i];
            Assert.That(scannedNeighbors, Is.EquivalentTo(new[] { 1, 2, 3, 4 }),
                "旧合同只扫描每格声明的区间，空洞诱饵不得被读入");
            CompareWithReference(false, gridSize, origin, cellSize, CollisionDimension.XY,
                cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                0, 10, 0.6f, expectedCount, expectedNeighbors, expectedDistances, "handcrafted public self=0");

            for (int self = 0; self < positions.Length; self++)
            {
                AssertPublicMatchesReference(gridSize, origin, cellSize, CollisionDimension.XY,
                    cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                    self, 10, 0.6f, "handcrafted public self=" + self);
            }
        }

        [TestCase(CollisionDimension.XY)]
        [TestCase(CollisionDimension.XZ)]
        [TestCase(CollisionDimension.XYZ)]
        public void Query_RandomRepeated_AllAgents_MatchesReference(CollisionDimension dimension)
        {
            for (int round = 0; round < 3; round++)
            {
                int agentCount = 37 + round * 9;
                var rng = new Random((uint)(20261215 + (int)dimension * 977 + round * 31));
                var positions = new float3[agentCount];
                var radii = new float[agentCount];
                var neighborDists = new float[agentCount];
                float maxRadius = 0f;
                for (int i = 0; i < agentCount; i++)
                {
                    positions[i] = new float3(
                        rng.NextFloat(-4f, 4f), rng.NextFloat(-3f, 3f), rng.NextFloat(-2f, 2f));
                    radii[i] = (i % 3 == 0) ? 0.35f : rng.NextFloat(0.1f, 0.9f);
                    neighborDists[i] = (i % 7 == 0) ? 12f : rng.NextFloat(0f, 3.5f);
                    maxRadius = math.max(maxRadius, radii[i]);
                }

                float cellSize = (round % 2 == 0) ? 0.75f : 1.1f;
                int3 gridSize = BuildGrid(positions, cellSize, dimension,
                    out float3 origin, out int[] cellStarts, out int[] cellCounts, out int[] sortedAgents);
                int maxNeighbors = round == 1 ? 1 : 6;
                AssertAllAgentsBothPaths(gridSize, origin, cellSize, dimension,
                    cellStarts, cellCounts, sortedAgents, positions, radii, neighborDists,
                    maxNeighbors, maxRadius, "random dims=" + dimension + " round=" + round);
            }
        }

        [Test]
        public void NavAgentJob_CompactGrid_IsInternalByteDefaultZero()
        {
            var job = new NavAgentJob();
            Assert.That(job.CompactGrid, Is.EqualTo((byte)0));
            job.CompactGrid = 1;
            Assert.That(job.CompactGrid, Is.EqualTo((byte)1));
        }
    }
}
