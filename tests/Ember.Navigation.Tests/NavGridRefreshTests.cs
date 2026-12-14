using System;
using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 增量刷新对拍：直接调用生产代码的同一组纯函数 / 指针接口
    /// （NavNeighborGrid.Build / Refresh / CellOf / Index，internal 经 InternalsVisibleTo 可见），
    /// 把 Refresh 的结果与「同输入全量 Build」逐数组对比 —— cellIndices / cellCounts /
    /// cellStarts / sortedAgents 必须位级一致。测试不重写被测逻辑。
    ///
    /// 覆盖：不动、格内移动、越格交换、同数量重排（行内容换代）、代理增减后的
    /// 全量 Build 回基线、更换 origin / 维度、XY / XZ / XYZ 三维度、多帧随机对拍。
    /// 「未变化时确实跳过」通过 Refresh 返回 false + 数组逐位不变断言。
    /// </summary>
    [TestFixture]
    public unsafe class NavGridRefreshTests
    {
        private const int BlockSize = 64;
        private const float CellSize = 1f;

        private CollisionDimension m_Dimension = CollisionDimension.XY;

        // ---- 工作区（managed 数组 + fixed 指针，与 NavNeighborGridTests 同构） ----

        private float3[] m_Positions;
        private int[] m_CellIndices;
        private int[] m_CellCounts;
        private int[] m_CellStarts;
        private int[] m_Cursors;
        private int[] m_BlockTotals;
        private int[] m_SortedAgents;
        private int3 m_GridSize;
        private float3 m_Origin;
        private int m_CellCount;

        [SetUp]
        public void SetUp()
        {
            m_Dimension = CollisionDimension.XY;
        }

        /// <summary>按给定位置与维度全量建表（生产 Build），并把布局/数组固化到工作区。</summary>
        private void FullBuild(float3[] positions, CollisionDimension dimension, float3 origin)
        {
            m_Dimension = dimension;
            m_Positions = (float3[])positions.Clone();
            m_Origin = origin;
            m_GridSize = NavNeighborGrid.ResolveGridSize(
                MinOf(positions), MaxOf(positions), CellSize, dimension);
            m_CellCount = NavNeighborGrid.CellCount(m_GridSize);

            m_CellIndices = new int[positions.Length];
            m_CellCounts = new int[m_CellCount];
            m_CellStarts = new int[m_CellCount];
            m_Cursors = new int[m_CellCount];
            m_BlockTotals = new int[(m_CellCount + BlockSize - 1) / BlockSize + 1];
            m_SortedAgents = new int[positions.Length];

            RunBuild(m_Positions, m_GridSize, m_Origin, CellSize, dimension, m_CellCount,
                m_CellIndices, m_CellCounts, m_CellStarts, m_Cursors, m_BlockTotals, m_SortedAgents);
        }

        /// <summary>在既有布局上增量刷新（生产 Refresh）；返回是否实际重建。</summary>
        private bool Refresh(float3[] newPositions)
        {
            Array.Copy(newPositions, m_Positions, newPositions.Length);
            bool changed;
            fixed (float3* pos = m_Positions)
            fixed (int* indices = m_CellIndices)
            fixed (int* counts = m_CellCounts)
            fixed (int* starts = m_CellStarts)
            fixed (int* cursors = m_Cursors)
            fixed (int* totals = m_BlockTotals)
            fixed (int* sorted = m_SortedAgents)
            {
                changed = NavNeighborGrid.Refresh(
                    m_GridSize, m_Origin, CellSize, m_Dimension, pos, m_Positions.Length,
                    indices, counts, m_CellCount, starts, cursors, totals, BlockSize, sorted);
            }
            return changed;
        }

        private static void RunBuild(
            float3[] positions, int3 gridSize, float3 origin, float cellSize,
            CollisionDimension dimension, int cellCount,
            int[] cellIndices, int[] cellCounts, int[] cellStarts, int[] cursors,
            int[] blockTotals, int[] sortedAgents)
        {
            fixed (float3* pos = positions)
            fixed (int* indices = cellIndices)
            fixed (int* counts = cellCounts)
            fixed (int* starts = cellStarts)
            fixed (int* cursorPtr = cursors)
            fixed (int* totals = blockTotals)
            fixed (int* sorted = sortedAgents)
            {
                NavNeighborGrid.Build(gridSize, origin, cellSize, dimension, pos,
                    positions.Length, indices, counts, starts, cursorPtr, totals,
                    BlockSize, sorted);
            }
        }

        /// <summary>对拍：当前工作区四个数组必须与「同位置全量 Build」位级一致。</summary>
        private void AssertMatchesFullBuild(string context)
        {
            var expectedIndices = new int[m_Positions.Length];
            var expectedCounts = new int[m_CellCount];
            var expectedStarts = new int[m_CellCount];
            var expectedCursors = new int[m_CellCount];
            var expectedTotals = new int[(m_CellCount + BlockSize - 1) / BlockSize + 1];
            var expectedSorted = new int[m_Positions.Length];

            RunBuild(m_Positions, m_GridSize, m_Origin, CellSize, m_Dimension, m_CellCount,
                expectedIndices, expectedCounts, expectedStarts, expectedCursors,
                expectedTotals, expectedSorted);

            Assert.That(m_CellIndices, Is.EqualTo(expectedIndices), context + ": cellIndices");
            Assert.That(m_CellCounts, Is.EqualTo(expectedCounts), context + ": cellCounts");
            Assert.That(m_CellStarts, Is.EqualTo(expectedStarts), context + ": cellStarts");
            Assert.That(m_SortedAgents, Is.EqualTo(expectedSorted), context + ": sortedAgents");
        }

        private static float3 MinOf(float3[] positions)
        {
            var min = new float3(float.MaxValue);
            for (int i = 0; i < positions.Length; i++) min = math.min(min, positions[i]);
            return min;
        }

        private static float3 MaxOf(float3[] positions)
        {
            var max = new float3(float.MinValue);
            for (int i = 0; i < positions.Length; i++) max = math.max(max, positions[i]);
            return max;
        }

        private static float3[] Positions(params (float x, float y, float z)[] pts)
        {
            var result = new float3[pts.Length];
            for (int i = 0; i < pts.Length; i++) result[i] = new float3(pts[i].x, pts[i].y, pts[i].z);
            return result;
        }

        // ---- 用例 ----

        [Test]
        public void Refresh_NoMovement_SkipsAndStaysIdentical()
        {
            var positions = Positions((0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f));
            FullBuild(positions, CollisionDimension.XY, float3.zero);
            var indicesBefore = (int[])m_CellIndices.Clone();
            var countsBefore = (int[])m_CellCounts.Clone();
            var startsBefore = (int[])m_CellStarts.Clone();
            var sortedBefore = (int[])m_SortedAgents.Clone();

            bool changed = Refresh(positions);

            Assert.That(changed, Is.False, "unchanged positions must skip rebuild");
            Assert.That(m_CellIndices, Is.EqualTo(indicesBefore), "cellIndices untouched");
            Assert.That(m_CellCounts, Is.EqualTo(countsBefore), "cellCounts untouched");
            Assert.That(m_CellStarts, Is.EqualTo(startsBefore), "cellStarts untouched");
            Assert.That(m_SortedAgents, Is.EqualTo(sortedBefore), "sortedAgents untouched");
            AssertMatchesFullBuild("no-movement");
        }

        [Test]
        public void Refresh_MovementWithinSameCell_SkipsAndStaysIdentical()
        {
            // 同格内移动：0.5→0.9（cell 0），3.2→3.9（cell 3）—— 格归属不变
            var initial = Positions((0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f));
            FullBuild(initial, CollisionDimension.XY, float3.zero);
            var moved = Positions((0.9f, 0.2f, 0f), (3.9f, 1.1f, 0f), (7.9f, 0.4f, 0f));

            bool changed = Refresh(moved);

            Assert.That(changed, Is.False, "in-cell movement must not rebuild");
            AssertMatchesFullBuild("in-cell-movement");
        }

        [Test]
        public void Refresh_CrossCellSwap_RebuildsToFullBuild()
        {
            var initial = Positions((0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f));
            FullBuild(initial, CollisionDimension.XY, float3.zero);
            // 0 号跨到 cell 3 区，1 号跨到 cell 0 区（交换）
            var moved = Positions((3.4f, 1.2f, 0f), (0.8f, 0.9f, 0f), (7.9f, 0.4f, 0f));

            bool changed = Refresh(moved);

            Assert.That(changed, Is.True, "cross-cell movement must rebuild");
            AssertMatchesFullBuild("cross-cell-swap");
        }

        [Test]
        public void Refresh_SameCountRebuild_RowsReassigned_JudgedByActualCells()
        {
            // 同数量「销毁重建」：行数不变，但每行的实际位置全部换代。
            // 判定必须基于逐行实际归格，而不是行数或速度。
            var initial = Positions((0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f));
            FullBuild(initial, CollisionDimension.XY, float3.zero);
            var rebuilt = Positions((9.5f, 8.5f, 0f), (0.2f, 6.7f, 0f), (5.9f, 2.4f, 0f));

            bool changed = Refresh(rebuilt);

            Assert.That(changed, Is.True, "reassigned rows must be judged by actual cells");
            AssertMatchesFullBuild("same-count-rebuild");
        }

        [Test]
        public void Refresh_AgentCountChange_InvalidatesBaselineToFullBuild()
        {
            // 代理增减在系统层走全量 Build（布局/容量判定）；网格层验证：
            // 增减后的位置集合用全量 Build 重基线后，Refresh 仍能与其位级一致。
            var initial = Positions((0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f));
            FullBuild(initial, CollisionDimension.XY, float3.zero);

            var grown = Positions(
                (0.5f, 0.5f, 0f), (3.2f, 1.7f, 0f), (7.9f, 0.4f, 0f),
                (12.3f, 4.8f, 0f), (5.1f, 9.2f, 0f));
            FullBuild(grown, CollisionDimension.XY, MinOf(grown)); // 系统层：新布局 → 全量
            AssertMatchesFullBuild("agent-grown-fullbuild");

            bool changed = Refresh(grown);
            Assert.That(changed, Is.False, "identical positions after re-baseline must skip");
            AssertMatchesFullBuild("agent-grown-skip");
        }

        [Test]
        public void Refresh_OriginChange_SystemLevelInvalidation_HandledByFullBuild()
        {
            // origin 变化在系统层 conservative 失效 → 全量 Build。
            // 网格层验证新 origin 下全量 Build 的正确性（Refresh 契约要求同布局，不在此测）。
            var positions = Positions((2.5f, 2.5f, 0f), (8.2f, 7.7f, 0f));
            FullBuild(positions, CollisionDimension.XY, float3.zero);
            FullBuild(positions, CollisionDimension.XY, new float3(2f, 2f, 0f)); // 新 origin
            AssertMatchesFullBuild("origin-change-fullbuild");
        }

        [Test]
        public void Refresh_AllDimensions_MatchFullBuild()
        {
            var initial = Positions(
                (0.5f, 0.5f, 0.5f), (3.2f, 1.7f, 2.2f), (7.9f, 0.4f, 5.4f), (2.1f, 6.3f, 1.8f));
            var moved = Positions(
                (3.4f, 1.2f, 2.9f), (0.8f, 6.9f, 0.3f), (7.9f, 0.4f, 5.4f), (9.1f, 2.3f, 6.8f));

            foreach (var dimension in new[]
                     { CollisionDimension.XY, CollisionDimension.XZ, CollisionDimension.XYZ })
            {
                FullBuild(initial, dimension, float3.zero);
                bool changed = Refresh(moved);
                Assert.That(changed, Is.True, dimension + ": movement must rebuild");
                AssertMatchesFullBuild(dimension.ToString());
            }
        }

        [Test]
        public void Refresh_MultiFrameRandom_StaysBitIdenticalToFullBuild()
        {
            var random = new System.Random(20261214);
            var positions = new float3[40];
            for (int i = 0; i < positions.Length; i++)
                positions[i] = new float3(
                    (float)(random.NextDouble() * 20f - 10f),
                    (float)(random.NextDouble() * 20f - 10f), 0f);

            FullBuild(positions, CollisionDimension.XY, float3.zero);

            for (int frame = 0; frame < 30; frame++)
            {
                // 每帧随机扰动：小幅（多为格内/不动）+  occasional 大幅（越格）
                float amplitude = frame % 5 == 0 ? 8f : 0.6f;
                for (int i = 0; i < positions.Length; i++)
                {
                    float3 delta = new float3(
                        (float)((random.NextDouble() * 2 - 1) * amplitude),
                        (float)((random.NextDouble() * 2 - 1) * amplitude), 0f);
                    positions[i] = positions[i] + delta;
                }

                bool changed = Refresh(positions);
                AssertMatchesFullBuild($"frame-{frame}-changed={changed}");

                if (frame % 5 == 0)
                    Assert.That(changed, Is.True, $"frame {frame}: large motion must rebuild");
            }
        }
    }
}
