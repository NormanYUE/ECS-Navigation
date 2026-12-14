using Ember.Collision;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 均匀网格建表 / 增量刷新 Job：Mode 依用量择一 ——
    /// Mode=0（默认）走全量 <see cref="NavNeighborGrid.Build"/>（Count → 前缀和 → Scatter，
    /// 格计数清零、代理按下标序入格、同格内按下标升序）；
    /// Mode=1 走 <see cref="NavNeighborGrid.Refresh"/> 增量刷新（布局与代理数未变时
    /// 逐行比较格归属：全部相同零工作，有变化则 ±1 计数后 ScanSerial+Scatter 稳定重建）。
    /// 仅包内使用，不增加公共 API。
    ///
    /// Schedule 返回的 JobHandle 作为依赖传给 NavAgentJob.Schedule(..., handle)，
    /// 两者在同一次 OnTick 内一起 Complete，不跨 tick 挂起。
    ///
    /// 依赖标记：Positions 只读；其余整型数组在算法内既有读也有写
    /// （CellIndices 被 Count 写、Scatter 读；CellCursors 被 Scatter 读写），
    /// 因此一律不加 WriteOnly / NativeDisableSafetyChecks —— 串行 IJob 的 NativeArray
    /// 字段自动参与依赖分析，也不存在 IJobParallelFor 的元素范围限制。
    ///
    /// 长度契约由 NavAgentSystem 的容量管理保证：
    /// CellIndices / SortedAgents 长度 ≥ AgentCount；
    /// CellCounts / CellStarts / CellCursors 长度 ≥ 格数；
    /// BlockTotals 长度 ≥ BlockCount(格数, BlockSize) + 1。
    /// </summary>
    [BurstCompile]
    internal unsafe struct NavNeighborGridBuildJob : IJob
    {
        [ReadOnly] public NativeArray<float3> Positions;

        /// <summary>每代理的格下标：Count 阶段写，Scatter 阶段读。</summary>
        public NativeArray<int> CellIndices;

        /// <summary>每格代理数：Count 阶段清零并累加。</summary>
        public NativeArray<int> CellCounts;

        /// <summary>每格在 sortedAgents 中的起始下标：前缀和阶段写。</summary>
        public NativeArray<int> CellStarts;

        /// <summary>散布游标：Scatter 阶段先读 cellStarts 初始化，再逐代理读写。</summary>
        public NativeArray<int> CellCursors;

        /// <summary>块前缀和：BlockScan 阶段写。</summary>
        public NativeArray<int> BlockTotals;

        /// <summary>按格散布后的代理下标：Scatter 阶段写。</summary>
        public NativeArray<int> SortedAgents;

        public int3 GridSize;
        public float3 GridOrigin;
        public float CellSize;
        public CollisionDimension Dimension;
        public int AgentCount;

        /// <summary>Refresh 模式的格总数（Build 模式由 NavNeighborGrid.CellCount 自算）。</summary>
        public int CellCount;

        public int BlockSize;

        /// <summary>0 = 全量 Build；1 = 增量 Refresh。由 NavAgentSystem 依布局/容量可复用性设定。</summary>
        public byte Mode;

        public void Execute()
        {
            float3* positions = (float3*)Positions.GetUnsafeReadOnlyPtr();
            int* cellIndices = (int*)CellIndices.GetUnsafePtr();
            int* cellCounts = (int*)CellCounts.GetUnsafePtr();
            int* cellStarts = (int*)CellStarts.GetUnsafePtr();
            int* cellCursors = (int*)CellCursors.GetUnsafePtr();
            int* blockTotals = (int*)BlockTotals.GetUnsafePtr();
            int* sortedAgents = (int*)SortedAgents.GetUnsafePtr();

            if (Mode != 0)
            {
                NavNeighborGrid.Refresh(
                    GridSize, GridOrigin, CellSize, Dimension, positions, AgentCount,
                    cellIndices, cellCounts, CellCount,
                    cellStarts, cellCursors, blockTotals, BlockSize, sortedAgents);
                return;
            }

            NavNeighborGrid.Build(
                GridSize, GridOrigin, CellSize, Dimension, positions, AgentCount,
                cellIndices, cellCounts, cellStarts, cellCursors, blockTotals,
                BlockSize, sortedAgents);
        }
    }
}
