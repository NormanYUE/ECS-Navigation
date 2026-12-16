using Ember.Collision;
using Ember.Core;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// ORCA 避障系统：邻居查询 + 约束构建 + 线性规划，输出写回
    /// <see cref="LinearVelocity"/>。路径跟随只给期望速度，本系统决定实际速度。
    ///
    /// 串行外壳负责：收拢稠密快照（顺手算包围盒）→ 调度建表 Job → 调度并行求解 → 写回列；
    /// 两个 Job 的 handle 链在同一次 OnTick 内 Complete，满足框架「不允许跨 tick 挂起 Job」的硬约束。
    ///
    /// 注册在固定步长 ticker 上：ORCA 的时间视界预测要求稳定步长。
    /// 工作区用 <c>Allocator.Persistent</c> 的 <c>NativeArray</c>：
    /// 只在代理数增长时重分配，稳态零分配。
    /// </summary>
    public sealed class NavAgentSystem : SystemBase
    {
        private const int BlockSize = 64;

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        private EntityQuery m_Query;

        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask()
                    .With<LocalTransform>()
                    .With<LinearVelocity>()
                    .With<NavAgent>()
                    .With<NavDesiredVelocity>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
        }

        // ---- 代理快照 ----
        private NativeArray<float3> m_Positions;
        private NativeArray<float3> m_Velocities;
        private NativeArray<float3> m_Preferred;
        private NativeArray<float3> m_NewVelocities;
        private NativeArray<float> m_Radii;
        private NativeArray<float> m_MaxSpeeds;
        private NativeArray<float> m_NeighborDists;
        private NativeArray<byte> m_Modes;
        private NativeArray<int> m_NeighborCounts;

        // ---- 均匀网格 ----
        private NativeArray<int> m_CellIndices;
        private NativeArray<int> m_CellCounts;
        private NativeArray<int> m_CellStarts;
        private NativeArray<int> m_CellCursors;
        private NativeArray<int> m_BlockTotals;
        private NativeArray<int> m_SortedAgents;

        // ---- 逐代理工作区 ----
        private NativeArray<int> m_NeighborIndices;
        private NativeArray<float> m_NeighborDistances;
        private NativeArray<NavOrcaLine> m_Lines;
        private NativeArray<NavOrcaLine> m_Scratch;

        private int m_AgentCapacity;
        private int m_CellCapacity;
        private int m_MaxNeighbors;

        protected override void DeclareAccess(AccessBuilder access) => access
            .Read<LocalTransform>()
            .Write<LinearVelocity>()
            .Read<NavAgent>()
            .Write<NavDesiredVelocity>()
            .Read<NavConfig>()
            .Read<NavWorld>()
            .Read<Static>()
            .Read<Disabled>();

        public override void OnDestroy()
        {
            Dispose(ref m_Positions);
            Dispose(ref m_Velocities);
            Dispose(ref m_Preferred);
            Dispose(ref m_NewVelocities);
            Dispose(ref m_Radii);
            Dispose(ref m_MaxSpeeds);
            Dispose(ref m_NeighborDists);
            Dispose(ref m_Modes);
            Dispose(ref m_NeighborCounts);
            Dispose(ref m_CellIndices);
            Dispose(ref m_CellCounts);
            Dispose(ref m_CellStarts);
            Dispose(ref m_CellCursors);
            Dispose(ref m_BlockTotals);
            Dispose(ref m_SortedAgents);
            m_GridValid = false;
            Dispose(ref m_NeighborIndices);
            Dispose(ref m_NeighborDistances);
            Dispose(ref m_Lines);
            Dispose(ref m_Scratch);
            base.OnDestroy();
        }

        protected override void OnTick(SystemContext ctx)
        {
            World world = ctx.World;
            if (!world.TryGetSingleton<NavConfig>(out Entity configOwner))
            {
                m_GridValid = false;
                return;
            }
            NavConfig config = world.GetComponent<NavConfig>(configOwner);

            ReadOnlyChunkList chunks = world.CompileQuery(m_Query).GetChunks();
            int agentCount = CountAgents(chunks);
            if (agentCount <= 0)
            {
                // 空世界：下次重返必须走全量 Build（稠密行已整体换代）。
                m_GridValid = false;
                return;
            }

            EnsureCapacity(agentCount, config);
            // 距离场指针先解析：若此处抛异常，本 tick 还没有任何已调度的 Job 需要 Complete。
            LoadObstacleField(world);
            JobHandle gridBuild = Gather(chunks, config, ctx.DeltaTime);

            var job = new NavAgentJob
            {
                Positions = m_Positions,
                Velocities = m_Velocities,
                Preferred = m_Preferred,
                Radii = m_Radii,
                MaxSpeeds = m_MaxSpeeds,
                NeighborDists = m_NeighborDists,
                Modes = m_Modes,
                NewVelocities = m_NewVelocities,
                NeighborCounts = m_NeighborCounts,
                GridSize = m_GridSize,
                GridOrigin = m_GridOrigin,
                CellSize = m_CellSize,
                MaxRadius = m_MaxRadius,
                CellStarts = m_CellStarts,
                CellCounts = m_CellCounts,
                SortedAgents = m_SortedAgents,
                NeighborIndices = m_NeighborIndices,
                NeighborDistances = m_NeighborDistances,
                Lines = m_Lines,
                Scratch = m_Scratch,
                MaxNeighbors = m_MaxNeighbors,
                MaxLines = m_MaxNeighbors + 1,
                TimeHorizon = config.TimeHorizon,
                TimeHorizonObst = config.TimeHorizonObst,
                TimeStep = ctx.DeltaTime,
                Dimension = config.Dimension,
                DistanceFieldPtr = m_DistanceFieldPtr,
                ObstacleGrid = m_ObstacleGrid,
                DistanceBits = m_DistanceBits,
                MaxBakeRadius = m_MaxBakeRadius,
                // 本系统的 BuildNeighborGrid 保证网格按紧凑布局构建，固定由本系统置 1。
                CompactGrid = 1,
            };
            // 建表/刷新 Job 与求解 Job 在同一 tick 内完成：handle 依赖保证建表先于求解，
            // 只在这里 Complete 一次，不跨 tick 挂起。
            job.Schedule(agentCount, BlockSize, gridBuild).Complete();

            // Complete 成功才标记有效并记录代理数/维度；失效路径不会留下半成品
            // （刷新 Job 要么零工作、要么完整重建计数与散布后才返回）。
            m_GridValid = true;
            m_LastAgentCount = agentCount;
            m_LastDimension = config.Dimension;

            WriteBack(chunks);
        }

        // ---- 串行外壳 ----

        private static int CountAgents(ReadOnlyChunkList chunks)
        {
            int total = 0;
            for (int i = 0; i < chunks.Count; i++) total += chunks[i].Count;
            return total;
        }

        /// <summary>
        /// 收拢稠密快照；顺手在同一趟里算包围盒与最大半径（消除单独的包围盒扫描）。
        /// 每 chunk 只取一次 <c>ChunkColumn&lt;T&gt;.UnsafePtr</c> 的 typed 裸指针
        /// （构造步长 = sizeof(T)，行序与逐行 At(row) 一致），指针仅在本次 Gather
        /// 与同 tick 的 Job 依赖链内有效，不做跨 tick 缓存。
        /// 逐行复制与 min/max 聚合放进无状态 <see cref="NavAgentSnapshot.GatherChunk"/>，
        /// 由 Burst ILPP direct-call 在主线程同步执行，不新增 Job 调度或 Complete。
        /// </summary>
        /// <returns>网格建表 Job 的 handle，交给 NavAgentJob 作依赖。</returns>
        private unsafe JobHandle Gather(ReadOnlyChunkList chunks, in NavConfig config, float deltaTime)
        {
            int cursor = 0;
            float maxRadius = 0f;
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);

            // 工作区底层指针在循环前一次取址，逐行裸指针写，避开 NativeArray 每行边界检查；
            // 仅本 tick 作用域（EnsureCapacity 已在本 tick 定版容量，期间无重分配）。
            float3* positions = (float3*)m_Positions.GetUnsafePtr();
            float3* velocities = (float3*)m_Velocities.GetUnsafePtr();
            float3* preferred = (float3*)m_Preferred.GetUnsafePtr();
            float* radii = (float*)m_Radii.GetUnsafePtr();
            float* maxSpeeds = (float*)m_MaxSpeeds.GetUnsafePtr();
            float* neighborDists = (float*)m_NeighborDists.GetUnsafePtr();
            byte* modes = (byte*)m_Modes.GetUnsafePtr();
            NavVelocityConfig velocityConfig = config.VelocitySmoothing;

            for (int i = 0; i < chunks.Count; i++)
            {
                Chunk chunk = chunks[i];
                if (chunk.Count <= 0) continue;

                LocalTransform* transforms = (LocalTransform*)chunk.GetColumn<LocalTransform>().UnsafePtr;
                LinearVelocity* chunkVelocities = (LinearVelocity*)chunk.GetColumn<LinearVelocity>().UnsafePtr;
                NavAgent* agents = (NavAgent*)chunk.GetColumn<NavAgent>().UnsafePtr;
                NavDesiredVelocity* desired = (NavDesiredVelocity*)chunk.GetColumn<NavDesiredVelocity>().UnsafePtr;
                int count = chunk.Count;
                NavAgentSnapshot.GatherChunk(
                    transforms,
                    chunkVelocities,
                    agents,
                    desired,
                    count,
                    positions + cursor,
                    velocities + cursor,
                    preferred + cursor,
                    radii + cursor,
                    maxSpeeds + cursor,
                    neighborDists + cursor,
                    modes + cursor,
                    ref maxRadius,
                    ref min,
                    ref max);

                if (velocityConfig.Enabled)
                {
                    for (int row = 0; row < count; row++)
                    {
                        int agentIndex = cursor + row;
                        NavDesiredVelocity state = desired[row];
                        preferred[agentIndex] = NavVelocityMath.Smooth(
                            preferred[agentIndex],
                            deltaTime,
                            in velocityConfig,
                            maxSpeeds[agentIndex],
                            ref state.VelocityState);
                        desired[row] = state;
                    }
                }
                cursor += count;
            }

            return BuildNeighborGrid(cursor, maxRadius, min, max, config);
        }

        /// <summary>
        /// 求网格参数并调度建表 / 增量刷新 Job（Count/Scan/Scatter 在 Job 内执行，保序语义不变）。
        /// NeighborCellSize &lt;= 0 时仍取 2 × 最大半径，默认语义与旧版一致。
        ///
        /// 增量刷新条件（全部满足才置 Mode=1 走 NavNeighborGrid.Refresh，否则 Mode=0 全量 Build）：
        /// 上次建表成功、代理数不变、网格布局（origin/size/cellSize/dimension）逐字段相同、
        /// 期间无任何工作区重分配。Refresh 内部逐行重算当前格与旧 CellIndices 比较：
        /// 全部相同则零工作返回；有变化则 ±1 计数后走既有 ScanSerial+Scatter 稳定重建，
        /// 结果与同输入全量 Build 位级一致。
        /// </summary>
        private JobHandle BuildNeighborGrid(int agentCount, float maxRadius,
            float3 min, float3 max, in NavConfig config)
        {
            // 本 tick 布局先落局部量；字段此刻仍是上一帧成功建表的值，直接用于比较。
            float cellSize = config.NeighborCellSize > 0f
                ? config.NeighborCellSize
                : NavNeighborGrid.SuggestCellSize(maxRadius);
            float3 origin = min;
            int3 gridSize = NavNeighborGrid.ResolveGridSize(min, max, cellSize, config.Dimension);
            int cellCount = CheckedGridCellCount(gridSize);

            bool layoutUnchanged = m_GridValid
                && agentCount == m_LastAgentCount
                && gridSize.Equals(m_GridSize)
                && origin.Equals(m_GridOrigin)
                && cellSize.Equals(m_CellSize)
                && config.Dimension == m_LastDimension
                && m_CellIndices.IsCreated && m_CellIndices.Length >= agentCount
                && m_SortedAgents.IsCreated && m_SortedAgents.Length >= agentCount
                && m_CellCounts.IsCreated && m_CellCounts.Length >= cellCount
                && m_CellStarts.IsCreated && m_CellStarts.Length >= cellCount
                && m_CellCursors.IsCreated && m_CellCursors.Length >= cellCount
                && m_BlockTotals.IsCreated;

            // 调度前先失效：只有本次 Complete 成功后才重新置 true，
            // Job 抛异常 / 未执行时下一 tick 必然走全量 Build，不会误用半代状态。
            m_GridValid = false;

            // 比较完成，提交本 tick 布局。
            m_CellSize = cellSize;
            m_MaxRadius = maxRadius;
            m_GridOrigin = origin;
            m_GridSize = gridSize;
            EnsureGridCapacity(cellCount);

            var buildJob = new NavNeighborGridBuildJob
            {
                Positions = m_Positions,
                CellIndices = m_CellIndices,
                CellCounts = m_CellCounts,
                CellStarts = m_CellStarts,
                CellCursors = m_CellCursors,
                BlockTotals = m_BlockTotals,
                SortedAgents = m_SortedAgents,
                GridSize = m_GridSize,
                GridOrigin = m_GridOrigin,
                CellSize = m_CellSize,
                Dimension = config.Dimension,
                AgentCount = agentCount,
                CellCount = cellCount,
                BlockSize = BlockSize,
                Mode = layoutUnchanged ? (byte)1 : (byte)0,
            };
            return buildJob.Schedule();
        }

        /// <summary>
        /// 取当前帧的距离场给 Job 采样。未烘焙时置空数组 —— Job 侧采样直接返回 false，
        /// 静态障碍约束整体跳过（可能跨帧挂起的 NativeArray 视图不会被缓存）。
        /// </summary>
        private unsafe void LoadObstacleField(World world)
        {
            m_ObstacleGrid = default;
            m_DistanceBits = 8;
            m_MaxBakeRadius = 1f;
            m_DistanceFieldPtr = 0L;

            if (!world.TryGetNavWorld(out NavWorldView view) || !view.IsReady) return;

            NavWorld state = view.StateSnapshot;
            m_ObstacleGrid = view.Grid;
            m_DistanceBits = state.DistanceBits;
            m_MaxBakeRadius = math.max(state.MaxBakeRadius, 1e-6f);
            m_DistanceFieldPtr = state.DistanceBits == 16
                ? (long)world.GetBuffer<ushort>(state.Distance).UnsafePtr
                : (long)world.GetBuffer<byte>(state.Distance).UnsafePtr;
        }

        private unsafe void WriteBack(ReadOnlyChunkList chunks)
        {
            int cursor = 0;
            // 与 Gather 同构：源快照循环前一次取址，目标列每 chunk 一次 typed 裸指针。
            float3* newVelocities = (float3*)m_NewVelocities.GetUnsafePtr();
            for (int i = 0; i < chunks.Count; i++)
            {
                Chunk chunk = chunks[i];
                if (chunk.Count <= 0) continue;

                LinearVelocity* velocities = (LinearVelocity*)chunk.GetColumn<LinearVelocity>().UnsafePtr;
                int count = chunk.Count;
                NavAgentSnapshot.WriteBackChunk(newVelocities + cursor, velocities, count);
                cursor += count;
            }
        }

        // ---- 容量 ----

        /// <summary>
        /// 代理侧容量：所有按代理下标寻址的数组（含 m_CellIndices —— 它按代理逐个写入，
        /// 必须与 m_SortedAgents 同容量，跟 cell 分配解耦，格数不变代理增加也安全）。
        /// 几何增长；long  intermediate 防 int 上溢回绕，超 int.MaxValue 直接抛出而非静默截断。
        /// </summary>
        private void EnsureCapacity(int agentCount, in NavConfig config)
        {
            if (agentCount > m_AgentCapacity)
            {
                // 代理侧工作区重分配：m_CellIndices 换代，增量刷新不可信。
                m_GridValid = false;
                m_AgentCapacity = GrowCapacity(m_AgentCapacity, agentCount, 64);
                Reallocate(ref m_Positions, m_AgentCapacity);
                Reallocate(ref m_Velocities, m_AgentCapacity);
                Reallocate(ref m_Preferred, m_AgentCapacity);
                Reallocate(ref m_NewVelocities, m_AgentCapacity);
                Reallocate(ref m_Radii, m_AgentCapacity);
                Reallocate(ref m_MaxSpeeds, m_AgentCapacity);
                Reallocate(ref m_NeighborDists, m_AgentCapacity);
                Reallocate(ref m_Modes, m_AgentCapacity);
                Reallocate(ref m_NeighborCounts, m_AgentCapacity);
                Reallocate(ref m_SortedAgents, m_AgentCapacity);
                Reallocate(ref m_CellIndices, m_AgentCapacity);
            }



            int maxNeighbors = math.max(1, config.MaxNeighbors);
            long neighborCapacity = (long)m_AgentCapacity * maxNeighbors;
            long lineCapacity = (long)m_AgentCapacity * (maxNeighbors + 1L);
            if (maxNeighbors == m_MaxNeighbors
                && m_Lines.IsCreated
                && m_Lines.Length >= lineCapacity)
                return;

            // 先验证两对工作区长度，避免 line 过大时已经分配了 neighbor 缓冲区。
            int checkedNeighborCapacity = CheckedLength(neighborCapacity);
            int checkedLineCapacity = CheckedLength(lineCapacity);
            m_MaxNeighbors = maxNeighbors;
            Reallocate(ref m_NeighborIndices, checkedNeighborCapacity);
            Reallocate(ref m_NeighborDistances, checkedNeighborCapacity);
            Reallocate(ref m_Lines, checkedLineCapacity);
            Reallocate(ref m_Scratch, checkedLineCapacity);
        }

        /// <summary>
        /// 格侧容量：几何增长消除包围盒微增（cellCount +1）导致的整体重分配。
        /// 实际用量仍按 cellCount 循环，容量只影响分配次数；blockTotals 与格数组同容量基。
        /// </summary>
        private void EnsureGridCapacity(int cellCount)
        {
            if (m_CellCounts.IsCreated && m_CellCounts.Length >= cellCount) return;

            // 格侧工作区重分配：cellCounts/starts/cursors 换代，增量刷新不可信。
            m_GridValid = false;
            int cellCapacity = GrowCapacity(m_CellCapacity, cellCount, 64);
            m_CellCapacity = cellCapacity;
            Reallocate(ref m_CellCounts, cellCapacity);
            Reallocate(ref m_CellStarts, cellCapacity);
            Reallocate(ref m_CellCursors, cellCapacity);
            Reallocate(ref m_BlockTotals, (int)(((long)cellCapacity + BlockSize - 1) / BlockSize + 1));
        }

        /// <summary>几何增长：max(需求, 旧容量×2, 下限)，long 运算防回绕。</summary>
        internal static int GrowCapacity(int current, int needed, int minimum)
        {
            long grown = (long)current * 2;
            if (grown < needed) grown = needed;
            if (grown < minimum) grown = minimum;
            return grown > int.MaxValue ? int.MaxValue : (int)grown;
        }

        internal static int CheckedLength(long length)
        {
            if (length < 0 || length > int.MaxValue)
                throw new System.OverflowException(
                    $"NavAgentSystem: workspace length {length} is negative or exceeds int.MaxValue.");
            return (int)length;
        }

        /// <summary>
        /// 网格格总数：逐轴校验为正，checked 逐步相乘防 int 回绕；
        /// 上限为 int.MaxValue - (BlockSize - 1)，保证 BlockScan 的
        /// BlockCount/BlockEnd 中 int + blockSize 偏移不回绕。
        /// </summary>
        internal static int CheckedGridCellCount(int3 gridSize)
        {
            if (gridSize.x <= 0 || gridSize.y <= 0 || gridSize.z <= 0)
                throw new System.OverflowException(
                    $"NavAgentSystem: grid dimensions ({gridSize.x}, {gridSize.y}, {gridSize.z}) must be positive.");

            int cellCount = checked(gridSize.x * gridSize.y);
            cellCount = checked(cellCount * gridSize.z);

            int maxCellCount = int.MaxValue - (BlockSize - 1);
            if (cellCount > maxCellCount)
                throw new System.OverflowException(
                    $"NavAgentSystem: grid cell count {cellCount} exceeds block-scan limit {maxCellCount}.");
            return cellCount;
        }

        // ---- 字段 ----

        private int3 m_GridSize;
        private float3 m_GridOrigin;
        private float m_CellSize = 1f;
        private float m_MaxRadius = 1f;

        // ---- 增量刷新状态（仅实例成员，无静态） ----
        // m_GridValid 只在上一次建表 Job 成功 Complete 后置 true；
        // 任何重分配 / 布局变化 / 代理数变化 / 维度变化都会先置 false。
        // 布局比较直接复用 m_GridSize / m_GridOrigin / m_CellSize 的上一帧值，不另存镜像。
        private bool m_GridValid;
        private int m_LastAgentCount = -1;
        private CollisionDimension m_LastDimension;

        private long m_DistanceFieldPtr;
        private NavGrid m_ObstacleGrid;
        private byte m_DistanceBits = 8;
        private float m_MaxBakeRadius = 1f;

        private static void Reallocate<T>(ref NativeArray<T> array, int length)
            where T : unmanaged
        {
            if (array.IsCreated) array.Dispose();
            array = new NativeArray<T>(length, Allocator.Persistent);
        }

        private static void Dispose<T>(ref NativeArray<T> array) where T : unmanaged
        {
            if (array.IsCreated) array.Dispose();
            array = default;
        }
    }
}
