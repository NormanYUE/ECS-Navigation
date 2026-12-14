using System.Diagnostics;
using Ember.Core;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 导航位置投影：把越出可行走区的代理沿<b>同侧</b>外推逐体素纠正回可走体素，
    /// 走不到就保持原位（计入 <see cref="ProjectionTickStats.UnresolvedAgents"/>），
    /// <b>永不跨墙瞬移</b>。
    ///
    /// <b>为什么需要</b>：ORCA 是软约束 —— 它求的是「尽量不撞」的速度，不保证结果落在
    /// 可行走区内。真正挡住「位置写进墙里」的是积分前的那道速度裁剪
    /// （<see cref="NavWallConstraintSystem"/>）；本系统是它没接上时的兜底，
    /// 也覆盖烘焙变更、传送、出生点落进墙里这类速度约束管不到的情形。
    ///
    /// <b>为什么不再「就近瞬移」</b>：旧实现按环壳取<b>第一个</b>可走体素，1.5 m 的薄墙两侧
    /// 都在 <see cref="MaxSearchRings"/> 的范围内 —— 代理会被直接甩到墙的另一侧（验收里的
    /// 「闪出墙外」）。现在只沿距离场梯度给出的同侧方向逐体素走，每步都要求候选体素未被占据，
    /// 一旦被占据体素挡住就停下：宁可这一 tick 不纠正，也不许跨过墙。
    ///
    /// <b>为什么纠正时连带清速度法向</b>：只改位置的话，速度仍指着墙，下一帧照样顶进去，
    /// 形成「顶墙 → 拉回 → 再顶」的每帧阶跃。清掉法向、留下切向，代理就沿墙滑出去。
    ///
    /// <b>为什么同 tick 写 LocalToWorld</b>：只写 <c>LocalTransform</c> 时世界矩阵仍是纠正前的
    /// 位置，渲染会滞后一帧 —— 穿墙那一帧肉眼可见。纠正后立刻把平移列写掉。
    ///
    /// <b>注册位置</b>：必须在<b>积分之后</b>（代理位置已更新）且在同一 tick 内。
    /// 用 <see cref="NavProjectionGroup"/> 统一注册，那条组注释写明了为什么不能放进避障组：
    /// <code>ticker.Register&lt;NavProjectionGroup&gt;();   // 积分之后</code>
    ///
    /// <b>不注册 = 允许永久穿墙</b>：被挤进墙里的代理不会自己出来，起点不可走时寻路直接失败、
    /// 不重试。10k 单位实测：关闭后穿墙率随时间单调累积（4.2% → 30.9% → 38.3%）。
    ///
    /// <b>并行实现</b>：主线程每 tick 只收列指针、分块描述并调度 <see cref="NavProjectionJob"/>
    /// （Burst <c>IJobParallelFor</c>，每 chunk 一个任务），Complete 后串行归并逐块统计。
    /// World 托管侧缓冲只由主线程取指针，Job 内不访问 World。
    ///
    /// <b>成本在哪里</b>：全量扫描只是每个代理一次体素查询，大头是穿透代理的纠正 —— 旧实现是
    /// 「环形搜索到第一个可走体素」（最多 4 环 = 81 个 2D 候选）。现在正道是沿外推方向走
    /// <see cref="NavWallMath.MaxExitSteps"/> 步体素（≤3 次判定），环形搜索只在距离场梯度为零时
    /// 用来取<b>方向</b>。障碍位集与距离场的指针仍然每 tick 只取一次：
    /// <see cref="NavWorldView.IsWalkable"/> 每次调用要付两次 <c>World.GetBuffer</c>，在 10k 场景下
    /// 60–80 个越界代理就能吃掉 8.9 ms（见 docs~/measurements/nav-projection-baseline.md）。
    /// </summary>
    public sealed class NavProjectionSystem : SystemBase
    {
        /// <summary>把 Stopwatch 计时单位换算成毫秒。</summary>
        private static readonly double MillisecondsPerTick = 1000.0 / Stopwatch.Frequency;

        /// <summary>上一次 tick 的统计快照（诊断用；稳态下每 tick 覆盖）。</summary>
        public static ProjectionTickStats LastTick { get; private set; }

        /// <summary>峰值耗时（毫秒），由 <see cref="ResetPeak"/> 清零。</summary>
        private static double s_PeakMilliseconds;

        /// <summary>清零峰值，用于「一轮测量从进播放开始」这种口径。</summary>
        public static void ResetPeak() => s_PeakMilliseconds = 0.0;

        /// <summary>搜索的最大体素环数（4 × 体素边长；0.5 体素时即 2 米）。</summary>
        public const int MaxSearchRings = 4;

        private EntityQuery m_Query;

        // 投影分块描述与逐块统计复用区；仅块数增长时重新分配。
        private NativeArray<NavProjectionChunk> m_Chunks;
        private NativeArray<NavProjectionChunkResult> m_ChunkResults;

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask().With<LocalTransform>().With<NavAgent>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
        }

        public override void OnDestroy()
        {
            if (m_Chunks.IsCreated) m_Chunks.Dispose();
            if (m_ChunkResults.IsCreated) m_ChunkResults.Dispose();
            base.OnDestroy();
        }

        private void EnsureChunkCapacity(int required)
        {
            if (m_Chunks.IsCreated && m_Chunks.Length >= required) return;

            int previous = m_Chunks.IsCreated ? m_Chunks.Length : 0;
            if (m_Chunks.IsCreated) m_Chunks.Dispose();
            if (m_ChunkResults.IsCreated) m_ChunkResults.Dispose();

            int capacity = previous > 0 ? math.max(required, previous * 2) : math.max(required, 16);
            m_Chunks = new NativeArray<NavProjectionChunk>(capacity, Allocator.Persistent);
            m_ChunkResults = new NativeArray<NavProjectionChunkResult>(capacity, Allocator.Persistent);
        }

        // 纠正会连带写速度（清法向）与世界矩阵（同 tick 渲染对齐），两者都是写访问。
        protected override void DeclareAccess(AccessBuilder access) => access
            .Read<NavAgent>()
            .Read<NavWorld>()
            .Read<Static>()
            .Read<Disabled>()
            .Write<LocalTransform>()
            .Write<LinearVelocity>()
            .Write<LocalToWorld>();

        protected override void OnTick(SystemContext ctx)
        {
            long start = Stopwatch.GetTimestamp();

            int scanned = 0;
            int penetrating = 0;
            int projected = 0;
            int unresolved = 0;
            int crossedWallPrevented = 0;
            Tick(ctx, ref scanned, ref penetrating, ref projected, ref unresolved, ref crossedWallPrevented);

            double milliseconds = (Stopwatch.GetTimestamp() - start) * MillisecondsPerTick;
            if (milliseconds > s_PeakMilliseconds) s_PeakMilliseconds = milliseconds;

            LastTick = new ProjectionTickStats(
                milliseconds, s_PeakMilliseconds, scanned, penetrating, projected,
                projected, unresolved, crossedWallPrevented);
        }

        private unsafe void Tick(
            SystemContext ctx,
            ref int scanned,
            ref int penetrating,
            ref int projected,
            ref int unresolved,
            ref int crossedWallPrevented)
        {
            World world = ctx.World;
            if (!world.TryGetNavWorld(out NavWorldView view) || !view.IsReady) return;

            ReadOnlyChunkList chunks = world.CompileQuery(m_Query).GetChunks();
            if (chunks.Count <= 0) return;

            NavGrid grid = view.Grid;
            NavWorld state = view.StateSnapshot;

            // 每 tick 取一次指针，而不是每个候选体素取一次。
            byte* occupancy = (byte*)world.GetBuffer<byte>(state.Occupancy).UnsafePtr;
            byte* distance8 = null;
            ushort* distance16 = null;
            if (state.DistanceBits == 16)
                distance16 = (ushort*)world.GetBuffer<ushort>(state.Distance).UnsafePtr;
            else
                distance8 = (byte*)world.GetBuffer<byte>(state.Distance).UnsafePtr;

            EnsureChunkCapacity(chunks.Count);

            int chunkCount = 0;
            for (int c = 0; c < chunks.Count; c++)
            {
                Chunk chunk = chunks[c];
                if (chunk.Count <= 0) continue;

                ChunkColumn<LocalTransform> transforms = chunk.GetColumn<LocalTransform>();
                ChunkColumn<NavAgent> agents = chunk.GetColumn<NavAgent>();

                // 组件是否随实体存在由原型决定 —— 同一块内的实体同原型，取首行探一次即可，
                // 不要逐代理查表（10k 代理就是 10k 次哈希）。
                Entity probe = chunk.GetEntity(0);
                bool hasVelocity = world.HasComponent<LinearVelocity>(probe);
                bool hasWorldMatrix = world.HasComponent<LocalToWorld>(probe);

                long velocityPtr = 0;
                long matrixPtr = 0;
                if (hasVelocity) velocityPtr = (long)chunk.GetColumn<LinearVelocity>().UnsafePtr;
                if (hasWorldMatrix) matrixPtr = (long)chunk.GetColumn<LocalToWorld>().UnsafePtr;

                m_Chunks[chunkCount] = new NavProjectionChunk
                {
                    TransformsPtr = (long)transforms.UnsafePtr,
                    AgentsPtr = (long)agents.UnsafePtr,
                    VelocitiesPtr = velocityPtr,
                    MatricesPtr = matrixPtr,
                    Count = chunk.Count,
                };
                chunkCount++;
            }

            if (chunkCount <= 0) return;

            var job = new NavProjectionJob
            {
                Chunks = m_Chunks,
                Results = m_ChunkResults,
                Grid = grid,
                OccupancyPtr = (long)occupancy,
                Distance8Ptr = (long)distance8,
                Distance16Ptr = (long)distance16,
                DistanceBits = state.DistanceBits,
                MaxBakeRadius = state.MaxBakeRadius,
            };
            job.Schedule(chunkCount, 1, default).Complete();

            // 每 chunk 独占写入自己的结果槽；主线程串行归并，保持与旧扫描完全一致的统计口径。
            for (int i = 0; i < chunkCount; i++)
            {
                NavProjectionChunkResult result = m_ChunkResults[i];
                scanned += result.Scanned;
                penetrating += result.Penetrating;
                projected += result.Projected;
                unresolved += result.Unresolved;
                crossedWallPrevented += result.CrossedWallPrevented;
            }
        }

        /// <summary>
        /// 与 <see cref="NavWorldView.IsWalkable"/> 同一口径（占据位集 + 距离场等级），
        /// 但缓冲指针由调用方一次取好 —— 环形搜索会问上千次，逐次查表就是这个系统的全部成本。
        /// </summary>
        internal static unsafe bool IsWalkableRaw(
            in NavGrid grid, byte* occupancy, byte* distance8, ushort* distance16,
            int3 voxel, int required)
        {
            long index = grid.VoxelIndex(voxel);
            if ((occupancy[(int)(index >> 3)] & (byte)(1u << (int)(index & 7))) != 0) return false;
            return distance16 != null
                ? distance16[(int)index] >= required
                : distance8[(int)index] >= required;
        }

        /// <summary>
        /// 逐环向外找第一个可走体素（旧的就近纠正路径）。
        ///
        /// <b>现在只当「方向探针」用</b>：距离场梯度为零时，
        /// <see cref="NavWallMath.ExitDirection"/> 借它回答「最近的可走体素在哪边」，
        /// 拿到的只是方向 —— 真正的位移由 <see cref="NavWallMath.TryStepToWalkable"/> 逐体素走，
        /// 每步都要求候选体素未被占据，因此不会再出现「最小环位移恰好落在墙另一侧」的瞬移。
        /// 扫描顺序被 <c>NavProjectionRawTests</c> 锁住：环半径优先，环内 dz→dy→dx 升序。
        /// </summary>
        internal static unsafe bool TryFindNearestWalkable(
            in NavGrid grid, byte* occupancy, byte* distance8, ushort* distance16,
            int3 origin, int required, out int3 result)
        {
            return FindNearestWalkable(
                in grid, occupancy, distance8, distance16, origin, required, float3.zero, false, out result);
        }

        /// <summary>
        /// 同上，但只接受落在 <paramref name="reference"/> 那一侧的候选（以 <paramref name="origin"/> 的
        /// 体素中心为界）：1 体素厚的墙体两侧距离相等，不过滤时会恒选环内 −x 侧，
        /// 把从 +x 撞进来的代理又向外推到墙的另一侧。
        ///
        /// 参考点恰好压在体素中心（|reference − center| ≈ 0）时同侧信息无从判断，
        /// 此时退回不过滤 —— 位移侧还有「不许跨过占据体素」的逐体素校验兜底。
        /// </summary>
        internal static unsafe bool TryFindNearestWalkableSameSide(
            in NavGrid grid, byte* occupancy, byte* distance8, ushort* distance16,
            int3 origin, int required, float3 reference, out int3 result)
        {
            return FindNearestWalkable(
                in grid, occupancy, distance8, distance16, origin, required, reference, true, out result);
        }

        private static unsafe bool FindNearestWalkable(
            in NavGrid grid, byte* occupancy, byte* distance8, ushort* distance16,
            int3 origin, int required, float3 reference, bool sameSideOnly, out int3 result)
        {
            result = origin;
            float3 center = grid.VoxelToWorld(origin);
            float3 toReference = reference - center;
            bool filterSide = sameSideOnly && math.lengthsq(toReference) > 1e-12f;

            for (int ring = 0; ring <= MaxSearchRings; ring++)
            {
                for (int dz = -ring; dz <= ring; dz++)
                for (int dy = -ring; dy <= ring; dy++)
                for (int dx = -ring; dx <= ring; dx++)
                {
                    // 只取本环的边界：环内已在更小的环查过。
                    if (math.max(math.abs(dx), math.max(math.abs(dy), math.abs(dz))) != ring) continue;

                    int3 candidate = origin + new int3(dx, dy, dz);
                    if (!grid.IsInside(candidate)) continue;
                    if (!IsWalkableRaw(in grid, occupancy, distance8, distance16, candidate, required)) continue;

                    // 同侧（filterSide）：候选相对体素中心的偏移必须与参考点同向。
                    // 比较用世界空间的真实偏移（亚体素级），不是体素下标。
                    if (filterSide
                        && math.dot(grid.VoxelToWorld(candidate) - center, toReference) <= 0f)
                        continue;

                    result = candidate;
                    return true;
                }
            }

            return false;
        }

        /// <summary>
        /// 只改写网格有铺开的那两个轴，第三个轴保持原值。
        /// 二维网格（z 或 y 只有一层）里，第三个轴是网格自己挑的常数平面 ——
        /// 把它写进代理位置等于把代理挪到那个平面上（见 0.2.13 修的 z 漂移）。
        /// </summary>
        internal static float3 ProjectOntoGridAxes(float3 position, float3 projected, in NavGrid grid)
        {
            int3 dims = grid.Dimensions;
            if (dims.z == 1) return new float3(projected.x, projected.y, position.z);
            if (dims.y == 1) return new float3(projected.x, position.y, projected.z);
            return projected;
        }
    }
}
