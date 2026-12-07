using System.Diagnostics;
using Ember.Core;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 导航位置投影：把越出可行走区的代理拉回最近的可行走体素。
    ///
    /// <b>为什么需要</b>：ORCA 是软约束 —— 它求的是「尽量不撞」的速度，不保证结果落在
    /// 可行走区内。人挤人时编队外圈的代理会被持续挤压，加上路径跟随的横向修正，
    /// 代理会一点点蹭进墙边的间隔不足带、甚至墙里。这些代理随后会一直卡在那儿：
    /// 起点不可走时寻路直接失败（<c>NavAStar.Begin</c> 的可走性校验），而失败不会被重试。
    ///
    /// <b>为什么是硬投影而不是加权软约束</b>：软约束只在「代理还愿意往墙里走」时起作用，
    /// 而这里的情形是代理已经被别人推到了墙里 —— 需要的是一次确定性的纠正，不是再给一个力。
    ///
    /// <b>注册位置</b>：必须在<b>积分之后</b>（代理位置已更新）且在同一 tick 内。
    /// 用 <see cref="NavProjectionGroup"/> 统一注册，那条组注释写明了为什么不能放进避障组：
    /// <code>ticker.Register&lt;NavProjectionGroup&gt;();   // 积分之后</code>
    ///
    /// <b>不注册 = 允许永久穿墙</b>：被挤进墙里的代理不会自己出来，起点不可走时寻路直接失败、
    /// 不重试。10k 单位实测：关闭后穿墙率随时间单调累积（4.2% → 30.9% → 38.3%）。
    ///
    /// 串行实现：需要读 World 托管侧缓冲（非 job-safe），与 <see cref="NavDynamicObstacleSystem"/> 同理。
    ///
    /// <b>成本在哪里</b>：全量扫描只是每个代理一次体素查询，大头是越界代理的环形搜索 —— 每个越界
    /// 代理最多试 1225 个候选体素。所以障碍位集与距离场的指针每 tick 只取一次、候选判定走裸指针：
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

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask().With<LocalTransform>().With<NavAgent>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
        }

        protected override void DeclareAccess(AccessBuilder access) => access
            .Read<NavAgent>()
            .Read<NavWorld>()
            .Read<Static>()
            .Read<Disabled>()
            .Write<LocalTransform>();

        protected override void OnTick(SystemContext ctx)
        {
            long start = Stopwatch.GetTimestamp();

            int scanned = 0;
            int penetrating = 0;
            int projected = 0;
            Tick(ctx, ref scanned, ref penetrating, ref projected);

            double milliseconds = (Stopwatch.GetTimestamp() - start) * MillisecondsPerTick;
            if (milliseconds > s_PeakMilliseconds) s_PeakMilliseconds = milliseconds;

            LastTick = new ProjectionTickStats(
                milliseconds, s_PeakMilliseconds, scanned, penetrating, projected);
        }

        private unsafe void Tick(SystemContext ctx, ref int scanned, ref int penetrating, ref int projected)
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

            for (int c = 0; c < chunks.Count; c++)
            {
                Chunk chunk = chunks[c];
                ChunkColumn<LocalTransform> transforms = chunk.GetColumn<LocalTransform>();
                ChunkColumn<NavAgent> agents = chunk.GetColumn<NavAgent>();

                for (int row = 0; row < chunk.Count; row++)
                {
                    scanned++;

                    float3 position = transforms.At(row).Position;
                    float radius = agents.At(row).Radius;

                    int3 voxel = grid.WorldToVoxelOnGrid(position);
                    if (!grid.IsInside(voxel)) continue;

                    int required = NavWorldView.RequiredLevelFor(radius, state.DistanceBits, state.MaxBakeRadius);
                    if (IsWalkableRaw(in grid, occupancy, distance8, distance16, voxel, required)) continue;

                    penetrating++;

                    if (!TryFindNearestWalkable(in grid, occupancy, distance8, distance16, voxel, required, out int3 target))
                        continue;

                    float3 projectedPosition = grid.VoxelToWorld(target);
                    transforms.At(row).Position = ProjectOntoGridAxes(position, projectedPosition, grid);
                    projected++;
                }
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
        /// 逐环向外找第一个可走体素：位移最小，因此不会把代理甩到墙的另一侧
        /// （墙厚 1.5 米时，从墙内出发的最近可走点就在它进来的那一侧）。
        /// </summary>
        internal static unsafe bool TryFindNearestWalkable(
            in NavGrid grid, byte* occupancy, byte* distance8, ushort* distance16,
            int3 origin, int required, out int3 result)
        {
            result = origin;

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
        private static float3 ProjectOntoGridAxes(float3 position, float3 projected, in NavGrid grid)
        {
            int3 dims = grid.Dimensions;
            if (dims.z == 1) return new float3(projected.x, projected.y, position.z);
            if (dims.y == 1) return new float3(projected.x, position.y, projected.z);
            return projected;
        }
    }
}
