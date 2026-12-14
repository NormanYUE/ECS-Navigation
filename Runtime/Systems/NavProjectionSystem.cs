using System.Diagnostics;
using Ember.Core;
using Unity.Collections.LowLevel.Unsafe;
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
    /// 串行实现：需要读 World 托管侧缓冲（非 job-safe），与 <see cref="NavDynamicObstacleSystem"/> 同理。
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

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask().With<LocalTransform>().With<NavAgent>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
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
                ChunkColumn<LinearVelocity> velocities = default;
                ChunkColumn<LocalToWorld> matrices = default;
                if (hasVelocity) velocities = chunk.GetColumn<LinearVelocity>();
                if (hasWorldMatrix) matrices = chunk.GetColumn<LocalToWorld>();

                for (int row = 0; row < chunk.Count; row++)
                {
                    scanned++;

                    float3 position = transforms.At(row).Position;
                    float radius = agents.At(row).Radius;

                    // 网格外的代理不纠正（与旧行为一致）：界外没有「同侧」可言，
                    // 逐体素外推也无处可去。挡界外是速度约束（NavWallConstraintSystem）的活。
                    int3 voxel = grid.WorldToVoxelOnGrid(position);
                    if (!grid.IsInside(voxel)) continue;

                    int required = NavWorldView.RequiredLevelFor(radius, state.DistanceBits, state.MaxBakeRadius);
                    if (IsWalkableRaw(in grid, occupancy, distance8, distance16, voxel, required)) continue;

                    penetrating++;

                    // 同侧外推：只沿梯度方向逐体素走，撞上占据体素/边界就停 —— 不跨墙。
                    float3 exit = NavWallMath.ExitDirection(
                        in grid, occupancy, distance8, distance16, voxel, position, required);

                    if (!NavWallMath.TryStepToWalkable(
                            in grid, occupancy, distance8, distance16, voxel, exit, required,
                            NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle))
                    {
                        unresolved++;
                        if (blockedByObstacle) crossedWallPrevented++;
                        continue;
                    }

                    float3 projectedPosition = ProjectOntoGridAxes(position, grid.VoxelToWorld(target), grid);

                    // 复验：外推目标的可走性是按体素判的，写回的位置还要能落回同一体素
                    // （第三个轴保留原值，理论上不会变，但不赌）。不通过就保持原位。
                    int3 verify = grid.WorldToVoxelOnGrid(projectedPosition);
                    if (!grid.IsInside(verify)
                        || !IsWalkableRaw(in grid, occupancy, distance8, distance16, verify, required))
                    {
                        unresolved++;
                        continue;
                    }

                    transforms.At(row).Position = projectedPosition;
                    projected++;

                    // 连带清速度法向（留切向），否则下一帧原样顶回去。
                    // 方向量化到体素轴：45° 拐角的梯度只清掉 ~50% 法向分量。
                    if (hasVelocity)
                        velocities.At(row).Value = NavWallMath.RemoveNormal(
                            velocities.At(row).Value,
                            NavWallMath.QuantizeDirection(exit, in grid));

                    // 同 tick 写世界矩阵：只写 LocalTransform 的话渲染会滞后一帧。
                    // 只替换平移列，旋转/缩放的来源仍是积分系统写的那一份。
                    if (hasWorldMatrix)
                        matrices.At(row).Value.c3 = new float4(projectedPosition, 1f);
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
        private static float3 ProjectOntoGridAxes(float3 position, float3 projected, in NavGrid grid)
        {
            int3 dims = grid.Dimensions;
            if (dims.z == 1) return new float3(projected.x, projected.y, position.z);
            if (dims.y == 1) return new float3(projected.x, position.y, projected.z);
            return projected;
        }
    }
}
