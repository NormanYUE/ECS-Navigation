using Ember.Core;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 积分前的速度级墙体约束：预测 <c>p + v·dt</c>，落点不可走就把速度的法向分量清掉、
    /// 只留切向（沿墙滑动），于是位置<b>从来不会被写进墙里</b>。
    ///
    /// <b>为什么必须在这里做</b>：ORCA 只约束速度之间的相互让步，静态障碍是速度层的
    /// 软约束（<see cref="NavOrcaMath"/> 的半平面），并不约束「位置本身」。位置由业务侧
    /// 的积分系统写（本包不写位置），所以唯一能在提交那一 tick 挡住墙的地方，是积分之前
    /// 的这道速度裁剪。位置级的事后纠正（<see cref="NavProjectionSystem"/>）只能算兜底：
    /// 它发生在本 tick 的位置已经写进墙里之后。
    ///
    /// <b>注册位置</b>：<b>积分之前</b>、且写入 <c>LinearVelocity</c> 的系统（ORCA /
    /// 流场 / 转向）之后。放进 <see cref="NavAvoidanceSystemGroup"/> 即满足：
    /// <code>
    /// manager.GetTicker(fixedIdx).Register&lt;NavAvoidanceSystemGroup&gt;();  // 含本系统
    /// manager.GetTicker(fixedIdx).Register&lt;MotionSystemGroup&gt;();         // 积分
    /// </code>
    /// 自己逐个注册系统的业务侧（例如 Sample14 的流场 + 自有积分）要把本系统插在
    /// 「写速度的系统」与「写位置积分系统」之间，否则等于没接：位置照旧进墙，
    /// 只能等 <see cref="NavProjectionSystem"/> 事后拉回来 —— 那就是抖动与跨墙瞬移的来源。
    ///
    /// <b>成本</b>：每条候选路径最多 4 段预测体素判定（主路径 + 裁剪复验），静止代理直接跳过，
    /// 不付任何查询；速度为 0 时连指针都不用。与投影系统同一套裸指针取法（每 tick 取一次，
    /// 不是每体素取一次）。
    ///
    /// <b>监测</b>：本系统不写统计快照 —— 它不该有「纠正了多少」这个量，稳态应该是
    /// 「一次也没触发」。要看残余穿透，读 <see cref="NavProjectionSystem.LastTick"/> 的
    /// <see cref="ProjectionTickStats.PenetratingAgents"/>：那个数持续大于 0 就说明本系统
    /// 没被注册到积分之前。
    /// </summary>
    public sealed class NavWallConstraintSystem : SystemBase
    {
        /// <summary>
        /// 退化时间步（秒）：只在拿不到本次 tick 的 <c>ctx.DeltaTime</c>（&lt;= 0，例如
        /// 暂停帧或手动 tick）时使用。默认 0.02 s（50 Hz，本包推荐固定步长）。
        /// </summary>
        public float FallbackDeltaTime = 0.02f;

        private EntityQuery m_Query;

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask()
                    .With<LocalTransform>()
                    .With<LinearVelocity>()
                    .With<NavAgent>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
        }

        protected override void DeclareAccess(AccessBuilder access) => access
            .Read<LocalTransform>()
            .Write<LinearVelocity>()
            .Read<NavAgent>()
            .Read<NavWorld>()
            .Read<Static>()
            .Read<Disabled>();

        protected override void OnTick(SystemContext ctx) => Tick(ctx);

        private unsafe void Tick(SystemContext ctx)
        {
            World world = ctx.World;
            if (!world.TryGetNavWorld(out NavWorldView view) || !view.IsReady) return;

            ReadOnlyChunkList chunks = world.CompileQuery(m_Query).GetChunks();
            if (chunks.Count <= 0) return;

            // 时间步与积分系统同源：取本次 tick 的 dt；拿不到才退化为可配置字段，
            // 免得「暂停帧里用旧步长预测」把速度无故清掉。
            float deltaTime = ctx.DeltaTime > 0f ? ctx.DeltaTime : math.max(FallbackDeltaTime, 1e-4f);

            NavGrid grid = view.Grid;
            NavWorld state = view.StateSnapshot;

            // 每 tick 取一次指针，而不是每个代理取一次。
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
                ChunkColumn<LinearVelocity> velocities = chunk.GetColumn<LinearVelocity>();
                ChunkColumn<NavAgent> agents = chunk.GetColumn<NavAgent>();

                for (int row = 0; row < chunk.Count; row++)
                {
                    float3 velocity = velocities.At(row).Value;
                    if (math.lengthsq(velocity) <= 0f) continue;   // 静止代理不查询

                    int required = NavWorldView.RequiredLevelFor(
                        agents.At(row).Radius, state.DistanceBits, state.MaxBakeRadius);

                    float3 clipped = NavWallMath.ClipVelocity(
                        in grid, occupancy, distance8, distance16,
                        transforms.At(row).Position, velocity, deltaTime, required, out bool blocked);
                    if (!blocked) continue;

                    velocities.At(row).Value = clipped;
                }
            }
        }
    }
}
