using System.Diagnostics;
using Ember.Collision;
using Ember.Core;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 寻路求解（串行外壳）：对 <see cref="NavRequestStatus.InProgress"/> 的请求跑
    /// 分层 A* + 拉绳，把世界空间航点写进代理自己的 World buffer。
    ///
    /// <b>双限预算的时间侧</b>在本系统：每处理一个请求前检查时间上限
    /// （<see cref="NavConfig.RequestBudgetMs"/>），超时即返回，剩余请求留到下一帧。
    /// 数量上限由上游 <c>NavRequestSystem</c> 把关。
    ///
    /// 逐请求<b>串行</b>求解，与数量上限的设定一致 —— 预算本就是为约束主线程耗时而生。
    /// 并行化（把每个请求的搜索丢进 Job）留到 P9，届时 <c>NavHpaPathfinder</c> 的
    /// 静态状态需要先搬进 <c>Context</c>。
    ///
    /// 路径句柄按实体存放在 <c>NativeParallelHashMap</c> 里：请求完成时复用旧 buffer
    /// （容量不足才 Resize），实体销毁时回收 —— 否则每次重寻路都会漏一个 buffer。
    ///
    /// 距离场目前按 8 位等级解释；16 位需要把求解器的等级宽度参数化（P9）。
    /// </summary>
    public sealed class NavPathSystem : SystemBase
    {
        /// <summary>时间预算换算：毫秒 → Stopwatch 计时单位。</summary>
        private static readonly long TicksPerMillisecond = Stopwatch.Frequency / 1000;

        // 查询在 OnCreate 构造，不用字段初始化器：系统由 SystemTicker.Register 立即构造，
        // 早于 ECSManager.Start()、早于 World 构造，而 ComponentMask.With<T>() 会当场读组件注册表。
        private EntityQuery m_Query;

        public override void OnCreate()
        {
            m_Query = new EntityQuery(
                new ComponentMask()
                    .With<NavRequest>()
                    .With<NavAgent>()
                    .With<LocalTransform>()
                    .With<NavPathState>(),
                ComponentMask.Empty,
                new ComponentMask().With<Static>().With<Disabled>());
        }

        private readonly NavPathWorkspace m_Workspace = new();
        private NativeParallelHashMap<Entity, BufferHandle> m_Paths;

        /// <summary>已销毁待回收的实体，复用容器：清扫不再每帧分配 Temp 数组。</summary>
        private NativeList<Entity> m_DeadPaths;

        /// <summary>
        /// 清扫间隔（tick）。实体销毁与航点回收之间最多差这么多帧 —— 句柄有界泄漏，
        /// 代价是所有在建路径的地图扫描从每帧一次摊到 1/30。
        /// </summary>
        private const int SweepInterval = 30;

        private int m_SweepCountdown;

        protected override void DeclareAccess(AccessBuilder access) => access
            .Write<NavRequest>()
            .Write<NavPathState>()
            .Read<NavAgent>()
            .Read<LocalTransform>()
            .Read<NavConfig>()
            .Read<NavWorld>()
            .Read<Static>()
            .Read<Disabled>();

        public override void OnDestroy()
        {
            m_Workspace.Dispose();
            if (m_Paths.IsCreated) m_Paths.Dispose();
            if (m_DeadPaths.IsCreated) m_DeadPaths.Dispose();
            base.OnDestroy();
        }

        protected override void OnTick(SystemContext ctx)
        {
            World world = ctx.World;
            if (!world.TryGetSingleton<NavConfig>(out Entity configOwner)) return;
            NavConfig config = world.GetComponent<NavConfig>(configOwner);

            if (!world.TryGetNavWorld(out NavWorldView view) || !view.IsReady) return;

            NavWorld state = view.StateSnapshot;
            if (state.DistanceBits != 8 || state.Connectivity == 0) return;

            NavGrid grid = view.Grid;
            if (!m_Workspace.Matches(grid.VoxelCount, state.ClusterNodeCount))
                m_Workspace.Rebuild(grid.VoxelCount, state.ClusterNodeCount);

            if (--m_SweepCountdown <= 0)
            {
                SweepDeadPaths(world);
                m_SweepCountdown = SweepInterval;
            }

            ReadOnlyChunkList chunks = world.CompileQuery(m_Query).GetChunks();
            unsafe
            {
                NavHpaPathfinder.Context context = BuildContext(world, grid, state);
                byte* occupancy = (byte*)world.GetBuffer<byte>(state.Occupancy).UnsafePtr;
                byte* distanceLevels = (byte*)world.GetBuffer<byte>(state.Distance).UnsafePtr;

                long deadline = Stopwatch.GetTimestamp()
                    + (long)(math.max(config.RequestBudgetMs, 0f) * TicksPerMillisecond);

                for (int c = 0; c < chunks.Count; c++)
                {
                    Chunk chunk = chunks[c];
                    if (chunk.Count <= 0) continue;

                    var requests = chunk.GetColumn<NavRequest>();
                    var transforms = chunk.GetColumn<LocalTransform>();
                    var agents = chunk.GetColumn<NavAgent>();
                    var paths = chunk.GetColumn<NavPathState>();

                    for (int row = 0; row < chunk.Count; row++)
                    {
                        if (requests.At(row).Status != NavRequestStatus.InProgress) continue;
                        if (Stopwatch.GetTimestamp() >= deadline) return;

                        SolveOne(world, view, grid, state, ref context, occupancy, distanceLevels,
                            chunk, requests, transforms, agents, paths, row);
                    }
                }
            }
        }

        /// <summary>单个请求：HPA* → 拉绳 → 写航点 buffer → 推进状态。</summary>
        private unsafe void SolveOne(
            World world,
            in NavWorldView view,
            in NavGrid grid,
            in NavWorld state,
            ref NavHpaPathfinder.Context context,
            byte* occupancy,
            byte* distanceLevels,
            in Chunk chunk,
            ChunkColumn<NavRequest> requests,
            ChunkColumn<LocalTransform> transforms,
            ChunkColumn<NavAgent> agents,
            ChunkColumn<NavPathState> paths,
            int row)
        {
            int3 start = grid.WorldToVoxelOnGrid(transforms.At(row).Position);
            int3 goal = grid.WorldToVoxelOnGrid(requests.At(row).Target);
            context.AStar.Goal = goal;

            int requiredLevel = RequiredLevel(state, agents.At(row).Radius);
            int preferLevel = RequiredLevel(state, agents.At(row).Radius * SmoothClearanceFactor);

            // **先用有余量的等级搜**：路径贴墙的根源在搜索本身 —— 按半径搜出来的最短路
            // 会贴着弯角切过去（实测某直角弯最低净空 0.36 米、而半径 0.30 米，只剩 6 厘米），
            // 平滑再想拉也拉不开，因为拉开就意味着绕路，而拉绳只能省点、不能改路。
            // 贴到禁区边缘的后果是代理在「可走 / 不可走」两格之间来回跨 —— 反复进出、抖动。
            //
            // 搜不到再退回半径等级：宁可路径贴墙，也不能因此无解。
            int raw = Search(ref context, view, state, start, goal, preferLevel);
            if (raw <= 0 && preferLevel > requiredLevel)
                raw = Search(ref context, view, state, start, goal, requiredLevel);

            // 平滑与搜索用同一对等级：先按偏好等级抄近道，够不着退回半径等级。
            // 只把偏好当门槛用会出事 —— 请求会因平滑而失败（见 PullString 的两趟扫描）。
            int smoothed = raw > 0
                ? NavPathSmoother.PullString(in grid, occupancy, distanceLevels, preferLevel,
                    requiredLevel,
                    (int3*)m_Workspace.RawWaypoints.GetUnsafePtr(), raw,
                    (int3*)m_Workspace.SmoothWaypoints.GetUnsafePtr(), m_Workspace.SmoothWaypoints.Length)
                : -1;

            if (smoothed > 0)
            {
                BufferHandle handle = AcquirePathBuffer(world, chunk.GetEntity(row), smoothed);
                BufferSpan<float3> waypoints = world.GetBuffer<float3>(handle);

                // 平面代理（地面）的路径要落在**代理自己的运动平面**上，而不是网格挑的那层常数平面。
                // grid.VoxelToWorld 给出的 z（或 y）是烘焙时选定的那一层，与代理所在平面通常不重合；
                // 直接把航点写在那层上，路径跟随会判定代理「偏离路径」并输出零期望速度 ——
                // 表现为整队一动不动，而请求状态一切正常（Ready、航点数也在）。
                // 维度从网格形状反推，与 NavDynamicObstacleSystem 同一口径：
                // 单层 z 即 XY 平面，单层 y 即 XZ 平面，其余是三维。
                CollisionDimension dimension = grid.Dimensions.z == 1
                    ? CollisionDimension.XY
                    : grid.Dimensions.y == 1 ? CollisionDimension.XZ : CollisionDimension.XYZ;

                float3 planeNormal = NavPlane.Normal(dimension);
                bool planar = math.lengthsq(planeNormal) > 0f;
                float3 origin = transforms.At(row).Position;

                for (int i = 0; i < smoothed; i++)
                {
                    float3 point = grid.VoxelToWorld(m_Workspace.SmoothWaypoints[i]);
                    waypoints[i] = planar
                        ? point - planeNormal * math.dot(point - origin, planeNormal)
                        : point;
                }

                NavPathState pathState = paths.At(row);
                pathState.Waypoints = handle;
                pathState.WaypointCount = smoothed;
                pathState.CurrentIndex = 0;
                pathState.Generation = state.Generation;
                paths.At(row) = pathState;
            }

            NavRequest request = requests.At(row);
            request.Status = smoothed > 0 ? NavRequestStatus.Ready : NavRequestStatus.Failed;
            requests.At(row) = request;
        }

        /// <summary>
        /// 按给定净空等级搜一次原始航点：优先蹭现成的流场，其次 HPA*，最后全图回退。
        /// 返回航点数，失败为 -1。
        /// </summary>
        private unsafe int Search(
            ref NavHpaPathfinder.Context context,
            in NavWorldView view,
            in NavWorld state,
            int3 start,
            int3 goal,
            int level)
        {
            context.RequiredLevel = level;
            context.AStar.RequiredLevel = level;

            // 目标已有完成的流场时改走梯度下降：多代理共目标只需一次 Dijkstra，
            // 每代理只剩沿路径走的开销。路径不如 A* 短，但接着要拉绳平滑。
            NavFlowFieldSlot* flowSlots = view.FlowSlots();
            int flowSlot = flowSlots == null ? -1 : FindCompletedFlowSlot(flowSlots, state, goal);
            if (flowSlot >= 0
                && view.TryExtractFlowPath(ref flowSlots[flowSlot], start, goal,
                    (int3*)m_Workspace.RawWaypoints.GetUnsafePtr(),
                    m_Workspace.RawWaypoints.Length, out int flowCount, level))
            {
                return flowCount;
            }

            int raw = NavHpaPathfinder.FindPath(ref context, start, goal,
                (int3*)m_Workspace.RawWaypoints.GetUnsafePtr(), m_Workspace.RawWaypoints.Length);
            if (raw > 0) return raw;

            // HPA* 失败不等于无解：簇图的门户是烘焙期按无边界的可走性建的，
            // 按代理半径过滤后可能过不去，而全图仍有路。回退一次全图搜索补完备性。
            return NavHpaPathfinder.FindPathExhaustive(ref context, start, goal,
                (int3*)m_Workspace.RawWaypoints.GetUnsafePtr(), m_Workspace.RawWaypoints.Length);
        }

        /// <summary>找到与目标体素匹配、且波前已耗尽的流场槽位；没有返回 -1。</summary>
        private static unsafe int FindCompletedFlowSlot(
            NavFlowFieldSlot* slots, in NavWorld state, int3 goal)
        {
            for (int i = 0; i < state.FlowSlotCount; i++)
            {
                if (slots[i].InUse == 0 || slots[i].Complete == 0) continue;
                if (slots[i].Generation != state.Generation) continue;
                if (slots[i].Target.Equals(goal)) return i;
            }

            return -1;
        }

        /// <summary>
        /// 平滑时的净空余量倍率。搜索（A*）按代理半径本身过滤，平滑按半径 × 本值，
        /// 于是路径不会贴到「刚好可走」的临界线上。
        /// </summary>
        private const float SmoothClearanceFactor = 1.6f;

        /// <summary>
        /// 把代理半径换算成距离场的量化等级。
        /// 转调 <see cref="NavWorldView.RequiredLevelFor"/>：全包只留一份公式，
        /// 免得可走判定在 IsWalkable / 流场 / A* 三处漂移。
        /// </summary>
        private static int RequiredLevel(in NavWorld state, float radius)
            => NavWorldView.RequiredLevelFor(radius, state.DistanceBits, state.MaxBakeRadius);

        /// <summary>取代理的航点 buffer；已有则复用并按需扩容。</summary>
        private BufferHandle AcquirePathBuffer(World world, Entity entity, int required)
        {
            if (!m_Paths.IsCreated)
                m_Paths = new NativeParallelHashMap<Entity, BufferHandle>(64, Allocator.Persistent);

            if (m_Paths.TryGetValue(entity, out BufferHandle existing))
            {
                if (world.GetBufferLength<float3>(existing) < required)
                    world.ResizeBuffer<float3>(existing, required);
                return existing;
            }

            // CreateSizedBuffer 建出来即有长度；与上面「复用」分支的 Resize 语义一致。
            BufferHandle created = world.CreateSizedBuffer<float3>(math.max(required, 8));
            m_Paths.Add(entity, created);
            return created;
        }

        /// <summary>
        /// 回收已销毁实体的航点 buffer。
        ///
        /// 走到这里的是「按版本判活」的 <c>IsAlive(Entity)</c>：索引被复用的旧句柄同样算死，
        /// 只比索引会把新实体的 buffer 一直挂在旧句柄上。枚举不分配，先收集再删
        /// （迭代期间改容器是未定义行为），收集容器本身跨帧复用。
        /// </summary>
        private void SweepDeadPaths(World world)
        {
            if (!m_Paths.IsCreated || m_Paths.IsEmpty) return;

            if (!m_DeadPaths.IsCreated) m_DeadPaths = new NativeList<Entity>(16, Allocator.Persistent);
            m_DeadPaths.Clear();

            foreach (var pair in m_Paths)
            {
                if (!world.IsAlive(pair.Key)) m_DeadPaths.Add(pair.Key);
            }

            for (int i = 0; i < m_DeadPaths.Length; i++)
            {
                Entity entity = m_DeadPaths[i];
                if (!m_Paths.TryGetValue(entity, out BufferHandle handle)) continue;
                if (!handle.IsNull) world.DestroyBuffer<float3>(handle);
                m_Paths.Remove(entity);
            }
        }

        private unsafe NavHpaPathfinder.Context BuildContext(World world, in NavGrid grid, in NavWorld state) => new()
        {
            Grid = grid,
            Connectivity = state.Connectivity,
            Occupancy = (byte*)world.GetBuffer<byte>(state.Occupancy).UnsafePtr,
            DistanceLevels = (byte*)world.GetBuffer<byte>(state.Distance).UnsafePtr,
            Costs = (byte*)world.GetBuffer<byte>(state.Cost).UnsafePtr,
            RequiredLevel = 0,
            Nodes = (NavClusterNode*)world.GetBuffer<NavClusterNode>(state.ClusterNodes).UnsafePtr,
            NodeCount = state.ClusterNodeCount,
            Edges = (NavClusterEdge*)world.GetBuffer<NavClusterEdge>(state.ClusterEdges).UnsafePtr,
            EdgeCount = state.ClusterEdgeCount,
            EdgePortals = (NavPortal*)world.GetBuffer<NavPortal>(state.EdgePortals).UnsafePtr,
            VoxelNodes = (int*)world.GetBuffer<int>(state.VoxelNodes).UnsafePtr,
            ClusterG = (float*)m_Workspace.ClusterG.GetUnsafePtr(),
            ClusterParent = (int*)m_Workspace.ClusterParent.GetUnsafePtr(),
            ClusterVisitedStamps = (int*)m_Workspace.ClusterStamps.GetUnsafePtr(),
            ClusterEpoch = (int*)m_Workspace.ClusterEpoch.GetUnsafePtr(),
            ClusterHeapF = (float*)m_Workspace.ClusterHeapF.GetUnsafePtr(),
            ClusterHeapV = (int*)m_Workspace.ClusterHeapVoxels.GetUnsafePtr(),
            ClusterHeapPositions = (int*)m_Workspace.ClusterHeapPositions.GetUnsafePtr(),
            ClusterHeapCapacity = m_Workspace.ClusterHeapF.Length,
            ClusterPath = (int*)m_Workspace.ClusterPath.GetUnsafePtr(),
            ClusterPathCapacity = m_Workspace.ClusterPath.Length,
            AStar = new NavAStar.Context
            {
                Grid = grid,
                Connectivity = state.Connectivity,
                Occupancy = (byte*)world.GetBuffer<byte>(state.Occupancy).UnsafePtr,
                DistanceLevels = (byte*)world.GetBuffer<byte>(state.Distance).UnsafePtr,
                Costs = (byte*)world.GetBuffer<byte>(state.Cost).UnsafePtr,
                G = (float*)m_Workspace.AStarG.GetUnsafePtr(),
                Parent = (int*)m_Workspace.AStarParent.GetUnsafePtr(),
                VisitedStamps = (int*)m_Workspace.AStarStamps.GetUnsafePtr(),
                Epoch = (int*)m_Workspace.AStarEpoch.GetUnsafePtr(),
                VoxelNodes = (int*)world.GetBuffer<int>(state.VoxelNodes).UnsafePtr,
                HeapF = (float*)m_Workspace.AStarHeapF.GetUnsafePtr(),
                HeapVoxels = (int*)m_Workspace.AStarHeapVoxels.GetUnsafePtr(),
                HeapPositions = (int*)m_Workspace.AStarHeapPositions.GetUnsafePtr(),
                HeapCapacity = m_Workspace.AStarHeapF.Length,
                HeapCount = 0,
                RequiredLevel = 0,
                Goal = default,
                RestrictNode = -1,
            },
            SegmentWaypoints = (int3*)m_Workspace.SegmentWaypoints.GetUnsafePtr(),
            SegmentCapacity = m_Workspace.SegmentWaypoints.Length,
        };
    }
}
