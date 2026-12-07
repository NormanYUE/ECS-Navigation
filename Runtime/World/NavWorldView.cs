using Ember;
using Ember.Collision;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 导航世界操作视图（轻量 struct：World + 单例实体），与
    /// <see cref="CollisionWorldView"/> 同一资源模型。
    /// 加载 = 每段一次 ResizeBuffer + 一次 MemCpy（需要 Ember ≥ 1.11.0）。
    ///
    /// 热替换语义：本次加载写入「备用槽或新 buffer」，旧当前句柄降级为备用槽
    /// （旧数据本帧仍可被在途系统读完）；备用槽在<b>下一次</b>加载时被复用或销毁
    /// （两代之前的旧数据，在途读取早已结束）。重烘焙不可能同帧发生两次。
    /// </summary>
    public struct NavWorldView
    {
        private readonly World m_World;
        private readonly Entity m_Owner;

        internal NavWorldView(World world, Entity owner)
        {
            m_World = world;
            m_Owner = owner;
        }

        /// <summary>只读快照（读取路径专用）。</summary>
        private readonly NavWorld State => m_World.GetComponent<NavWorld>(m_Owner);

        /// <summary>可变引用（写入路径专用）。</summary>
        private ref NavWorld MutableState => ref m_World.GetComponent<NavWorld>(m_Owner);

        /// <summary>数据是否已加载。</summary>
        public readonly bool IsReady => State.IsReady;

        /// <summary>当前数据代际。</summary>
        public readonly int Generation => State.Generation;

        /// <summary>
        /// 当前段句柄与标量（只读快照）。供需要在调度前取裸指针的系统使用 ——
        /// 句柄本身不持有内存，取指针仍须经 <c>World.GetBuffer</c>。
        /// </summary>
        public readonly NavWorld StateSnapshot => State;

        /// <summary>重建网格描述（从单例标量）。</summary>
        public readonly NavGrid Grid => new()
        {
            Origin = new float3(State.OriginX, State.OriginY, State.OriginZ),
            VoxelSize = State.VoxelSize,
            Dimensions = new int3(State.DimX, State.DimY, State.DimZ),
            TileSize = State.TileSize,
        };

        /// <summary>
        /// 从 blob 加载（或热替换）全部段。必须在调度任何 Job 之前调用
        /// （Resize 会搬移地址）。blob 需先通过 <see cref="NavBlobReader.Validate"/>。
        ///
        /// 簇段（门户 / 边 / 边门户）在磁盘上是 v4 紧凑编码，加载时展开成原生结构填进 buffer；
        /// 运行期结构与消费方（<see cref="NavHpaPathfinder"/> 等）无感。
        /// </summary>
        public unsafe void LoadBlob(byte* blob)
        {
            var header = NavBlobReader.ReadHeader(blob);
            ref var state = ref MutableState;

            long voxelCount = (long)header.Dimensions.x * header.Dimensions.y * header.Dimensions.z;
            long occupancyBytes = (voxelCount + 7) / 8;
            int distanceElement = header.DistanceBits == 16 ? 2 : 1;
            int edgePortalCount = NavBlobReader.EdgePortalCount(in header);

            state.Occupancy = LoadSegment<byte>(state.Occupancy, ref state.SpareOccupancy,
                blob, NavBlobSegment.Occupancy, occupancyBytes);
            state.Distance = LoadSegment<byte>(state.Distance, ref state.SpareDistance,
                blob, NavBlobSegment.Distance, voxelCount * distanceElement);
            state.Region = LoadSegment<int>(state.Region, ref state.SpareRegion,
                blob, NavBlobSegment.Region, voxelCount);
            state.Cost = LoadSegment<byte>(state.Cost, ref state.SpareCost,
                blob, NavBlobSegment.Cost, voxelCount);
            state.ClusterNodes = LoadSegment<NavClusterNode>(state.ClusterNodes, ref state.SpareClusterNodes,
                blob, NavBlobSegment.ClusterNodes, header.ClusterNodeCount);
            // 簇段是紧凑编码的：不能 MemCpy，必须逐元素展开（32 位路径内部就是 MemCpy）。
            state.ClusterPortals = LoadPortals(state.ClusterPortals, ref state.SpareClusterPortals,
                blob, NavBlobSegment.ClusterPortals, header.PortalCount);
            state.ClusterEdges = LoadEdges(state.ClusterEdges, ref state.SpareClusterEdges,
                blob, header.ClusterEdgeCount);
            state.EdgePortals = LoadPortals(state.EdgePortals, ref state.SpareEdgePortals,
                blob, NavBlobSegment.EdgePortals, edgePortalCount);
            state.Links = LoadSegment<NavOffMeshLink>(state.Links, ref state.SpareLinks,
                blob, NavBlobSegment.Links, header.LinkCount);
            state.VoxelNodes = LoadSegment<int>(state.VoxelNodes, ref state.SpareVoxelNodes,
                blob, NavBlobSegment.VoxelNodes, voxelCount);

            state.OriginX = header.Origin.x;
            state.OriginY = header.Origin.y;
            state.OriginZ = header.Origin.z;
            state.VoxelSize = header.VoxelSize;
            state.DimX = header.Dimensions.x;
            state.DimY = header.Dimensions.y;
            state.DimZ = header.Dimensions.z;
            state.TileSize = header.TileSize;
            state.MaxBakeRadius = header.MaxBakeRadius;
            state.VoxelCount = voxelCount;
            state.RegionCount = header.RegionCount;
            state.ClusterNodeCount = header.ClusterNodeCount;
            state.PortalCount = header.PortalCount;
            state.ClusterEdgeCount = header.ClusterEdgeCount;
            state.LinkCount = header.LinkCount;
            state.DistanceBits = (byte)header.DistanceBits;
            state.Connectivity = header.Connectivity;
            state.Generation++;
            state.Ready = 1;
        }

        /// <summary>
        /// 单段加载：写入目标 = 备用槽（容量够，零分配）或新 buffer（旧备用槽销毁）；
        /// 写完后旧当前句柄降级为备用槽，保留一整个加载周期供在途读取。
        /// </summary>
        private unsafe BufferHandle LoadSegment<T>(
            BufferHandle current,
            ref BufferHandle spare,
            byte* blob,
            NavBlobSegment segment,
            long elementCount)
            where T : unmanaged
        {
            BufferHandle target = AcquireSegment<T>(current, ref spare, elementCount, out T* destination);
            if (destination != null)
            {
                byte* source = NavBlobReader.Segment(blob, segment);
                UnsafeUtility.MemCpy(destination, source, elementCount * sizeof(T));
            }

            return target;
        }

        /// <summary>门户段加载：紧凑编码 → 展开成原生 <see cref="NavPortal"/>。</summary>
        private unsafe BufferHandle LoadPortals(
            BufferHandle current,
            ref BufferHandle spare,
            byte* blob,
            NavBlobSegment segment,
            int elementCount)
        {
            BufferHandle target = AcquireSegment<NavPortal>(current, ref spare, elementCount,
                out NavPortal* destination);
            if (destination != null)
            {
                NavBlobCodec.ReadPortals(NavBlobReader.Segment(blob, segment), destination,
                    elementCount, NavBlobReader.ResolveClusterIndexBits(NavBlobReader.ReadHeader(blob)));
            }

            return target;
        }

        /// <summary>边段加载：紧凑编码 → 展开成原生 <see cref="NavClusterEdge"/>。</summary>
        private unsafe BufferHandle LoadEdges(
            BufferHandle current,
            ref BufferHandle spare,
            byte* blob,
            int elementCount)
        {
            BufferHandle target = AcquireSegment<NavClusterEdge>(current, ref spare, elementCount,
                out NavClusterEdge* destination);
            if (destination != null)
            {
                NavBlobCodec.ReadEdges(
                    NavBlobReader.Segment(blob, NavBlobSegment.ClusterEdges), destination,
                    elementCount, NavBlobReader.ResolveClusterIndexBits(NavBlobReader.ReadHeader(blob)));
            }

            return target;
        }

        /// <summary>
        /// 备槽复用（热替换零分配）：容量够就写备用槽，否则销毁备用槽并新建；
        /// 写完后旧当前句柄降级为备用槽。
        /// </summary>
        private unsafe BufferHandle AcquireSegment<T>(
            BufferHandle current,
            ref BufferHandle spare,
            long elementCount,
            out T* destination)
            where T : unmanaged
        {
            BufferHandle target;
            if (elementCount <= 0)
            {
                // 空段：不分配；旧备用销毁，旧当前降级为备用。
                if (!spare.IsNull) m_World.DestroyBuffer<T>(spare);
                destination = null;
                target = BufferHandle.Null;
                spare = current;
                return target;
            }

            bool reuseSpare = !spare.IsNull && m_World.GetBufferLength<T>(spare) >= elementCount;
            if (reuseSpare)
            {
                target = spare;
            }
            else
            {
                if (!spare.IsNull)
                {
                    m_World.DestroyBuffer<T>(spare);
                }
                target = m_World.CreateSizedBuffer<T>((int)elementCount);
            }

            destination = (T*)m_World.GetBuffer<T>(target).UnsafePtr;
            spare = current;
            return target;
        }

        // ---- 运行时查询（量化读取）----

        /// <summary>
        /// 代理半径 → 距离场量化等级（可走判定的<b>唯一口径</b>）。
        ///
        /// 距离场按 <c>MaxBakeRadius</c> 满量程量化（8 位 → 255 级，16 位 → 65535 级），
        /// 半径越大等级越高、可走格要求越严；半径按 <c>[0, MaxBakeRadius]</c> 夹取。
        /// 半径传 0 即「只看占据、不看净空」的旧口径。
        ///
        /// <b>播种 / 推进 / 查询三处必须传同一个半径</b>：不一致会让场在
        /// 「播种时算可走、查询时算不可走」的体素上留下空洞，梯度指向不可走格。
        /// 这个值还与 <see cref="IsWalkable"/>、投影系统同口径 —— 偏离就会撕出
        /// 「投影认为可走、流场认为不可走」的夹缝带。
        /// </summary>
        public static int RequiredLevelFor(float agentRadius, byte distanceBits, float maxBakeRadius)
        {
            int levels = distanceBits == 16 ? 65535 : 255;
            float maxRadius = math.max(maxBakeRadius, 1e-6f);
            return (int)math.round(math.clamp(agentRadius, 0f, maxRadius) / maxRadius * levels);
        }

        /// <summary>体素可通行判定：在界、未占据、距离场量化值 ≥ 半径量化值。</summary>
        public readonly bool IsWalkable(int3 voxel, float agentRadius)
        {
            NavWorld state = State;
            var grid = Grid;
            if (!grid.IsInside(voxel)) return false;
            long index = grid.VoxelIndex(voxel);

            var occupancy = m_World.GetBuffer<byte>(state.Occupancy);
            if ((occupancy[(int)(index >> 3)] & (byte)(1u << (int)(index & 7))) != 0) return false;

            int required = RequiredLevelFor(agentRadius, state.DistanceBits, state.MaxBakeRadius);

            if (state.DistanceBits == 16)
            {
                var distance = m_World.GetBuffer<ushort>(state.Distance);
                return distance[(int)index] >= required;
            }
            else
            {
                var distance = m_World.GetBuffer<byte>(state.Distance);
                return distance[(int)index] >= required;
            }
        }

        /// <summary>体素区域 id（越界 / 占据返回 -1）。</summary>
        public readonly int RegionAt(int3 voxel)
        {
            NavWorld state = State;
            var grid = Grid;
            if (!grid.IsInside(voxel)) return -1;
            long index = grid.VoxelIndex(voxel);
            var occupancy = m_World.GetBuffer<byte>(state.Occupancy);
            if ((occupancy[(int)(index >> 3)] & (byte)(1u << (int)(index & 7))) != 0) return -1;
            return m_World.GetBuffer<int>(state.Region)[(int)index];
        }

        /// <summary>占据判定（越界视为占据）。</summary>
        public readonly bool IsOccupied(int3 voxel)
        {
            NavWorld state = State;
            var grid = Grid;
            if (!grid.IsInside(voxel)) return true;
            long index = grid.VoxelIndex(voxel);
            var occupancy = m_World.GetBuffer<byte>(state.Occupancy);
            return (occupancy[(int)(index >> 3)] & (byte)(1u << (int)(index & 7))) != 0;
        }

        // ---- 流场缓存 ----

        /// <summary>距离场代际（动态障碍局部重算后递增）。</summary>
        public readonly int FieldEpoch => State.FieldEpoch;

        /// <summary>推进距离场代际：动态障碍改动了距离场后调用，派生数据据此作废。</summary>
        public void BumpFieldEpoch() => MutableState.FieldEpoch++;


        /// <summary>
        /// 确保流场槽位数组存在且容量匹配；数量变化时连同各槽的场缓冲一并重建。
        /// </summary>
        public unsafe void ConfigureFlowFields(int slotCount)
        {
            ref NavWorld state = ref MutableState;
            if (slotCount <= 0)
            {
                ReleaseFlowFields();
                return;
            }

            if (state.FlowSlotCount == slotCount && !state.FlowSlots.IsNull)
            {
                state.FlowReady = 1;
                return;
            }

            ReleaseFlowFields();
            // 用 CreateSizedBuffer 而不是 CreateBuffer：后者只设容量、逻辑长度为 0，
            // 而消费方是按槽位数取指针索引的。
            state.FlowSlots = m_World.CreateSizedBuffer<NavFlowFieldSlot>(slotCount);
            state.FlowSlotCount = slotCount;
            state.FlowReady = 1;
        }

        /// <summary>槽位记录数组基址；未配置时返回 null。</summary>
        public unsafe NavFlowFieldSlot* FlowSlots()
        {
            NavWorld state = State;
            if (state.FlowSlots.IsNull) return null;
            BufferSpan<NavFlowFieldSlot> span = m_World.GetBuffer<NavFlowFieldSlot>(state.FlowSlots);
            if (span.Length < state.FlowSlotCount) return null;
            return (NavFlowFieldSlot*)span.UnsafePtr;
        }

        /// <summary>释放单个槽位的场缓冲并清空记录。</summary>
        public void ReleaseFlowSlot(ref NavFlowFieldSlot slot)
        {
            if (!slot.Distances.IsNull) m_World.DestroyBuffer<float>(slot.Distances);
            if (!slot.HeapCosts.IsNull) m_World.DestroyBuffer<float>(slot.HeapCosts);
            if (!slot.HeapVoxels.IsNull) m_World.DestroyBuffer<int>(slot.HeapVoxels);
            slot = default;
        }

        /// <summary>释放全部槽位。</summary>
        public unsafe void ReleaseFlowFields()
        {
            ref NavWorld state = ref MutableState;
            if (state.FlowSlots.IsNull)
            {
                state.FlowSlotCount = 0;
                state.FlowReady = 0;
                return;
            }

            NavFlowFieldSlot* slots =
                (NavFlowFieldSlot*)m_World.GetBuffer<NavFlowFieldSlot>(state.FlowSlots).UnsafePtr;
            for (int i = 0; i < state.FlowSlotCount; i++) ReleaseFlowSlot(ref slots[i]);

            m_World.DestroyBuffer<NavFlowFieldSlot>(state.FlowSlots);
            state.FlowSlots = BufferHandle.Null;
            state.FlowSlotCount = 0;
            state.FlowReady = 0;
        }

        /// <summary>
        /// 为该槽位播种：按需分配场缓冲（体素数变化时重建），重置距离后以目标为源。
        /// 目标不可走时场被标记完成但全为 ∞ —— 查询恒失败，不会返回垃圾方向。
        /// </summary>
        public unsafe bool SeedFlowSlot(ref NavFlowFieldSlot slot, int3 target, int generation)
            => SeedFlowSlot(ref slot, target, generation, 0f);

        /// <summary>
        /// 播种单源场，净空按 <paramref name="agentRadius"/> 判定。
        /// 半径须与后续 <see cref="StepFlowSlot(ref NavFlowFieldSlot, long, float)"/>、
        /// 梯度查询一致（见 <see cref="RequiredLevelFor"/>）。
        /// </summary>
        public unsafe bool SeedFlowSlot(
            ref NavFlowFieldSlot slot, int3 target, int generation, float agentRadius)
        {
            long voxelCount = Grid.VoxelCount;
            if (slot.Distances.IsNull || slot.VoxelCount != (int)voxelCount)
            {
                ReleaseFlowSlot(ref slot);
                // 同上：消费方按 voxelCount / HeapCapacity 取指针索引，长度必须一并设好。
                slot.Distances = m_World.CreateSizedBuffer<float>((int)voxelCount);
                slot.HeapCosts = m_World.CreateSizedBuffer<float>(HeapCapacity(voxelCount));
                slot.HeapVoxels = m_World.CreateSizedBuffer<int>(HeapCapacity(voxelCount));
                slot.VoxelCount = (int)voxelCount;
            }

            slot.Target = target;
            slot.Generation = generation;
            slot.FieldEpoch = State.FieldEpoch;
            slot.Complete = 0;
            slot.HeapCount = 0;

            NavFlowFieldSolver.Context context = BuildFlowContext(slot, agentRadius);
            NavFlowFieldSolver.Reset(ref context, voxelCount);
            bool seeded = NavFlowFieldSolver.Seed(ref context, target);
            slot.HeapCount = context.HeapCount;
            if (!seeded) slot.Complete = 1;
            return seeded;
        }

        /// <summary>推进该槽位的波前；返回波前是否已耗尽（净空按 0：只看占据）。</summary>
        public unsafe bool StepFlowSlot(ref NavFlowFieldSlot slot, long popBudget)
            => StepFlowSlot(ref slot, popBudget, 0f);

        /// <summary>
        /// 推进该槽位的波前，净空按 <paramref name="agentRadius"/> 判定
        /// （须与播种时同一个半径，见 <see cref="RequiredLevelFor"/>）。
        /// </summary>
        public unsafe bool StepFlowSlot(ref NavFlowFieldSlot slot, long popBudget, float agentRadius)
        {
            NavFlowFieldSolver.Context context = BuildFlowContext(slot, agentRadius);
            bool complete = NavFlowFieldSolver.Step(ref context, popBudget);
            slot.HeapCount = context.HeapCount;
            slot.Complete = complete ? 1 : 0;
            return complete;
        }

        /// <summary>世界点到流场目标的下一步落点；场未完成或已到局部最优时返回 false。</summary>
        public unsafe bool TryGetFlowNext(ref NavFlowFieldSlot slot, float3 worldPosition, out float3 next)
            => TryGetFlowNext(ref slot, worldPosition, out next, 0f);

        /// <summary>
        /// 世界点到流场目标的下一步落点，净空按 <paramref name="agentRadius"/> 判定
        /// （须与建场时同一个半径，否则梯度会在建场时判可走、查询时判不可走的格上断掉）。
        /// </summary>
        public unsafe bool TryGetFlowNext(
            ref NavFlowFieldSlot slot, float3 worldPosition, out float3 next, float agentRadius)
        {
            next = worldPosition;
            if (slot.Complete == 0 || slot.Distances.IsNull) return false;

            NavGrid grid = Grid;
            NavFlowFieldSolver.Context context = BuildFlowContext(slot, agentRadius);
            if (!NavFlowFieldSolver.TryGetNext(ref context, grid.WorldToVoxelOnGrid(worldPosition),
                    out int3 nextVoxel))
                return false;

            next = grid.VoxelToWorld(nextVoxel);
            return true;
        }

        /// <summary>
        /// 沿流场梯度从 <paramref name="start"/> 下降到 <paramref name="goal"/>，
        /// 导出体素路径。因为距离值单调递减、图有限，只要可达就必然收敛到源；
        /// 容量不足或中途失向则返回 false（调用方回退分层 A*）。
        /// </summary>
        public unsafe bool TryExtractFlowPath(
            ref NavFlowFieldSlot slot, int3 start, int3 goal, int3* waypoints, int capacity,
            out int count)
            => TryExtractFlowPath(ref slot, start, goal, waypoints, capacity, out count, 0f);

        /// <summary>
        /// 同上，净空按 <paramref name="agentRadius"/> 判定
        /// （须与建场时同一个半径，见 <see cref="RequiredLevelFor"/>）。
        /// </summary>
        public unsafe bool TryExtractFlowPath(
            ref NavFlowFieldSlot slot, int3 start, int3 goal, int3* waypoints, int capacity,
            out int count, float agentRadius)
        {
            count = 0;
            if (slot.Complete == 0 || capacity <= 0) return false;

            NavGrid grid = Grid;
            if (!grid.IsInside(start) || !grid.IsInside(goal)) return false;

            NavFlowFieldSolver.Context context = BuildFlowContext(slot, agentRadius);
            int3 current = start;
            waypoints[count++] = current;

            while (!current.Equals(goal))
            {
                if (count >= capacity) return false;
                if (!NavFlowFieldSolver.TryGetNext(ref context, current, out int3 next)) return false;
                if (next.Equals(current)) return false;

                current = next;
                waypoints[count++] = current;
            }

            return true;
        }

        /// <summary>波前堆容量：Dijkstra 波前宽度上界按体素数计，惰性删除会重复入堆，故留 4 倍余量。</summary>
        private static int HeapCapacity(long voxelCount)
        {
            long capacity = voxelCount * 4;
            if (capacity > int.MaxValue - 8) capacity = int.MaxValue - 8;
            return (int)math.max(capacity, 1024);
        }

        private unsafe NavFlowFieldSolver.Context BuildFlowContext(
            in NavFlowFieldSlot slot, float agentRadius)
        {
            NavWorld state = State;
            return new NavFlowFieldSolver.Context
            {
                Grid = Grid,
                Connectivity = state.Connectivity,
                Distances = (float*)m_World.GetBuffer<float>(slot.Distances).UnsafePtr,
                DistanceLevels = (byte*)m_World.GetBuffer<byte>(state.Distance).UnsafePtr,
                Occupancy = (byte*)m_World.GetBuffer<byte>(state.Occupancy).UnsafePtr,
                Costs = (byte*)m_World.GetBuffer<byte>(state.Cost).UnsafePtr,
                HeapCosts = (float*)m_World.GetBuffer<float>(slot.HeapCosts).UnsafePtr,
                HeapVoxels = (int*)m_World.GetBuffer<int>(slot.HeapVoxels).UnsafePtr,
                HeapCapacity = m_World.GetBufferLength<float>(slot.HeapCosts),
                HeapCount = slot.HeapCount,
                RequiredLevel = RequiredLevelFor(agentRadius, state.DistanceBits, state.MaxBakeRadius),
            };
        }
    }
}
