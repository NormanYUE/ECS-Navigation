using System;
using System.Threading.Tasks;
using Ember.Collision;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 体素化核心（纯算法，裸指针）：
    /// 烘焙碰撞体 → 原始距离场（米，未量化）+ 占据位集。
    /// 距离场取「到全部碰撞体的有符号距离最小值」；&lt;= 0 的格标记占据。
    /// 初始化后未被任何碰撞体覆盖的格距离为 <see cref="float.MaxValue"/>（量化时饱和到满量程）。
    ///
    /// 逐体素内核（<see cref="BakeCollider"/>）仍是 Burst 友好的标量裸指针代码；
    /// 整场烘焙（<see cref="BakeDistanceField(NavBakeInput,NavGrid,NavBakeCollider*,int,float3*,int,float*,byte*)"/>)
    /// 按轴切片并行（<see cref="System.Threading.Tasks.Parallel"/>，不依赖 Unity 运行时，CLI 下同样可用），
    /// 因此整场烘焙本身不能整体 Burst 编译。
    /// </summary>
    public static unsafe class NavVoxelizer
    {
        /// <summary>
        /// 并行烘焙门槛：体素数低于此值一律串行（并行调度开销大于收益）。
        /// 524288 体素 / 100 碰撞体规模下串行约 750 ms、18 核并行约 66 ms。
        /// </summary>
        private const long MinParallelVoxels = 1 << 14;

        /// <summary>并行调度参数（按核心数静态缓存：并行路径每次烘焙只分配作业对象 + 委托，不在逐体素循环里分配）。</summary>
        private static readonly ParallelOptions s_ParallelOptions = new()
        {
            MaxDegreeOfParallelism = Environment.ProcessorCount,
        };
        /// <summary>
        /// 计算烘焙包围盒：全部碰撞体世界 AABB 的并集，向外扩张
        /// <paramref name="margin"/>（= MaxBakeRadius，距离场满量程）。
        /// </summary>
        public static Aabb ComputeBounds(
            in NavBakeInput input,
            NavBakeCollider* colliders,
            int colliderCount,
            float3* vertexPool,
            int vertexPoolLength,
            float margin)
        {
            Aabb bounds = Aabb.Empty;
            for (int i = 0; i < colliderCount; i++)
            {
                Aabb world = WorldBounds(in colliders[i].Collider, in colliders[i].Pose,
                    input.Dimension, vertexPool, vertexPoolLength);
                bounds.Min = math.min(bounds.Min, world.Min);
                bounds.Max = math.max(bounds.Max, world.Max);
            }

            if (bounds.IsEmpty)
                return Aabb.FromCenterExtents(float3.zero, new float3(margin));

            bounds.Min -= margin;
            bounds.Max += margin;
            return bounds;
        }

        /// <summary>单个碰撞体的世界 AABB（2D 无效轴半范围保持为零，不膨胀）。</summary>
        public static Aabb WorldBounds(
            in Collider collider,
            in BodyPose pose,
            CollisionDimension dimension,
            float3* vertexPool,
            int vertexPoolLength)
        {
            ShapeBoundsMath.LocalBounds(collider, dimension,
                collider.Type == ShapeType.Polygon2D ? vertexPool + collider.Params.VertexStart : null,
                out float3 center, out float3 extents);

            // 2D 时忽略顶点池越界检查（LocalBounds 内部处理 null）；顶点数防护。
            if (collider.Type == ShapeType.Polygon2D
                && (vertexPool == null
                    || collider.Params.VertexCount < 0
                    || collider.Params.VertexStart < 0
                    || collider.Params.VertexStart > vertexPoolLength - collider.Params.VertexCount))
            {
                extents = float3.zero;
            }

            float3 worldCenter = pose.TransformPoint(center);
            float3 bx = math.abs(math.mul(pose.Rotation, new float3(1f, 0f, 0f)));
            float3 by = math.abs(math.mul(pose.Rotation, new float3(0f, 1f, 0f)));
            float3 bz = math.abs(math.mul(pose.Rotation, new float3(0f, 0f, 1f)));
            float3 worldExtents = bx * (extents.x * pose.Scale)
                + by * (extents.y * pose.Scale)
                + bz * (extents.z * pose.Scale);
            return Aabb.FromCenterExtents(worldCenter, worldExtents);
        }

        /// <summary>
        /// 烘焙距离场与占据位集。
        /// 大网格自动按轴切分 slab 并行（结果与串行逐位一致）。
        /// </summary>
        /// <param name="input">烘焙参数。</param>
        /// <param name="grid">目标网格（Dimensions 已按范围取整）。</param>
        /// <param name="colliders">碰撞体数组。</param>
        /// <param name="colliderCount">碰撞体数量。</param>
        /// <param name="vertexPool">多边形顶点池。</param>
        /// <param name="vertexPoolLength">顶点池长度。</param>
        /// <param name="distance">输出：每体素有符号距离（米），长度 = VoxelCount。</param>
        /// <param name="occupancy">输出：占据位集，长度 = ceil(VoxelCount / 8)。</param>
        public static void BakeDistanceField(
            in NavBakeInput input,
            in NavGrid grid,
            NavBakeCollider* colliders,
            int colliderCount,
            float3* vertexPool,
            int vertexPoolLength,
            float* distance,
            byte* occupancy)
        {
            BakeDistanceField(in input, in grid, colliders, colliderCount,
                vertexPool, vertexPoolLength, distance, occupancy,
                ResolveSlabCount(in grid, colliderCount));
        }

        /// <summary>
        /// 烘焙距离场与占据位集（显式 slab 数 —— 串行 / 并行等价性测试的接缝）。
        /// <paramref name="slabCount"/> = 1 时就是全串行参考实现。
        /// </summary>
        internal static void BakeDistanceField(
            in NavBakeInput input,
            in NavGrid grid,
            NavBakeCollider* colliders,
            int colliderCount,
            float3* vertexPool,
            int vertexPoolLength,
            float* distance,
            byte* occupancy,
            int slabCount)
        {
            long voxelCount = grid.VoxelCount;
            InitializeDistanceField(distance, occupancy, voxelCount);

            if (colliderCount <= 0)
                return;

            if (slabCount > 1)
            {
                // 并行：沿选定轴切 slab，每个 slab 独立写完自己的体素区间。
                // 边界在体素线性下标空间里恒为 8 的倍数（见 SlabAlignment），
                // 所以 distance 与 occupancy 的字节区间都互不相交，无需 atomic，结果确定。
                ChooseSlabAxis(in grid, out int axis, out int alignment, out int maxSlabs);
                if (slabCount > maxSlabs)
                    slabCount = maxSlabs;

                if (slabCount > 1)
                {
                    var job = new SlabBakeJob
                    {
                        Colliders = (IntPtr)colliders,
                        VertexPool = (IntPtr)vertexPool,
                        VertexPoolLength = vertexPoolLength,
                        Input = input,
                        Grid = grid,
                        Distance = (IntPtr)distance,
                        Occupancy = (IntPtr)occupancy,
                        Axis = axis,
                        Alignment = alignment,
                        SlabCount = slabCount,
                        ColliderCount = colliderCount,
                    };

                    Parallel.For(0, slabCount, s_ParallelOptions, job.ExecuteSlab);
                    return;
                }
            }

            // 串行参考路径（全网格一个 slab）。
            int3 wholeLo = int3.zero;
            int3 wholeHi = grid.Dimensions - 1;
            for (int c = 0; c < colliderCount; c++)
            {
                BakeCollider(in input, in grid, in colliders[c], vertexPool, vertexPoolLength,
                    in wholeLo, in wholeHi, distance, occupancy);
            }
        }

        /// <summary>
        /// 初始化：距离场填 <see cref="float.MaxValue"/>（0x7F7FFFFF），占据位集清零。
        /// 按 64 位宽存储（float.MaxValue 的位模式成对拼接后与字节序无关），
        /// 524288 体素实测 0.134 ms → 0.064 ms；调用方 buffer 未对齐时回退逐元素。
        /// </summary>
        private static void InitializeDistanceField(float* distance, byte* occupancy, long voxelCount)
        {
            const long maxValuePair = 0x7F7FFFFF7F7FFFFFL;

            if (((ulong)distance & 7UL) == 0UL)
            {
                long* wide = (long*)distance;
                long pairs = voxelCount >> 1;
                for (long i = 0; i < pairs; i++)
                    wide[i] = maxValuePair;
                if ((voxelCount & 1L) != 0L)
                    distance[voxelCount - 1] = float.MaxValue;
            }
            else
            {
                for (long i = 0; i < voxelCount; i++)
                    distance[i] = float.MaxValue;
            }

            long byteCount = (voxelCount + 7) / 8;
            if (((ulong)occupancy & 7UL) == 0UL)
            {
                long* wide = (long*)occupancy;
                long words = byteCount >> 3;
                for (long i = 0; i < words; i++)
                    wide[i] = 0L;
                for (long i = words << 3; i < byteCount; i++)
                    occupancy[i] = 0;
            }
            else
            {
                for (long i = 0; i < byteCount; i++)
                    occupancy[i] = 0;
            }
        }

        /// <summary>
        /// 自动选择 slab 数：无并行收益时返回 1（串行）。
        /// slab 数取核心数的 2 倍（交给线程池做负载均衡），上限受可切分轴长度约束；
        /// 单核平台（如 WebGL，<see cref="Environment.ProcessorCount"/> = 1）一律串行，
        /// 不进入并行分支。
        /// </summary>
        private static int ResolveSlabCount(in NavGrid grid, int colliderCount)
        {
            if (colliderCount <= 0)
                return 1;
            int processors = Environment.ProcessorCount;
            if (processors <= 1)
                return 1;
            if (grid.VoxelCount < MinParallelVoxels)
                return 1;

            ChooseSlabAxis(in grid, out _, out _, out int maxSlabs);
            if (maxSlabs <= 1)
                return 1;

            int target = processors * 2;
            return target < maxSlabs ? target : maxSlabs;
        }

        /// <summary>
        /// 选择切片轴：取能切出最多有效 slab 的轴（并列时取该轴维度更大者）。
        /// 所选轴的可切单位数 = ceil(维度 / <paramref name="alignment"/>)。
        /// </summary>
        /// <param name="alignment">沿该轴每走一步允许的最小坐标步长（保证线性下标 8 对齐）。</param>
        /// <param name="maxSlabs">该轴能切出的最大 slab 数。</param>
        internal static void ChooseSlabAxis(in NavGrid grid, out int axis, out int alignment, out int maxSlabs)
        {
            axis = -1;
            alignment = 1;
            maxSlabs = 1;

            for (int candidate = 0; candidate < 3; candidate++)
            {
                int dim = candidate == 0 ? grid.Dimensions.x
                    : candidate == 1 ? grid.Dimensions.y : grid.Dimensions.z;
                if (dim < 2)
                    continue;

                int candidateAlignment = SlabAlignment(in grid, candidate);
                int candidateSlabs = (dim + candidateAlignment - 1) / candidateAlignment;
                if (candidateSlabs < 2)
                    continue;

                bool better = candidateSlabs > maxSlabs
                    || (candidateSlabs == maxSlabs && dim > SlabAxisDimension(in grid, axis));
                if (!better)
                    continue;

                axis = candidate;
                alignment = candidateAlignment;
                maxSlabs = candidateSlabs;
            }
        }

        private static int SlabAxisDimension(in NavGrid grid, int axis) => axis == 0 ? grid.Dimensions.x
            : axis == 1 ? grid.Dimensions.y
            : axis == 2 ? grid.Dimensions.z : 0;

        /// <summary>
        /// 沿 <paramref name="axis"/> 切片的坐标步长：步长 × 该轴线性 stride 必须是 8 的倍数，
        /// 这样每个 slab 起点在体素线性下标空间里落整字节边界，占据位集的字节区间互不相交。
        /// </summary>
        internal static int SlabAlignment(in NavGrid grid, int axis)
        {
            long stride = axis == 0 ? 1L : axis == 1 ? grid.Dimensions.x
                : (long)grid.Dimensions.x * grid.Dimensions.y;
            if ((stride & 7L) == 0L) return 1;
            if ((stride & 3L) == 0L) return 2;
            if ((stride & 1L) == 0L) return 4;
            return 8;
        }

        /// <summary>单个 slab 在切片轴上的坐标闭区间。</summary>
        internal static void SlabCoordinateRange(int slab, int axisCount, int alignment, int slabCount,
            out int coordLo, out int coordHi)
        {
            int units = (axisCount + alignment - 1) / alignment;
            int unitsPerSlab = units / slabCount;
            int remainder = units % slabCount;
            int startUnit = 0;
            for (int s = 0; s < slab; s++)
                startUnit += unitsPerSlab + (s < remainder ? 1 : 0);

            int unitCount = unitsPerSlab + (slab < remainder ? 1 : 0);
            coordLo = startUnit * alignment;
            int coordEnd = (startUnit + unitCount) * alignment;
            coordHi = (coordEnd < axisCount ? coordEnd : axisCount) - 1;
        }

        /// <summary>
        /// 并行烘焙共享状态（每次烘焙分配一次；指针走 <see cref="IntPtr"/> 才能被线程闭包引用）。
        /// 每个 slab 只写自己的体素区间，因此无锁、无 atomic。
        /// </summary>
        private sealed unsafe class SlabBakeJob
        {
            public IntPtr Colliders;
            public IntPtr VertexPool;
            public int VertexPoolLength;
            public int ColliderCount;
            public NavBakeInput Input;
            public NavGrid Grid;
            public IntPtr Distance;
            public IntPtr Occupancy;
            public int Axis;
            public int Alignment;
            public int SlabCount;

            public void ExecuteSlab(int slab)
            {
                int axisCount = Axis == 0 ? Grid.Dimensions.x
                    : Axis == 1 ? Grid.Dimensions.y : Grid.Dimensions.z;
                SlabCoordinateRange(slab, axisCount, Alignment, SlabCount,
                    out int coordLo, out int coordHi);
                if (coordHi < coordLo)
                    return;

                int3 slabLo = int3.zero;
                int3 slabHi = Grid.Dimensions - 1;
                if (Axis == 0) { slabLo.x = coordLo; slabHi.x = coordHi; }
                else if (Axis == 1) { slabLo.y = coordLo; slabHi.y = coordHi; }
                else { slabLo.z = coordLo; slabHi.z = coordHi; }

                NavBakeCollider* colliders = (NavBakeCollider*)Colliders;
                float3* vertexPool = (float3*)VertexPool;
                float* distance = (float*)Distance;
                byte* occupancy = (byte*)Occupancy;

                for (int c = 0; c < ColliderCount; c++)
                {
                    BakeCollider(in Input, in Grid, in colliders[c], vertexPool, VertexPoolLength,
                        in slabLo, in slabHi, distance, occupancy);
                }
            }
        }

        /// <summary>
        /// 单个碰撞体写入距离场 / 占据位集，写入范围是碰撞体覆盖盒与 slab 的交集。
        /// 逐体素写入顺序（z → y → x、碰撞体按下标升序）与串行实现完全一致，
        /// 所以 slab 切分不改变任何体素的累加顺序 —— 结果逐位相同。
        /// </summary>
        private static void BakeCollider(
            in NavBakeInput input,
            in NavGrid grid,
            in NavBakeCollider entry,
            float3* vertexPool,
            int vertexPoolLength,
            in int3 slabLo,
            in int3 slabHi,
            float* distance,
            byte* occupancy)
        {
            Aabb world = WorldBounds(in entry.Collider, in entry.Pose,
                input.Dimension, vertexPool, vertexPoolLength);

            // 覆盖范围：世界 AABB 再扩张满量程（超出量程的距离全部饱和，无需覆盖）。
            float3 min = world.Min - input.MaxBakeRadius;
            float3 max = world.Max + input.MaxBakeRadius;
            int3 lo = math.max(math.max(grid.WorldToVoxel(min), int3.zero), slabLo);
            int3 hi = math.min(math.min(grid.WorldToVoxel(max), grid.Dimensions - 1), slabHi);

            for (int z = lo.z; z <= hi.z; z++)
            for (int y = lo.y; y <= hi.y; y++)
            for (int x = lo.x; x <= hi.x; x++)
            {
                int3 voxel = new(x, y, z);
                float3 point = grid.VoxelToWorld(voxel);
                // ShapeQuery 内部按 collider.Params.VertexStart 访问完整池，不要预偏移。
                float signedDistance = ShapeQuery.ClosestPoint(
                    in entry.Collider, in entry.Pose, input.Dimension, point,
                    vertexPool, vertexPoolLength,
                    out _, out _);

                long index = grid.VoxelIndex(voxel);
                if (signedDistance < distance[index])
                    distance[index] = signedDistance;
                if (signedDistance <= 0f)
                    occupancy[index >> 3] |= (byte)(1u << (int)(index & 7));
            }
        }

        /// <summary>
        /// 应用标注层：可行走覆盖推翻占据位，代价乘数写入独立代价数组。
        /// </summary>
        /// <param name="costs">输出：每体素代价乘数（1.0 默认），长度 = VoxelCount。</param>
        public static void ApplyAnnotations(
            in NavGrid grid,
            NavBakeAnnotation* annotations,
            int annotationCount,
            float* distance,
            byte* occupancy,
            float* costs)
        {
            long voxelCount = grid.VoxelCount;
            for (long i = 0; i < voxelCount; i++)
                costs[i] = 1f;

            for (int a = 0; a < annotationCount; a++)
            {
                ref readonly NavBakeAnnotation annotation = ref annotations[a];
                if (annotation.WalkableOverride == 0 && annotation.CostMultiplier <= 0f) continue;

                int3 lo = math.max(grid.WorldToVoxel(annotation.Region.Min), int3.zero);
                int3 hi = math.min(grid.WorldToVoxel(annotation.Region.Max), grid.Dimensions - 1);

                for (int z = lo.z; z <= hi.z; z++)
                for (int y = lo.y; y <= hi.y; y++)
                for (int x = lo.x; x <= hi.x; x++)
                {
                    long index = grid.VoxelIndex(new int3(x, y, z));
                    if (annotation.WalkableOverride == 1)
                    {
                        occupancy[index >> 3] &= (byte)~(1u << (int)(index & 7));
                        if (distance[index] <= 0f) distance[index] = float.Epsilon;
                    }
                    else if (annotation.WalkableOverride == 2)
                    {
                        occupancy[index >> 3] |= (byte)(1u << (int)(index & 7));
                    }

                    if (annotation.CostMultiplier > 0f)
                        costs[index] = annotation.CostMultiplier;
                }
            }
        }
    }
}
