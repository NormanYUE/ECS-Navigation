using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 体素级 A*（纯算法，裸指针）：可行走判定 / 代价层 / 可选簇约束
    /// （RestrictNode ≥ 0 时只扩展到 voxel→node 等于该值的格 —— 簇内细化用）。
    /// 分帧：Step 以弹出预算推进；路径由父指针链回溯。
    /// 确定性：堆同 f 按下标升序。
    ///
    /// <b>状态重置走世代号，不整体清零</b>：g / 父指针是「按整张体素表」大小的数组，
    /// 每次搜索前清一遍的代价与网格体积成正比，而一次请求实际触碰的格往往只有一小片。
    /// 给两张表配一份等长的世代标记后，<see cref="Reset"/> 只翻一个计数：
    /// 标记不等于当前世代即「未访问」，读写都按这个口径解释。代价由此变成
    /// 「按触碰过的节点付费」。
    /// </summary>
    public static unsafe class NavAStar
    {
        /// <summary>A* 工作区。</summary>
        public struct Context
        {
            /// <summary>网格。</summary>
            public NavGrid Grid;

            /// <summary>邻接模板。</summary>
            public int Connectivity;

            /// <summary>占据位集。</summary>
            public byte* Occupancy;

            /// <summary>距离场量化值（8 位）。</summary>
            public byte* DistanceLevels;

            /// <summary>代价乘数（byte，85 = 1.0x）。</summary>
            public byte* Costs;

            /// <summary>g 分数（仅当同下标的世代标记等于当前世代时有效）。</summary>
            public float* G;

            /// <summary>父体素下标（-1 = 无父；同样只对本次世代有效）。</summary>
            public int* Parent;

            /// <summary>
            /// 访问世代标记（与体素数等长）。null 时退回「Reset 整体清零」的老路径，
            /// 供不提供标记表的调用方使用。
            /// </summary>
            public int* VisitedStamps;

            /// <summary>
            /// 当前世代号存放处（单个 int，由工作区持有并跨帧递增）。
            /// 放在指针后面而不是塞进本结构：Context 每个 tick 重建一次，
            /// 世代号若跟着重建就从头开始，会与标记表里的旧值撞号、把旧结果认成本次访问。
            /// 有 <see cref="VisitedStamps"/> 时本字段必须非 null。
            /// </summary>
            public int* Epoch;

            /// <summary>体素 → 簇节点 id（簇内约束用； unrestricted 时可为 null）。</summary>
            public int* VoxelNodes;

            /// <summary>堆（f 值）。</summary>
            public float* HeapF;

            /// <summary>堆（体素）。</summary>
            public int* HeapVoxels;

            /// <summary>
            /// 堆内位置表（与体素数等长，供 decrease-key 用；null 时退化为惰性删除）。
            /// 容量只按体素数预留就够：每个体素在堆里至多一份。
            /// </summary>
            public int* HeapPositions;

            /// <summary>堆容量。</summary>
            public int HeapCapacity;

            /// <summary>堆长。</summary>
            public int HeapCount;

            /// <summary>可行走最低距离场等级。</summary>
            public int RequiredLevel;

            /// <summary>目标（启发式用）。</summary>
            public int3 Goal;

            /// <summary>簇内约束：&lt; 0 不约束；否则只扩展 VoxelNodes == 该值的格。</summary>
            public int RestrictNode;
        }

        private const float Infinity = float.MaxValue;

        /// <summary>
        /// 开始新一次搜索：堆清空 + 世代推进（g 视为全 ∞、父指针视为 -1）。
        /// 没有世代标记表时退回整体清零。
        /// </summary>
        public static void Reset(ref Context ctx, long voxelCount)
        {
            ctx.HeapCount = 0;

            if (ctx.VisitedStamps == null || ctx.Epoch == null)
            {
                // 世代号缺失时不能拿标记表当唯一真相（没有号可比），于是摘掉标记表，
                // 让后续读写走整体清零的老语义 —— 两张表已经清过了，不会被当成「已访问」。
                ctx.VisitedStamps = null;
                for (long i = 0; i < voxelCount; i++)
                {
                    ctx.G[i] = Infinity;
                    ctx.Parent[i] = -1;
                }
                return;
            }

            // 回绕时清一次标记表：只有在 int.MaxValue 次搜索之后才会发生，
            // 平摊到每次请求可忽略；不清则新世代的号会与残留标记重合。
            if (*ctx.Epoch >= int.MaxValue)
            {
                for (long i = 0; i < voxelCount; i++) ctx.VisitedStamps[i] = 0;
                *ctx.Epoch = 1;
            }
            else
            {
                (*ctx.Epoch)++;
            }
        }

        /// <summary>起点的可走性校验 + 入堆。不可走返回 false。</summary>
        public static bool Begin(ref Context ctx, int3 start)
        {
            var grid = ctx.Grid;
            if (!grid.IsInside(start)) return false;
            int index = grid.VoxelIndex(start);
            if (!IsWalkable(ref ctx, index)) return false;

            ctx.G[index] = 0f;
            MarkVisited(ref ctx, index);
            float f = Heuristic(ref ctx, start);
            return NavIndexedHeap.PushOrDecrease(ctx.HeapF, ctx.HeapVoxels, ctx.HeapPositions,
                ctx.HeapCapacity, ref ctx.HeapCount, f, index);
        }

        /// <summary>推进至多 <paramref name="popBudget"/> 次弹出；找到目标返回 true。</summary>
        public static bool Step(ref Context ctx, long popBudget)
        {
            var grid = ctx.Grid;
            long pops = 0;
            int goalIndex = grid.VoxelIndex(ctx.Goal);

            while (ctx.HeapCount > 0 && pops < popBudget)
            {
                if (!NavIndexedHeap.Pop(ctx.HeapF, ctx.HeapVoxels, ctx.HeapPositions,
                        ref ctx.HeapCount, out _, out int index))
                    return false;
                pops++;

                if (index == goalIndex) return true;

                Relax(ref ctx, grid, index);
            }

            return false;
        }

        /// <summary>一次跑完（预算 = 体素数上界）。</summary>
        public static bool RunToCompletion(ref Context ctx)
        {
            return Step(ref ctx, long.MaxValue);
        }

        /// <summary>
        /// 回溯路径写入调用方缓冲（起点 → 目标顺序）。
        /// 返回航点数量；缓冲不足返回 -1。
        /// </summary>
        public static int ExtractPath(ref Context ctx, int3 start, int3 goal,
            int3* waypoints, int capacity)
        {
            var grid = ctx.Grid;
            int goalIndex = grid.VoxelIndex(goal);
            int startIndex = grid.VoxelIndex(start);

            int count = 0;
            int current = goalIndex;
            bool reachedStart = false;
            while (current != -1)
            {
                if (count >= capacity) return -1;
                waypoints[count++] = grid.VoxelCoord(current);
                if (current == startIndex) { reachedStart = true; break; }
                current = ctx.Parent[current];
            }

            if (!reachedStart) return -1;

            // 反转成起点 → 目标。
            for (int i = 0; i < count / 2; i++)
            {
                (waypoints[i], waypoints[count - 1 - i]) = (waypoints[count - 1 - i], waypoints[i]);
            }
            return count;
        }

        private static void Relax(ref Context ctx, NavGrid grid, int index)
        {
            int3 voxel = grid.VoxelCoord(index);
            float g = ctx.G[index];
            float voxelSize = grid.VoxelSize;
            int3 dims = grid.Dimensions;

            for (int dz = -1; dz <= 1; dz++)
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                if (!NavNeighbor.IsValid(dims, ctx.Connectivity, voxel, dx, dy, dz, out int3 n))
                    continue;
                int ni = grid.VoxelIndex(n);
                if (!IsWalkable(ref ctx, ni)) continue;
                if (ctx.RestrictNode >= 0 && ctx.VoxelNodes[ni] != ctx.RestrictNode) continue;

                // 对角步不许切角：这一步会擦到的所有中间格都必须可走。
                // 只看终点的话，A* 会给出从两堵墙的夹角斜切过去的路径 —— 两端都可走，
                // 中间擦过的那格不可走，半径大于零的代理根本过不去：搜索说通、走起来卡死。
                if (NavCorner.IsDiagonal(dx, dy, dz)
                    && !PartialStepsWalkable(ref ctx, grid, voxel, dx, dy, dz))
                    continue;

                float step = math.length((float3)(n - voxel)) * voxelSize;
                float candidate = g + step * (ctx.Costs[ni] / 85f);

                if (candidate < GOf(ref ctx, ni))
                {
                    ctx.G[ni] = candidate;
                    ctx.Parent[ni] = index;
                    MarkVisited(ref ctx, ni);
                    float f = candidate + Heuristic(ref ctx, n);
                    // 返回 false 只在堆满时发生（配置不当）；此处与惰性删除年代一致，
                    // 让搜索自行收敛到别的路径，而不是整条请求失败。
                    NavIndexedHeap.PushOrDecrease(ctx.HeapF, ctx.HeapVoxels, ctx.HeapPositions,
                        ctx.HeapCapacity, ref ctx.HeapCount, f, ni);
                }
            }
        }

        /// <summary>
        /// 一次对角位移会擦到的中间格是否都可走。
        /// 中间偏移落在整格之内，而整格已由调用方验过界内，故不必再判界。
        /// </summary>
        private static bool PartialStepsWalkable(ref Context ctx, NavGrid grid, int3 voxel,
            int dx, int dy, int dz)
        {
            for (int mask = 1; mask < 8; mask++)
            {
                int3 offset = NavCorner.Offset(mask, dx, dy, dz);
                if (!NavCorner.IsPartial(offset, dx, dy, dz)) continue;
                if (!IsWalkable(ref ctx, grid.VoxelIndex(voxel + offset))) return false;
            }

            return true;
        }

        private static float Heuristic(ref Context ctx, int3 voxel)
        {
            // 可采纳下界：欧氏距离 × 最小代价系数（0.25x）。
            float distance = math.length((float3)(ctx.Goal - voxel)) * ctx.Grid.VoxelSize;
            return distance * 0.25f;
        }

        private static bool IsWalkable(ref Context ctx, int index)
        {
            if ((ctx.Occupancy[index >> 3] & (byte)(1u << (index & 7))) != 0) return false;
            return ctx.DistanceLevels[index] >= ctx.RequiredLevel;
        }

        /// <summary>本次世代是否访问过该体素（无标记表时恒为 true：g 已被整体清零）。</summary>
        private static bool IsVisited(ref Context ctx, int index)
            => ctx.VisitedStamps == null || ctx.VisitedStamps[index] == *ctx.Epoch;

        private static void MarkVisited(ref Context ctx, int index)
        {
            if (ctx.VisitedStamps != null) ctx.VisitedStamps[index] = *ctx.Epoch;
        }

        /// <summary>g 值；未访问即 ∞（不再靠数组里残留的旧值表达「未达」）。</summary>
        private static float GOf(ref Context ctx, int index)
            => IsVisited(ref ctx, index) ? ctx.G[index] : Infinity;
    }
}
