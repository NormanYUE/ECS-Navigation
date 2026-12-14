using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 细胞级墙体数学：把「禁区不可进入」拆成两个纯函数 —— 积分前的速度裁剪与
    /// 纠正时的同侧外推方向。
    ///
    /// <b>为什么是纯函数</b>：两段逻辑都要能在 CLI 里被单元测试直接钉住（<c>float3</c>/<c>int3</c> 进出），
    /// 而 World 托管侧缓冲只能通过裸指针传进来。这里不持有任何状态、不做分配，
    /// 可走判据与 <see cref="NavProjectionSystem.IsWalkableRaw"/> 共用同一份（同一口径），
    /// 与 <see cref="NavWorldView.IsWalkable"/> 等价。
    ///
    /// <b>为什么速度要裁剪，而不是只夹位置</b>：位置夹取只能事后纠正 —— 位置已经写进墙里了，
    /// 下一帧速度还指着墙，于是每帧「顶墙 → 被拉回 → 再顶」抖动（投影阶跃）。
    /// 在积分前把法向分量清掉，落点从一开始就不会进墙：交点处只剩沿墙的切向速度，
    /// 这正是沿墙滑动该有的行为。
    ///
    /// <b>为什么外推必须「同侧」</b>：1.5 m 的薄墙，从墙内出发的「最近可走体素」可能就在
    /// 另一侧 —— 直接瞬移过去就是验收里说的「闪出墙外」。梯度方向本身分不出两侧，
    /// 所以要用参考点（代理当前所在位置）把方向翻回它来的那一侧，并且逐体素走、
    /// 每步都要求候选体素未被占据：只要有一个占据体素挡在中间，就不许跨过去。
    /// </summary>
    public static class NavWallMath
    {
        /// <summary>
        /// 纠正时允许沿外推方向最多走几步体素。3 步 × 0.5 m = 1.5 m，
        /// 覆盖「代理中心刚蹭进墙半个身位」的全部常见情形；再深就交给「保持原位 + 计入未解决」，
        /// 不允许为了救一个代理而跨过墙。
        /// </summary>
        public const int MaxExitSteps = 3;

        /// <summary>
        /// 单次速度裁剪最多检查几个体素的预测位移 —— <b>硬上限</b>，不是「通常不会超过」。
        /// 超过它的那一部分位移在预测阶段就按比例丢掉（速度随之缩放），于是
        /// 「两端可走、中间穿墙」永远缺一段没被采样过的位移可用：反例构造不出来。
        /// 0.5 m 体素 + 0.02 s 步长下相当于 100 m/s，正常代理碰不到；只有 dt 掉帧/
        /// 传送式速度才会被削，削的是「本 tick 少走一点」，不是清速度。
        /// </summary>
        public const int MaxPredictionVoxels = 4;

        /// <summary>
        /// 积分前的速度裁剪：预测路径上不可走时清掉速度的法向分量、保留切向。
        ///
        /// <b>预测范围</b>：把预测位移切成 ≤1 体素一段、最多 <see cref="MaxPredictionVoxels"/> 段，
        /// <b>逐段</b>判可走（段长 ≤ 体素边长时体素下标每轴最多跳 1，薄墙藏不到两段之间），
        /// 任一段不可走即裁剪。位移超过上限时按比例缩到上限 —— 见
        /// <see cref="MaxPredictionVoxels"/>。慢速代理（本包常态）只付一次判定，热路径不变。
        ///
        /// <b>裁剪后的复验</b>：清掉主轴法向后，切向仍可能撞上另一面墙（L 形/方块拐角），
        /// 所以切向和轴回退候选都复用同一套逐段判定；每条候选路径最多
        /// <see cref="MaxPredictionVoxels"/> 段，不会把“看起来是切向”的撞墙速度直接放行。
        ///
        /// <b>已经站在墙里时</b>：允许朝外的分量通过（否则代理永远出不来，等于判死刑），
        /// 但只放行「外向分量 + 切向」——落点刚被判为不可走，原样放行整个速度
        /// 等于把位置写进另一堵墙。位置侧的纠正由 <see cref="NavProjectionSystem"/> 负责。
        /// </summary>
        /// <param name="grid">网格描述（体素坐标 ↔ 世界坐标）。</param>
        /// <param name="occupancy">占据位集裸指针（每体素 1 bit）。</param>
        /// <param name="distance8">8 位距离场裸指针；16 位时传 <c>null</c>。</param>
        /// <param name="distance16">16 位距离场裸指针；8 位时传 <c>null</c>。</param>
        /// <param name="position">代理当前位置（世界坐标）。</param>
        /// <param name="velocity">待裁剪速度（米/秒）。</param>
        /// <param name="deltaTime">本次积分用的时间步（秒）；&lt;= 0 时原样返回。</param>
        /// <param name="required">可走判定所需的距离场量化等级（<see cref="NavWorldView.RequiredLevelFor"/>）。</param>
        /// <param name="blocked">是否发生了裁剪（调用方据此决定要不要写回速度）。</param>
        public static unsafe float3 ClipVelocity(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            float3 position,
            float3 velocity,
            float deltaTime,
            int required,
            out bool blocked)
        {
            blocked = false;
            if (deltaTime <= 0f) return velocity;

            float voxelSize = math.max(grid.VoxelSize, 1e-6f);
            float3 delta = velocity * deltaTime;
            float distance = math.length(delta);

            // 位移硬上限：超出的部分本 tick 不预测、也不允许走（缩放速度）。
            // 这是「任意 |v·dt| 都不隧穿」的全部依据 —— 被检查的路径长度永远是
            // min(|v·dt|, MaxPredictionVoxels 个体素)，采样段长永远 ≤ 1 体素。
            float limit = voxelSize * MaxPredictionVoxels;
            if (distance > limit)
            {
                float scale = limit / distance;
                velocity *= scale;
                delta *= scale;
                distance = limit;
                blocked = true;   // 速度被改写，调用方必须写回
            }

            int samples = (int)math.clamp(
                math.ceil(distance / voxelSize), 1f, (float)MaxPredictionVoxels);

            // 主路径与后面的候选复验共用同一套逐段判定；候选只复用这里算出的
            // samples，不再为更短的速度重复开平方。
            if (IsPathClear(
                    in grid, occupancy, distance8, distance16,
                    position, delta, samples, required, out int3 voxel))
                return velocity;

            blocked = true;

            // 外推方向量化到体素轴再清法向：45° 拐角的梯度只清掉 ~50% 法向分量，
            // 剩下的 cos45·sin45 ≈ 0.5 还在往墙里钻。
            float3 exit = ExitDirection(in grid, occupancy, distance8, distance16, voxel, position, required);
            float3 normalDirection = QuantizeDirection(exit, in grid);
            float3 tangential = RemoveNormal(velocity, normalDirection);

            int3 current = grid.WorldToVoxelOnGrid(position);
            bool stranded = !grid.IsInside(current)
                || !NavProjectionSystem.IsWalkableRaw(
                    in grid, occupancy, distance8, distance16, current, required);

            if (stranded)
            {
                // 已在墙里：保留原来的向外逃生语义，不拿候选路径把它覆盖掉。
                if (math.lengthsq(normalDirection) <= 0f) return tangential;

                // 已在墙里：只放行外向分量 + 切向。原样放行整个速度会把位置写进另一堵墙。
                float3 outward = math.normalize(normalDirection);
                float outwardSpeed = math.max(0f, math.dot(velocity, outward));
                return outwardSpeed * outward + tangential;
            }

            // 当前体素可走：先复验清掉主轴法向后的切向。切向本身仍可能撞上
            // 另一面墙（L 形墙角），不能只因为它“看起来是切向”就放行。
            if (math.lengthsq(tangential) <= 0f) return float3.zero;
            if (IsPathClear(
                    in grid, occupancy, distance8, distance16,
                    position, tangential * deltaTime, samples, required, out _))
                return tangential;

            // 轴回退只从原始受限速度删一个轴分量；不基于已经删过的 tangential
            // 继续删，避免把两个方向叠加成既非原速度也不贴墙的向量。
            for (int axis = 0; axis < 3; axis++)
            {
                float3 candidateNormal = AxisNormal(axis);
                if (math.abs(math.dot(candidateNormal, normalDirection)) > 0f) continue;
                if (math.abs(math.dot(velocity, candidateNormal)) <= 0f) continue;

                float3 candidate = RemoveNormal(velocity, candidateNormal);
                if (math.lengthsq(candidate) <= 0f) continue;
                if (IsPathClear(
                        in grid, occupancy, distance8, distance16,
                        position, candidate * deltaTime, samples, required, out _))
                    return candidate;
            }

            // 3D 双轴墙：两个轴都堵住时，保留原始受限速度里仅剩的一个可走轴。
            // 这仍然是原速度的投影，方向不会反转，也不会绕过 stranded 的逃生分支。
            for (int axis = 0; axis < 3; axis++)
            {
                float3 candidate = KeepAxis(velocity, axis);
                if (math.lengthsq(candidate) <= 0f) continue;
                if (IsPathClear(
                        in grid, occupancy, distance8, distance16,
                        position, candidate * deltaTime, samples, required, out _))
                    return candidate;
            }

            return float3.zero;
        }

        /// <summary>
        /// 沿 <paramref name="delta"/> 逐段预测并判可走。主路径与裁剪后的候选路径共用
        /// 这一份实现：段数由调用方按原位移算好（上限 <see cref="MaxPredictionVoxels"/>），
        /// 候选路径只复用同一个段数，不再重复计算长度或开平方。
        /// </summary>
        /// <returns>整段路径都可走时返回 <c>true</c>；否则在 <paramref name="blockedVoxel"/>
        /// 返回第一个不可走体素。</returns>
        private static unsafe bool IsPathClear(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            float3 position,
            float3 delta,
            int samples,
            int required,
            out int3 blockedVoxel)
        {
            int count = math.clamp(samples, 1, MaxPredictionVoxels);
            blockedVoxel = int3.zero;

            for (int i = 1; i <= count; i++)
            {
                int3 voxel = grid.WorldToVoxelOnGrid(position + delta * (i / (float)count));
                blockedVoxel = voxel;
                if (grid.IsInside(voxel)
                    && NavProjectionSystem.IsWalkableRaw(
                        in grid, occupancy, distance8, distance16, voxel, required))
                    continue;

                return false;
            }

            return true;
        }

        /// <summary>单轴单位法向；<paramref name="axis"/> 只能是 0/1/2。</summary>
        private static float3 AxisNormal(int axis) => axis switch
        {
            0 => new float3(1f, 0f, 0f),
            1 => new float3(0f, 1f, 0f),
            _ => new float3(0f, 0f, 1f),
        };

        /// <summary>只保留速度的一个轴分量，符号不变（不制造反向速度）。</summary>
        private static float3 KeepAxis(float3 velocity, int axis) => axis switch
        {
            0 => new float3(velocity.x, 0f, 0f),
            1 => new float3(0f, velocity.y, 0f),
            _ => new float3(0f, 0f, velocity.z),
        };

        /// <summary>
        /// 不可走体素 → 「同侧」外推方向（世界空间向量，未单位化：梯度量级即可）。
        ///
        /// 做法：距离场的中心差分梯度（指向净空增大的方向），再用参考点把符号翻到代理
        /// 所在的那一侧 —— 薄墙两侧的梯度可能对称或偏向远端，不翻就会把人推到墙外。
        /// 梯度为零（距离场在山脊或整片堵死处退化）、或体素在网格外时，退回
        /// 「指向最近可走体素的体素轴方向」；连可走体素都找不到就返回零向量，
        /// 调用方的逐体素外推随即放弃（保持原位），不会产生任何跨墙位移。
        /// </summary>
        /// <param name="grid">网格描述。</param>
        /// <param name="occupancy">占据位集裸指针。</param>
        /// <param name="distance8">8 位距离场裸指针；16 位时传 <c>null</c>。</param>
        /// <param name="distance16">16 位距离场裸指针；8 位时传 <c>null</c>。</param>
        /// <param name="voxel">被判为不可走的体素（通常是预测落点或代理当前体素）。</param>
        /// <param name="reference">参考位置（世界坐标）：决定「同侧」是哪一侧。</param>
        /// <param name="required">可走判定所需的距离场量化等级。</param>
        public static unsafe float3 ExitDirection(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            int3 voxel,
            float3 reference,
            int required)
        {
            if (!grid.IsInside(voxel)) return OutsideStep(in grid, voxel);

            float3 center = grid.VoxelToWorld(voxel);
            float3 gradient = new(
                SampleDistance(in grid, distance8, distance16, voxel + new int3(1, 0, 0))
                    - SampleDistance(in grid, distance8, distance16, voxel + new int3(-1, 0, 0)),
                SampleDistance(in grid, distance8, distance16, voxel + new int3(0, 1, 0))
                    - SampleDistance(in grid, distance8, distance16, voxel + new int3(0, -1, 0)),
                SampleDistance(in grid, distance8, distance16, voxel + new int3(0, 0, 1))
                    - SampleDistance(in grid, distance8, distance16, voxel + new int3(0, 0, -1)));

            if (math.lengthsq(gradient) > 0f)
            {
                // 同侧：梯度只管「往净空大的地方」，薄墙另一侧也可能是净空大的那一侧。
                if (math.dot(gradient, reference - center) < 0f) gradient = -gradient;
                return gradient;
            }

            // 退化：距离场在这里没有坡度，只能问「最近的可走体素在哪边」。
            // 只取方向（而且是体素轴方向，不是对角线偏移）—— 逐体素外推仍会拒绝
            // 任何跨过占据体素的一步；轴方向同时保证速度裁剪不会凭空造出新的轴向速度。
            //
            // 同侧约束：候选必须落在参考点那一侧。1 体素厚的墙体两侧距离相等，
            // 环搜索会恒选 −x 侧（环内 dx 升序）—— 那正是「从 +x 来的代理被甩到墙
            // 另一侧」的缺口。整环都没有同侧可走体素时返回零向量（保持原位），
            // 宁可这一 tick unresolved，也不跨墙。
            if (NavProjectionSystem.TryFindNearestWalkableSameSide(
                    in grid, occupancy, distance8, distance16, voxel, required, reference,
                    out int3 nearest))
            {
                int3 axis = VoxelStep((float3)(nearest - voxel), in grid);
                if (axis.x != 0 || axis.y != 0 || axis.z != 0) return (float3)axis;
            }

            return float3.zero;
        }

        /// <summary>
        /// 沿方向逐体素外推到第一个可走体素：每步只走一个体素轴，且必须未被占据
        /// （<b>不允许跨过占据体素</b>）。界外、占据、步数用尽都算失败。
        ///
        /// <b>主轴失败后回退次轴</b>：斜向出口（梯度是 45°）在主轴上常正对着墙角，
        /// 沿次轴往往一格就出去了。两次都是单轴、都要求逐体素未占据，不存在斜穿。
        /// </summary>
        /// <param name="grid">网格描述。</param>
        /// <param name="occupancy">占据位集裸指针。</param>
        /// <param name="distance8">8 位距离场裸指针；16 位时传 <c>null</c>。</param>
        /// <param name="distance16">16 位距离场裸指针；8 位时传 <c>null</c>。</param>
        /// <param name="origin">起点体素（不可走的那个）。</param>
        /// <param name="direction">外推方向（<see cref="ExitDirection"/> 的返回值）。</param>
        /// <param name="required">可走判定所需的距离场量化等级。</param>
        /// <param name="maxSteps">每条轴最多走几步（硬上限，无界循环禁止）。</param>
        /// <param name="result">找到的可走体素；失败时为 <paramref name="origin"/>。</param>
        /// <param name="blockedByObstacle">是否因为「下一个体素被占据或越界」而放弃 ——
        /// 这一类正是「本来会被瞬移到墙另一侧」的情形，供调用方单独计数。</param>
        public static unsafe bool TryStepToWalkable(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            int3 origin,
            float3 direction,
            int required,
            int maxSteps,
            out int3 result,
            out bool blockedByObstacle)
        {
            result = origin;
            blockedByObstacle = false;
            if (maxSteps <= 0) return false;

            int3 step = VoxelStep(direction, in grid);
            if (step.x == 0 && step.y == 0 && step.z == 0) return false;

            if (TryStepAxis(
                    in grid, occupancy, distance8, distance16, origin, step, required, maxSteps,
                    out result, out blockedByObstacle))
                return true;

            // 主轴被挡住时再试次轴：斜向出口往往在主轴正对墙角，沿次轴一格就出去了。
            bool primaryBlocked = blockedByObstacle;
            int3 secondary = SecondaryStep(direction, in grid, step);
            if (secondary.x == 0 && secondary.y == 0 && secondary.z == 0)
            {
                result = origin;
                return false;
            }

            if (TryStepAxis(
                    in grid, occupancy, distance8, distance16, origin, secondary, required, maxSteps,
                    out result, out bool secondaryBlocked))
            {
                blockedByObstacle = false;
                return true;
            }

            // 两条轴都被挡住才算「跨墙被拦」：调用方靠这个数看「没接上积分前的裁剪」。
            blockedByObstacle = primaryBlocked || secondaryBlocked;
            result = origin;
            return false;
        }

        /// <summary>沿单个体素轴向走最多 <paramref name="maxSteps"/> 步，逐体素要求未占据。</summary>
        private static unsafe bool TryStepAxis(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            int3 origin,
            int3 step,
            int required,
            int maxSteps,
            out int3 result,
            out bool blockedByObstacle)
        {
            result = origin;
            blockedByObstacle = false;

            int3 cursor = origin;
            for (int i = 0; i < maxSteps; i++)
            {
                int3 candidate = cursor + step;
                if (!grid.IsInside(candidate))
                {
                    blockedByObstacle = true;
                    return false;
                }

                long index = grid.VoxelIndex(candidate);
                if ((occupancy[(int)(index >> 3)] & (byte)(1u << (int)(index & 7))) != 0)
                {
                    blockedByObstacle = true;
                    return false;
                }

                if (NavProjectionSystem.IsWalkableRaw(
                        in grid, occupancy, distance8, distance16, candidate, required))
                {
                    result = candidate;
                    return true;
                }

                cursor = candidate;
            }

            return false;
        }

        /// <summary>次轴 = 主轴之外分量最大的那个轴（无则零向量）。</summary>
        private static int3 SecondaryStep(float3 direction, in NavGrid grid, int3 primary)
        {
            int3 dimensions = grid.Dimensions;
            if (dimensions.z <= 1) direction.z = 0f;
            if (dimensions.y <= 1) direction.y = 0f;

            if (primary.x != 0) direction.x = 0f;
            else if (primary.y != 0) direction.y = 0f;
            else direction.z = 0f;

            return VoxelStep(direction, in grid);
        }

        /// <summary>
        /// 世界方向 → 单轴体素步进（±1 或零）。无效轴（2D 网格的常数轴）先归零 ——
        /// 否则 2D 场景会被 z 分量带着走，踩到网格外。
        /// </summary>
        /// <param name="direction">世界空间方向（无需单位化）。</param>
        /// <param name="grid">网格描述（用于判断哪个轴是无效轴）。</param>
        public static int3 VoxelStep(float3 direction, in NavGrid grid)
        {
            int3 dimensions = grid.Dimensions;
            if (dimensions.z <= 1) direction.z = 0f;
            if (dimensions.y <= 1) direction.y = 0f;

            float ax = math.abs(direction.x);
            float ay = math.abs(direction.y);
            float az = math.abs(direction.z);
            if (ax <= 0f && ay <= 0f && az <= 0f) return int3.zero;

            if (ax >= ay && ax >= az) return new int3(direction.x >= 0f ? 1 : -1, 0, 0);
            if (ay >= az) return new int3(0, direction.y >= 0f ? 1 : -1, 0);
            return new int3(0, 0, direction.z >= 0f ? 1 : -1);
        }

        /// <summary>
        /// 把世界方向量化到体素轴（<see cref="VoxelStep"/>）：拐角处 45° 的梯度当法向用
        /// 只清掉 ~50% 的法向分量，量化后才真正贴墙滑动。量化后退化为零向量
        /// （分量全落在无效轴上）时退回原方向。
        /// </summary>
        /// <param name="direction">世界空间方向（无需单位化）。</param>
        /// <param name="grid">网格描述（用于判断哪个轴是无效轴）。</param>
        public static float3 QuantizeDirection(float3 direction, in NavGrid grid)
        {
            int3 step = VoxelStep(direction, in grid);
            return step.x == 0 && step.y == 0 && step.z == 0 ? direction : (float3)step;
        }

        /// <summary>
        /// 清掉速度沿 <paramref name="direction"/> 的分量、保留切向（沿墙滑动）。
        /// 方向为零向量时原样返回（无从分解，不做任何猜测）。
        /// </summary>
        /// <param name="velocity">待裁剪速度。</param>
        /// <param name="direction">挡在路上的方向（<see cref="ExitDirection"/> 的返回值）。</param>
        public static float3 RemoveNormal(float3 velocity, float3 direction)
        {
            float lengthSq = math.lengthsq(direction);
            if (lengthSq <= 0f) return velocity;

            float3 normal = math.normalize(direction);
            return velocity - math.dot(velocity, normal) * normal;
        }

        /// <summary>体素中心距离场值；界外按 0（最差）处理 —— 网格边界等价于墙。</summary>
        private static unsafe int SampleDistance(
            in NavGrid grid, byte* distance8, ushort* distance16, int3 voxel)
        {
            if (!grid.IsInside(voxel)) return 0;

            long index = grid.VoxelIndex(voxel);
            return distance16 != null ? distance16[(int)index] : distance8[(int)index];
        }

        /// <summary>网格外的体素 → 指回网格内部的方向（越界轴反向，各轴独立）。</summary>
        private static float3 OutsideStep(in NavGrid grid, int3 voxel)
        {
            int3 dimensions = grid.Dimensions;
            int3 step = int3.zero;
            if (voxel.x < 0) step.x = 1;
            else if (voxel.x >= dimensions.x) step.x = -1;
            if (voxel.y < 0) step.y = 1;
            else if (voxel.y >= dimensions.y) step.y = -1;
            if (voxel.z < 0) step.z = 1;
            else if (voxel.z >= dimensions.z) step.z = -1;
            return (float3)step;
        }
    }
}
