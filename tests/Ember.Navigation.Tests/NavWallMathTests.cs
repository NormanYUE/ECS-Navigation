using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 墙体数学（速度裁剪 + 同侧外推）：验收里「禁区不可进入」的两条实现路径。
    ///
    /// 场景一律手工铺位集与距离场（与 <see cref="NavProjectionRawTests"/> 同一套做法）：
    /// 网格 2D（<c>Dimensions = (x, 1, z)</c>、体素 0.5 m），可走 = 未占据且距离场 255，
    /// 墙 = 占据且距离 0。用例锁住四件事：开敞场地不动速度、正面/斜角入墙只剩切向、
    /// 距离场退化时的方向回退、以及<b>纠正绝不跨过占据体素</b>。
    /// </summary>
    public unsafe class NavWallMathTests
    {
        private static NavGrid MakeGrid(int x, int z) => new()
        {
            Origin = float3.zero,
            VoxelSize = 0.5f,
            Dimensions = new int3(x, 1, z),
            TileSize = 32,
        };

        /// <summary>全部体素清空、距离场拉满（255 = 任意半径都可走）。</summary>
        private static void FillFree(in NavGrid grid, byte* occupancy, byte* distance)
        {
            int voxels = (int)grid.VoxelCount;
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = 255;
        }

        private static void FillFree(in NavGrid grid, byte* occupancy, ushort* distance)
        {
            int voxels = (int)grid.VoxelCount;
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = ushort.MaxValue;
        }

        /// <summary>把一个体素变成实体墙（占据 + 距离 0）。</summary>
        private static void Occupy(in NavGrid grid, byte* occupancy, byte* distance, int3 voxel)
        {
            int index = (int)grid.VoxelIndex(voxel);
            occupancy[index >> 3] |= (byte)(1u << (index & 7));
            distance[index] = 0;
        }

        private static void Occupy(in NavGrid grid, byte* occupancy, ushort* distance, int3 voxel)
        {
            int index = (int)grid.VoxelIndex(voxel);
            occupancy[index >> 3] |= (byte)(1u << (index & 7));
            distance[index] = 0;
        }

        /// <summary>沿 z 铺一堵 x 方向的墙（墙厚 = <paramref name="thickness"/> 个体素）。</summary>
        private static void OccupyWall(in NavGrid grid, byte* occupancy, byte* distance, int startX, int thickness)
        {
            for (int x = startX; x < startX + thickness; x++)
            for (int z = 0; z < grid.Dimensions.z; z++)
                Occupy(in grid, occupancy, distance, new int3(x, 0, z));
        }

        [Test]
        public void ClipVelocity_OpenField_KeepsVelocityUntouched()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            float3 position = grid.VoxelToWorld(new int3(8, 0, 8));
            float3 velocity = new(3f, 0f, 2f);

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.False, "开敞场地不该触发裁剪");
            Assert.That(clipped, Is.EqualTo(velocity));
        }

        [Test]
        public void ClipVelocity_HeadOnWall_LeavesNoNormalComponent()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);   // x=8 一堵 0.5 m 的墙

            float3 position = grid.VoxelToWorld(new int3(7, 0, 8));   // 撞墙前一个体素
            float3 velocity = new(20f, 0f, 0f);                       // 正对墙

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(math.lengthsq(clipped), Is.LessThan(1e-6f), $"正面撞墙应被清零，实际 {clipped}");
        }

        [Test]
        public void ClipVelocity_ObliqueEntry_KeepsTangentialComponent()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            float3 position = grid.VoxelToWorld(new int3(7, 0, 8));
            float3 velocity = new(20f, 0f, 6f);   // 斜着撞墙：+x 分量该没，+z 分量该留

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"法向没清掉：{clipped}");
            Assert.That(clipped.z, Is.EqualTo(6f).Within(1e-4f), $"切向被吃掉：{clipped}");
            Assert.That(clipped.y, Is.EqualTo(0f).Within(1e-4f));
        }

        /// <summary>
        /// 封闭 L 形墙角：主轴切向仍会撞上另一面墙，必须继续复验，不能把
        /// “清掉一个法向后的切向”当作安全速度直接放行。
        /// </summary>
        [Test]
        public void ClipVelocity_ClosedLCorner_StopsInsteadOfKeepingBlockedTangent()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            OccupyWall(in grid, occupancy, distance, 8, 1);        // x = 8
            for (int x = 0; x < grid.Dimensions.x; x++)
                Occupy(in grid, occupancy, distance, new int3(x, 0, 8));   // z = 8

            float3 position = grid.VoxelToWorld(new int3(7, 0, 7));
            float3 velocity = new(6f, 0f, 6f);

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.05f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(math.lengthsq(clipped), Is.LessThan(1e-6f),
                $"封闭墙角没有可走方向时必须停住，实际 {clipped}");
        }

        /// <summary>
        /// 第 378 步的真实拐角：位置在主墙前一个体素，速度几乎沿 x、只有很小的 +y
        /// 分量。主轴法向是 -x，清 x 后剩 +y 会撞上水平墙；改选 y 轴回退应保留
        /// 原速度的 x 分量，沿墙滑出，而不是整颗清零。
        /// </summary>
        [Test]
        public void ClipVelocity_Tick378Corner_SlidesOnSafeAxis()
        {
            NavGrid grid = new()
            {
                Origin = new float3(-53f, 22f, 0f),
                VoxelSize = 0.5f,
                Dimensions = new int3(32, 16, 1),
                TileSize = 16,
            };

            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            for (int x = 22; x < grid.Dimensions.x; x++)
            for (int y = 8; y < grid.Dimensions.y; y++)
                Occupy(in grid, occupancy, distance, new int3(x, y, 0));

            float3 position = new(-41.790226f, 25.99993f, 0f);
            float3 velocity = new(-5.61494637f, 0.007194742f, 0f);
            const float deltaTime = 0.0166666675f;

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, deltaTime, 26, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(velocity.x).Within(1e-4f),
                $"改选轴后应保留可走的 x 分量，实际 {clipped}");
            Assert.That(clipped.y, Is.EqualTo(0f).Within(1e-4f), $"撞墙的 y 分量应清掉，实际 {clipped}");
            Assert.That(clipped.z, Is.EqualTo(0f).Within(1e-4f));

            int3 end = grid.WorldToVoxelOnGrid(position + clipped * deltaTime);
            Assert.That(end, Is.EqualTo(new int3(22, 7, 0)),
                $"滑动后的落点必须可走，实际体素 {end}");
        }

        [Test]
        public void ClipVelocity_16BitDistanceField_Tick378Corner_SlidesOnSafeAxis()
        {
            NavGrid grid = new()
            {
                Origin = new float3(-53f, 22f, 0f),
                VoxelSize = 0.5f,
                Dimensions = new int3(32, 16, 1),
                TileSize = 16,
            };

            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            ushort* distance = stackalloc ushort[voxels];
            FillFree(in grid, occupancy, distance);

            for (int x = 22; x < grid.Dimensions.x; x++)
            for (int y = 8; y < grid.Dimensions.y; y++)
                Occupy(in grid, occupancy, distance, new int3(x, y, 0));

            float3 position = new(-41.790226f, 25.99993f, 0f);
            float3 velocity = new(-5.61494637f, 0.007194742f, 0f);
            const float deltaTime = 0.0166666675f;

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, null, distance, position, velocity, deltaTime, 26, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(velocity.x).Within(1e-4f),
                $"16 位距离场下也应保留可走的 x 分量，实际 {clipped}");
            Assert.That(clipped.y, Is.EqualTo(0f).Within(1e-4f));
            Assert.That(grid.WorldToVoxelOnGrid(position + clipped * deltaTime), Is.EqualTo(new int3(22, 7, 0)));
        }

        /// <summary>
        /// 3D 双轴墙：x=8 与 y=8 两面墙同时挡住，z 轴仍可走。单轴回退必须能
        /// 保留 z 分量，同时不把 x/y 的撞墙分量带进去。
        /// </summary>
        [Test]
        public void ClipVelocity_3DDoubleAxisCorner_KeepsOnlyWalkableAxis()
        {
            NavGrid grid = new()
            {
                Origin = float3.zero,
                VoxelSize = 0.5f,
                Dimensions = new int3(16, 16, 16),
                TileSize = 16,
            };

            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            for (int y = 0; y < grid.Dimensions.y; y++)
            for (int z = 0; z < grid.Dimensions.z; z++)
                Occupy(in grid, occupancy, distance, new int3(8, y, z));

            for (int x = 0; x < grid.Dimensions.x; x++)
            for (int z = 0; z < grid.Dimensions.z; z++)
                Occupy(in grid, occupancy, distance, new int3(x, 8, z));

            float3 position = grid.VoxelToWorld(new int3(7, 7, 8));
            float3 velocity = new(6f, 6f, 4f);

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.05f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f));
            Assert.That(clipped.y, Is.EqualTo(0f).Within(1e-4f));
            Assert.That(clipped.z, Is.EqualTo(4f).Within(1e-4f), $"双轴墙应只留可走的 z 轴，实际 {clipped}");
        }

        [Test]
        public void ClipVelocity_PredictedPointOutsideGrid_IsClipped()
        {
            NavGrid grid = MakeGrid(8, 8);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            float3 position = grid.VoxelToWorld(new int3(7, 0, 4));   // 贴着 x 上界
            float3 velocity = new(20f, 0f, 0f);                       // 0.4 m 后出界

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True, "预测落点越界必须当墙处理");
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"越界方向没被清掉：{clipped}");
        }

        [Test]
        public void ClipVelocity_StepLongerThanVoxel_IsBlockedByMidpointSample()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            float3 position = grid.VoxelToWorld(new int3(7, 0, 8));
            float3 velocity = new(60f, 0f, 0f);   // 0.02 s × 60 m/s = 1.2 m：一步跨过整堵墙

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            // 落点是对面 x=9 的可走体素 —— 不做中点采样就会隧穿过去，这里必须被挡住。
            Assert.That(blocked, Is.True, "一步跨过一个体素以上必须补中点采样");
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"隧穿没被挡住：{clipped}");
        }

        [Test]
        public void ClipVelocity_AlreadyInsideWall_AllowsOnlyOutwardComponent()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 7, 3);   // x=7..9 三体素厚

            float3 position = grid.VoxelToWorld(new int3(7, 0, 8));   // 已经站在墙里
            float3 velocity = new(-2f, 0f, 0f);                       // 朝外（-x）

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped, Is.EqualTo(velocity), "已在墙内时朝外的分量必须留着，否则永远出不来");
        }

        [Test]
        public void ExitDirection_ZeroGradient_FallsBackToNearestWalkableAxis()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            // 墙内体素两侧距离场都是 255 → 梯度为零，只能靠「最近可走体素」给方向。
            float3 direction = NavWallMath.ExitDirection(
                in grid, occupancy, distance, null, new int3(8, 0, 8),
                grid.VoxelToWorld(new int3(7, 0, 8)), 1);

            Assert.That(direction, Is.EqualTo(new float3(-1f, 0f, 0f)),
                $"退化时应给出体素轴方向（回代理来的那一侧），实际 {direction}");
        }

        [Test]
        public void ExitDirection_FlipsGradientTowardReferenceSide()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            // 手动做一个「净空往 -x 增长」的坡：梯度会指向 -x，而代理在 +x 那一侧。
            int3 wall = new(8, 0, 8);
            distance[(int)grid.VoxelIndex(new int3(7, 0, 8))] = 200;
            distance[(int)grid.VoxelIndex(new int3(9, 0, 8))] = 100;

            float3 reference = grid.VoxelToWorld(new int3(9, 0, 8));
            float3 direction = NavWallMath.ExitDirection(
                in grid, occupancy, distance, null, wall, reference, 1);

            Assert.That(direction.x, Is.GreaterThan(0f),
                $"梯度指向墙的另一侧时必须翻回来（同侧外推），实际 {direction}");
        }

        [Test]
        public void TryStepToWalkable_StepsOutOfSingleVoxelWall()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, new int3(8, 0, 8), new float3(-1f, 0f, 0f), 1,
                NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle);

            Assert.That(found, Is.True);
            Assert.That(target, Is.EqualTo(new int3(7, 0, 8)));
            Assert.That(blockedByObstacle, Is.False);
        }

        [Test]
        public void TryStepToWalkable_RefusesToCrossOccupiedVoxels()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 7, 3);   // x=7..9；x=10 是可走的

            int3 origin = new(7, 0, 8);
            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, origin, new float3(1f, 0f, 0f), 1,
                NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle);

            Assert.That(found, Is.False, "对面可走也不许穿过中间两个占据体素");
            Assert.That(blockedByObstacle, Is.True);
            Assert.That(target, Is.EqualTo(origin), "失败时目标必须是原位，不能是墙另一侧");
        }

        [Test]
        public void ProjectionCorrection_ThreeVoxelWall_StaysUnresolvedInsteadOfCrossing()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 7, 3);

            // 代理停在墙正中间：距离场在这里没有坡度，最近可走体素在两侧都隔着占据体素。
            int3 voxel = new(8, 0, 8);
            float3 position = grid.VoxelToWorld(voxel);

            float3 direction = NavWallMath.ExitDirection(
                in grid, occupancy, distance, null, voxel, position, 1);
            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, voxel, direction, 1,
                NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle);

            Assert.That(found, Is.False, "墙中间没有同侧出口时，宁可这一 tick 不纠正");
            Assert.That(blockedByObstacle, Is.True);
            Assert.That(target, Is.EqualTo(voxel), "不允许瞬移到墙另一侧");
        }

        [Test]
        public void ProjectionCorrection_TwoVoxelWall_ExitsOnNearestSide()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 2);   // x=8,9

            int3 voxel = new(8, 0, 8);   // 墙的进侧体素
            float3 direction = NavWallMath.ExitDirection(
                in grid, occupancy, distance, null, voxel, grid.VoxelToWorld(voxel), 1);
            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, voxel, direction, 1,
                NavWallMath.MaxExitSteps, out int3 target, out _);

            Assert.That(found, Is.True);
            Assert.That(target.x, Is.EqualTo(7), $"应退回到进侧，不能跳到 x=10 那一侧（实际 {target}）");
        }

        [Test]
        public void RemoveNormal_KeepsTangentialComponent()
        {
            float3 tangential = NavWallMath.RemoveNormal(new float3(3f, 4f, 0f), new float3(2f, 0f, 0f));

            Assert.That(tangential.x, Is.EqualTo(0f).Within(1e-4f));
            Assert.That(tangential.y, Is.EqualTo(4f).Within(1e-4f));
            Assert.That(tangential.z, Is.EqualTo(0f).Within(1e-4f));
        }

        [Test]
        public void VoxelStep_IgnoresInactiveAxis()
        {
            NavGrid grid = MakeGrid(16, 16);   // 2D：y 轴无效

            Assert.That(NavWallMath.VoxelStep(new float3(0f, 9f, 0f), in grid), Is.EqualTo(int3.zero),
                "只沿无效轴的方向不许产生体素步进");
            Assert.That(NavWallMath.VoxelStep(new float3(0f, 9f, -1f), in grid),
                Is.EqualTo(new int3(0, 0, -1)));
        }

        /// <summary>
        /// 预测位移 2.04 体素（1.02 m）：两端可走、中间穿墙的经典反例。
        /// 只有 0/0.5/1 三个采样点时，中点舍入到墙外的自由体素，隧穿过去；
        /// 逐段（≤1 体素）采样后总有一段落在墙上。
        /// </summary>
        [Test]
        public void ClipVelocity_TwoAnd_04VoxelStep_CannotTunnelOneVoxelWall()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);   // 墙占世界 x ∈ [4.0, 4.5)

            float3 position = new(3.99f, 0.25f, 4.25f);   // 贴着墙的 -x 侧（体素 7）
            float3 velocity = new(20.4f, 0f, 0f);         // 0.05 s × 20.4 m/s = 1.02 m = 2.04 体素

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.05f, 1, out bool blocked);

            // 落点 x = 5.01（体素 10，自由）—— 只采两端/中点会直接从墙里穿过去。
            Assert.That(blocked, Is.True, "2.04 体素的一步必须被逐段采样拦住");
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"隧穿没被挡住：{clipped}");
        }

        /// <summary>
        /// 位移超过预测硬上限（4 体素）时按比例缩到上限：只削「本 tick 能走多远」，
        /// 不整颗清速度，也不留没检查过的位移。
        /// </summary>
        [Test]
        public void ClipVelocity_HugeStep_IsClampedToCheckedWindow()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            float3 position = grid.VoxelToWorld(new int3(2, 0, 8));
            float3 velocity = new(200f, 0f, 0f);   // 0.02 s × 200 = 4 m = 8 体素 > 4 体素上限

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True, "速度被缩放过就必须让调用方写回");
            Assert.That(clipped.x, Is.EqualTo(100f).Within(1e-3f),
                $"预测位移应被夹到 4 体素（2.0 m），实际 {clipped}");
        }

        [Test]
        public void ClipVelocity_HugeStep_StillCannotTunnelWall()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);

            float3 position = grid.VoxelToWorld(new int3(5, 0, 8));
            float3 velocity = new(300f, 0f, 0f);   // 6 m 的一步，夹到 2 m 后仍需拦住墙

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"高速一步没被墙拦住：{clipped}");
        }

        /// <summary>
        /// 已经在墙里（stranded）时不许放行完整速度：落点刚被判为不可走，
        /// 里面的法向（往里钻）必须清掉，只留外向分量 + 切向。
        /// </summary>
        [Test]
        public void ClipVelocity_StrandedInsideWall_DropsInwardComponent()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 7, 3);   // x=7..9：从 (7,0,8) 往里是 +x

            float3 position = grid.VoxelToWorld(new int3(7, 0, 8));
            float3 velocity = new(2f, 0f, 6f);   // +x 往里钻，+z 沿墙滑

            float3 clipped = NavWallMath.ClipVelocity(
                in grid, occupancy, distance, null, position, velocity, 0.02f, 1, out bool blocked);

            Assert.That(blocked, Is.True);
            Assert.That(clipped.x, Is.EqualTo(0f).Within(1e-4f), $"墙里的法向分量被原样放行了：{clipped}");
            Assert.That(clipped.z, Is.EqualTo(6f).Within(1e-4f), $"切向不该被吃掉：{clipped}");
        }

        /// <summary>
        /// 1 体素厚的占据墙、来向 +x：环搜索按 dx 升序会恒选 −x 侧，
        /// 必须靠「同侧」条件把它挡掉，退回代理来的那一侧。
        /// </summary>
        [Test]
        public void ExitDirection_ZeroGradient_NeverPicksOppositeSideOfIncomingDirection()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            OccupyWall(in grid, occupancy, distance, 8, 1);   // 1 体素厚：两侧距离场都是 255

            int3 voxel = new(8, 0, 8);
            float3 reference = grid.VoxelToWorld(new int3(9, 0, 8));   // 代理从 +x 撞进来

            float3 direction = NavWallMath.ExitDirection(
                in grid, occupancy, distance, null, voxel, reference, 1);

            Assert.That(direction.x, Is.GreaterThan(0f),
                $"来向 +x 时不许选到 −x 侧（那就是闪出墙外），实际 {direction}");

            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, voxel, direction, 1,
                NavWallMath.MaxExitSteps, out int3 target, out _);

            Assert.That(found, Is.True);
            Assert.That(target.x, Is.EqualTo(9), $"应退回 +x 侧，实际 {target}");
        }

        /// <summary>主轴正对墙角时回退次轴：斜向出口不必直接判 unresolved。</summary>
        [Test]
        public void TryStepToWalkable_FallsBackToSecondAxisWhenPrimaryIsBlocked()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);
            Occupy(in grid, occupancy, distance, new int3(1, 0, 8));   // 只堵住主轴的第一格

            bool found = NavWallMath.TryStepToWalkable(
                in grid, occupancy, distance, null, new int3(0, 0, 8), new float3(2f, 0f, 1f), 1,
                NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle);

            Assert.That(found, Is.True, "主轴被挡时应该试次轴");
            Assert.That(target, Is.EqualTo(new int3(0, 0, 9)));
            Assert.That(blockedByObstacle, Is.False, "次轴走通了就不算「跨墙被拦」");
        }
    }
}
