using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 投影系统的内部接缝：裸指针可走判定与环形搜索。
    ///
    /// 这两段是被优化过的热点 —— 判定从 <c>NavWorldView.IsWalkable</c> 换成按 tick 取一次指针，
    /// 搜索改成接收指针。用例锁住三件事：位集边界、8/16 位距离场、环形扫描顺序
    /// （顺序变了就等于换了个投影目标，行为会静默漂移）。
    /// </summary>
    public unsafe class NavProjectionRawTests
    {
        private static NavGrid MakeGrid(int x, int z) => new()
        {
            Origin = float3.zero,
            VoxelSize = 0.5f,
            Dimensions = new int3(x, 1, z),
            TileSize = 32,
        };

        [Test]
        public void IsWalkableRaw_MatchesOccupancyBitsAndLevel_8Bit()
        {
            NavGrid grid = MakeGrid(8, 4);
            int voxels = (int)grid.VoxelCount;

            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];

            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = (byte)(i * 7);
            // 每 5 个体素占一个 —— 覆盖字节内 0..7 的各种位位置。
            for (int i = 0; i < voxels; i += 5) occupancy[i >> 3] |= (byte)(1u << (i & 7));

            int[] requiredLevels = { 0, 1, 40, 200, 255 };

            for (int z = 0; z < 4; z++)
            for (int x = 0; x < 8; x++)
            {
                int3 voxel = new(x, 0, z);
                int index = (int)grid.VoxelIndex(voxel);
                bool occupied = (occupancy[index >> 3] & (byte)(1u << (index & 7))) != 0;

                for (int r = 0; r < requiredLevels.Length; r++)
                {
                    int required = requiredLevels[r];
                    bool expected = !occupied && distance[index] >= required;

                    bool actual = NavProjectionSystem.IsWalkableRaw(
                        in grid, occupancy, distance, null, voxel, required);

                    Assert.That(actual, Is.EqualTo(expected),
                        $"voxel=({x},0,{z}) index={index} required={required} occupied={occupied}");
                }
            }
        }

        [Test]
        public void IsWalkableRaw_MatchesOccupancyBitsAndLevel_16Bit()
        {
            NavGrid grid = MakeGrid(4, 2);
            int voxels = (int)grid.VoxelCount;

            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            ushort* distance = stackalloc ushort[voxels];

            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = (ushort)(i * 4000);
            for (int i = 0; i < voxels; i += 3) occupancy[i >> 3] |= (byte)(1u << (i & 7));

            for (int z = 0; z < 2; z++)
            for (int x = 0; x < 4; x++)
            {
                int3 voxel = new(x, 0, z);
                int index = (int)grid.VoxelIndex(voxel);
                bool occupied = (occupancy[index >> 3] & (byte)(1u << (index & 7))) != 0;
                int required = 20_000;
                bool expected = !occupied && distance[index] >= required;

                bool actual = NavProjectionSystem.IsWalkableRaw(
                    in grid, occupancy, null, distance, voxel, required);

                Assert.That(actual, Is.EqualTo(expected), $"voxel index={index}");
            }
        }

        [Test]
        public void TryFindNearestWalkable_PicksFirstCandidateInRingScanOrder()
        {
            NavGrid grid = MakeGrid(9, 9);
            int voxels = (int)grid.VoxelCount;

            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = 255;

            // 只堵中心一个体素：环 1 的第一个候选应按 dz→dy→dx 升序取到 (3,0,3)
            // （y=-1 越界被跳过，于是 dy=0、dx=-1 先命中）。
            int3 center = new(4, 0, 4);
            int centerIndex = (int)grid.VoxelIndex(center);
            occupancy[centerIndex >> 3] |= (byte)(1u << (centerIndex & 7));
            distance[centerIndex] = 0;

            bool found = NavProjectionSystem.TryFindNearestWalkable(
                in grid, occupancy, distance, null, center, 1, out int3 target);

            Assert.That(found, Is.True);
            Assert.That(target, Is.EqualTo(new int3(3, 0, 3)));
        }

        [Test]
        public void TryFindNearestWalkable_ReturnsFalseWhenAllRingsBlocked()
        {
            NavGrid grid = MakeGrid(9, 9);
            int voxels = (int)grid.VoxelCount;

            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0xFF;
            for (int i = 0; i < voxels; i++) distance[i] = 0;

            bool found = NavProjectionSystem.TryFindNearestWalkable(
                in grid, occupancy, distance, null, new int3(4, 0, 4), 1, out _);

            Assert.That(found, Is.False);
        }

        [Test]
        public void TryFindNearestWalkable_FindsWalkableBeyondOneRing()
        {
            NavGrid grid = MakeGrid(9, 9);
            int voxels = (int)grid.VoxelCount;

            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0;
            for (int i = 0; i < voxels; i++) distance[i] = 255;

            // 整张网格堵死，只开一个离中心 3 环的体素 —— 环 1/2 全空手，必须跨环取到它。
            int3 center = new(4, 0, 4);
            for (int i = 0; i < (voxels + 7) / 8; i++) occupancy[i] = 0xFF;
            for (int i = 0; i < voxels; i++) distance[i] = 0;

            int3 expected = new(7, 0, 4);
            int expectedIndex = (int)grid.VoxelIndex(expected);
            occupancy[expectedIndex >> 3] &= (byte)~(1u << (expectedIndex & 7));
            distance[expectedIndex] = 255;

            bool found = NavProjectionSystem.TryFindNearestWalkable(
                in grid, occupancy, distance, null, center, 1, out int3 target);

            Assert.That(found, Is.True);
            Assert.That(target, Is.EqualTo(expected));
        }
    }
}
