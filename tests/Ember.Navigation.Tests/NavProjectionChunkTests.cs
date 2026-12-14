using Ember.Core;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 投影纯 chunk 处理函数回归：直接喂裸指针列与 chunk 描述，锁住 8/16 位距离场、
    /// 同侧投影写回（位置 + 速度法向 + 世界矩阵）、可选列缺失、未解决/跨墙计数以及多 chunk 归并。
    /// 场景沿用 <see cref="NavProjectionRawTests"/> 的手工位集 + 距离场铺法。
    /// </summary>
    public unsafe class NavProjectionChunkTests
    {
        private static NavGrid MakeGrid(int x, int z) => new()
        {
            Origin = float3.zero,
            VoxelSize = 0.5f,
            Dimensions = new int3(x, 1, z),
            TileSize = 32,
        };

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

        private static void SetOccupied(in NavGrid grid, byte* occupancy, int3 voxel)
        {
            int index = (int)grid.VoxelIndex(voxel);
            occupancy[index >> 3] |= (byte)(1u << (index & 7));
        }

        private static void SetOccupied(in NavGrid grid, byte* occupancy, int3 voxel, byte* distance, byte value)
        {
            SetOccupied(in grid, occupancy, voxel);
            distance[(int)grid.VoxelIndex(voxel)] = value;
        }

        private static void SetOccupied(in NavGrid grid, byte* occupancy, int3 voxel, ushort* distance, ushort value)
        {
            SetOccupied(in grid, occupancy, voxel);
            distance[(int)grid.VoxelIndex(voxel)] = value;
        }

        private static LocalTransform Transform(float3 position) => new()
        {
            Position = position,
            Rotation = quaternion.identity,
            Scale = 1f,
        };

        private static LocalToWorld Matrix(float4 c0, float4 c1, float4 c2, float4 c3) => new()
        {
            Value = new float4x4(c0, c1, c2, c3),
        };

        [Test]
        public void ProcessChunk_8Bit_ProjectsPositionAndSyncsVelocityAndMatrix()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            int3 wallVoxel = new(8, 0, 8);
            SetOccupied(in grid, occupancy, wallVoxel, distance, 0);
            // +x 方向距离场梯度为正：exit 方向 = +x，期望投影到 (9,0,8)。
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(-1, 0, 0))] = 100;
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(1, 0, 0))] = 255;

            float3 original = new(4.4f, 5f, 4.25f);
            float3 velocity = new(3f, 0f, 2f);
            LocalTransform* transforms = stackalloc LocalTransform[1];
            NavAgent* agents = stackalloc NavAgent[1];
            LinearVelocity* velocities = stackalloc LinearVelocity[1];
            LocalToWorld* matrices = stackalloc LocalToWorld[1];
            transforms[0] = Transform(original);
            agents[0] = new NavAgent(0f, 5f);
            velocities[0] = new LinearVelocity(velocity);
            matrices[0] = Matrix(
                new float4(1f, 0f, 0f, 0f), new float4(0f, 1f, 0f, 0f),
                new float4(0f, 0f, 1f, 0f), new float4(9f, 8f, 7f, 1f));

            var chunk = new NavProjectionChunk
            {
                TransformsPtr = (long)transforms,
                AgentsPtr = (long)agents,
                VelocitiesPtr = (long)velocities,
                MatricesPtr = (long)matrices,
                Count = 1,
            };

            NavProjectionChunkResult result = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, distance, null, 8, 0.5f, in chunk);

            float3 expected = new(4.75f, 5f, 4.25f);
            Assert.That(result.Scanned, Is.EqualTo(1));
            Assert.That(result.Penetrating, Is.EqualTo(1));
            Assert.That(result.Projected, Is.EqualTo(1));
            Assert.That(result.Unresolved, Is.EqualTo(0));
            Assert.That(result.CrossedWallPrevented, Is.EqualTo(0));
            Assert.That(transforms[0].Position.x, Is.EqualTo(expected.x).Within(1e-5f));
            Assert.That(transforms[0].Position.y, Is.EqualTo(expected.y).Within(1e-5f),
                "2D 网格的常数轴必须保留原值");
            Assert.That(transforms[0].Position.z, Is.EqualTo(expected.z).Within(1e-5f));
            Assert.That(velocities[0].Value.x, Is.EqualTo(0f).Within(1e-5f),
                "法向速度应被清掉");
            Assert.That(velocities[0].Value.z, Is.EqualTo(2f).Within(1e-5f),
                "切向速度应保留");
            float4 c3 = matrices[0].Value.c3;
            Assert.That(c3.x, Is.EqualTo(expected.x).Within(1e-5f));
            Assert.That(c3.y, Is.EqualTo(expected.y).Within(1e-5f));
            Assert.That(c3.z, Is.EqualTo(expected.z).Within(1e-5f));
            Assert.That(c3.w, Is.EqualTo(1f));
            Assert.That(matrices[0].Value.c0, Is.EqualTo(new float4(1f, 0f, 0f, 0f)),
                "非平移列不应被改写");
        }

        [Test]
        public void ProcessChunk_16Bit_RespectsRadiusLevelAndProjectsToFirstWalkableStep()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            ushort* distance = stackalloc ushort[voxels];
            FillFree(in grid, occupancy, distance);

            int3 wallVoxel = new(8, 0, 8);
            SetOccupied(in grid, occupancy, wallVoxel, distance, 0);
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(-1, 0, 0))] = 20000;
            // 半径 1 / 最大烘焙半径 2 → required = 32768。
            // 第 1 步体素距离 30000 不足等级，必须继续走到第 2 步（65535）才是可走体素。
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(1, 0, 0))] = 30000;

            float3 original = new(4.4f, 5f, 4.25f);
            LocalTransform* transforms = stackalloc LocalTransform[1];
            NavAgent* agents = stackalloc NavAgent[1];
            LinearVelocity* velocities = stackalloc LinearVelocity[1];
            LocalToWorld* matrices = stackalloc LocalToWorld[1];
            transforms[0] = Transform(original);
            agents[0] = new NavAgent(1f, 5f);
            velocities[0] = new LinearVelocity(new float3(4f, 0f, 1f));
            matrices[0] = Matrix(
                new float4(1f, 0f, 0f, 0f), new float4(0f, 1f, 0f, 0f),
                new float4(0f, 0f, 1f, 0f), new float4(0f, 0f, 0f, 1f));

            var chunk = new NavProjectionChunk
            {
                TransformsPtr = (long)transforms,
                AgentsPtr = (long)agents,
                VelocitiesPtr = (long)velocities,
                MatricesPtr = (long)matrices,
                Count = 1,
            };

            NavProjectionChunkResult result = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, null, distance, 16, 2f, in chunk);

            float3 expected = new(5.25f, 5f, 4.25f);
            Assert.That(result.Scanned, Is.EqualTo(1));
            Assert.That(result.Penetrating, Is.EqualTo(1));
            Assert.That(result.Projected, Is.EqualTo(1));
            Assert.That(result.Unresolved, Is.EqualTo(0));
            Assert.That(result.CrossedWallPrevented, Is.EqualTo(0));
            Assert.That(transforms[0].Position.x, Is.EqualTo(expected.x).Within(1e-5f));
            Assert.That(transforms[0].Position.y, Is.EqualTo(expected.y).Within(1e-5f));
            Assert.That(transforms[0].Position.z, Is.EqualTo(expected.z).Within(1e-5f));
            Assert.That(velocities[0].Value.x, Is.EqualTo(0f).Within(1e-5f));
            Assert.That(velocities[0].Value.z, Is.EqualTo(1f).Within(1e-5f));
            Assert.That(matrices[0].Value.c3.x, Is.EqualTo(expected.x).Within(1e-5f));
        }

        [Test]
        public void ProcessChunk_MissingOptionalColumns_StillProjectsPosition()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            int3 wallVoxel = new(8, 0, 8);
            SetOccupied(in grid, occupancy, wallVoxel, distance, 0);
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(-1, 0, 0))] = 100;
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(1, 0, 0))] = 255;

            float3 original = new(4.4f, 5f, 4.25f);
            LocalTransform* transforms = stackalloc LocalTransform[1];
            NavAgent* agents = stackalloc NavAgent[1];
            transforms[0] = Transform(original);
            agents[0] = new NavAgent(0f, 5f);

            var chunk = new NavProjectionChunk
            {
                TransformsPtr = (long)transforms,
                AgentsPtr = (long)agents,
                VelocitiesPtr = 0,
                MatricesPtr = 0,
                Count = 1,
            };

            NavProjectionChunkResult result = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, distance, null, 8, 0.5f, in chunk);

            Assert.That(result.Scanned, Is.EqualTo(1));
            Assert.That(result.Penetrating, Is.EqualTo(1));
            Assert.That(result.Projected, Is.EqualTo(1));
            Assert.That(result.Unresolved, Is.EqualTo(0));
            Assert.That(transforms[0].Position.x, Is.EqualTo(4.75f).Within(1e-5f));
            Assert.That(transforms[0].Position.y, Is.EqualTo(5f).Within(1e-5f));
            Assert.That(transforms[0].Position.z, Is.EqualTo(4.25f).Within(1e-5f));
        }

        [Test]
        public void ProcessChunk_BlockedExit_CountsCrossedWallPreventedAndKeepsState()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            int3 wallVoxel = new(8, 0, 8);
            SetOccupied(in grid, occupancy, wallVoxel, distance, 0);
            // exit 指向 +x，但下一个体素也被占据：外推必须被占据体素挡住，不得跨墙。
            SetOccupied(in grid, occupancy, wallVoxel + new int3(1, 0, 0), distance, 50);
            distance[(int)grid.VoxelIndex(wallVoxel + new int3(-1, 0, 0))] = 10;

            float3 original = new(4.4f, 5f, 4.25f);
            LocalTransform* transforms = stackalloc LocalTransform[1];
            NavAgent* agents = stackalloc NavAgent[1];
            LinearVelocity* velocities = stackalloc LinearVelocity[1];
            LocalToWorld* matrices = stackalloc LocalToWorld[1];
            transforms[0] = Transform(original);
            agents[0] = new NavAgent(0f, 5f);
            velocities[0] = new LinearVelocity(new float3(2f, 0f, 1f));
            matrices[0] = Matrix(
                new float4(1f, 0f, 0f, 0f), new float4(0f, 1f, 0f, 0f),
                new float4(0f, 0f, 1f, 0f), new float4(9f, 8f, 7f, 1f));

            var chunk = new NavProjectionChunk
            {
                TransformsPtr = (long)transforms,
                AgentsPtr = (long)agents,
                VelocitiesPtr = (long)velocities,
                MatricesPtr = (long)matrices,
                Count = 1,
            };

            NavProjectionChunkResult result = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, distance, null, 8, 0.5f, in chunk);

            Assert.That(result.Scanned, Is.EqualTo(1));
            Assert.That(result.Penetrating, Is.EqualTo(1));
            Assert.That(result.Projected, Is.EqualTo(0));
            Assert.That(result.Unresolved, Is.EqualTo(1));
            Assert.That(result.CrossedWallPrevented, Is.EqualTo(1));
            Assert.That(transforms[0].Position, Is.EqualTo(original));
            Assert.That(velocities[0].Value, Is.EqualTo(new float3(2f, 0f, 1f)));
            Assert.That(matrices[0].Value.c3, Is.EqualTo(new float4(9f, 8f, 7f, 1f)));
        }

        [Test]
        public void ProcessChunk_MultiChunkMixedOptionalColumnsAggregatesStats()
        {
            NavGrid grid = MakeGrid(16, 16);
            int voxels = (int)grid.VoxelCount;
            byte* occupancy = stackalloc byte[(voxels + 7) / 8];
            byte* distance = stackalloc byte[voxels];
            FillFree(in grid, occupancy, distance);

            // chunk A 的墙：+x 外推成功。
            int3 wallA = new(8, 0, 8);
            SetOccupied(in grid, occupancy, wallA, distance, 0);
            distance[(int)grid.VoxelIndex(wallA + new int3(-1, 0, 0))] = 100;
            distance[(int)grid.VoxelIndex(wallA + new int3(1, 0, 0))] = 255;

            // chunk B 的墙：+x 被占据挡住 → unresolved + crossedWallPrevented。
            int3 wallB = new(12, 0, 12);
            SetOccupied(in grid, occupancy, wallB, distance, 0);
            SetOccupied(in grid, occupancy, wallB + new int3(1, 0, 0), distance, 50);
            distance[(int)grid.VoxelIndex(wallB + new int3(-1, 0, 0))] = 10;

            LocalTransform* transformsA = stackalloc LocalTransform[2];
            NavAgent* agentsA = stackalloc NavAgent[2];
            LinearVelocity* velocitiesA = stackalloc LinearVelocity[2];
            LocalToWorld* matricesA = stackalloc LocalToWorld[2];
            transformsA[0] = Transform(new float3(4.4f, 5f, 4.25f));
            transformsA[1] = Transform(new float3(1.25f, 3f, 1.25f));
            agentsA[0] = new NavAgent(0f, 5f);
            agentsA[1] = new NavAgent(0f, 5f);
            velocitiesA[0] = new LinearVelocity(new float3(3f, 0f, 2f));
            velocitiesA[1] = new LinearVelocity(new float3(5f, 0f, 6f));
            matricesA[0] = Matrix(
                new float4(1f, 0f, 0f, 0f), new float4(0f, 1f, 0f, 0f),
                new float4(0f, 0f, 1f, 0f), new float4(0f, 0f, 0f, 1f));
            matricesA[1] = Matrix(
                new float4(1f, 0f, 0f, 0f), new float4(0f, 1f, 0f, 0f),
                new float4(0f, 0f, 1f, 0f), new float4(1.25f, 3f, 1.25f, 1f));

            var chunkA = new NavProjectionChunk
            {
                TransformsPtr = (long)transformsA,
                AgentsPtr = (long)agentsA,
                VelocitiesPtr = (long)velocitiesA,
                MatricesPtr = (long)matricesA,
                Count = 2,
            };

            LocalTransform* transformsB = stackalloc LocalTransform[2];
            NavAgent* agentsB = stackalloc NavAgent[2];
            transformsB[0] = Transform(new float3(-1f, 0f, 0f));   // 网格外：只计 scanned
            transformsB[1] = Transform(new float3(6.4f, 2f, 6.25f)); // 在 wallB 内
            agentsB[0] = new NavAgent(0f, 5f);
            agentsB[1] = new NavAgent(0f, 5f);

            // 第二个 chunk 可选列缺失（速度 / 世界矩阵指针为 0）。
            var chunkB = new NavProjectionChunk
            {
                TransformsPtr = (long)transformsB,
                AgentsPtr = (long)agentsB,
                VelocitiesPtr = 0,
                MatricesPtr = 0,
                Count = 2,
            };

            NavProjectionChunkResult resultA = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, distance, null, 8, 0.5f, in chunkA);
            NavProjectionChunkResult resultB = NavProjectionChunkProcessor.ProcessChunk(
                in grid, occupancy, distance, null, 8, 0.5f, in chunkB);

            Assert.That(resultA.Scanned, Is.EqualTo(2));
            Assert.That(resultA.Penetrating, Is.EqualTo(1));
            Assert.That(resultA.Projected, Is.EqualTo(1));
            Assert.That(resultA.Unresolved, Is.EqualTo(0));
            Assert.That(resultA.CrossedWallPrevented, Is.EqualTo(0));

            Assert.That(resultB.Scanned, Is.EqualTo(2));
            Assert.That(resultB.Penetrating, Is.EqualTo(1));
            Assert.That(resultB.Projected, Is.EqualTo(0));
            Assert.That(resultB.Unresolved, Is.EqualTo(1));
            Assert.That(resultB.CrossedWallPrevented, Is.EqualTo(1));

            // 归并后的关键统计。
            Assert.That(resultA.Scanned + resultB.Scanned, Is.EqualTo(4));
            Assert.That(resultA.Penetrating + resultB.Penetrating, Is.EqualTo(2));
            Assert.That(resultA.Projected + resultB.Projected, Is.EqualTo(1));
            Assert.That(resultA.Unresolved + resultB.Unresolved, Is.EqualTo(1));
            Assert.That(resultA.CrossedWallPrevented + resultB.CrossedWallPrevented, Is.EqualTo(1));

            // chunk A 投影位与自由位分别写回；互不影响。
            Assert.That(transformsA[0].Position.x, Is.EqualTo(4.75f).Within(1e-5f));
            Assert.That(transformsA[1].Position, Is.EqualTo(new float3(1.25f, 3f, 1.25f)));
            Assert.That(velocitiesA[0].Value.z, Is.EqualTo(2f).Within(1e-5f));
            Assert.That(velocitiesA[1].Value, Is.EqualTo(new float3(5f, 0f, 6f)));
            // chunk B 的网格外与未解决行都保持原位。
            Assert.That(transformsB[0].Position, Is.EqualTo(new float3(-1f, 0f, 0f)));
            Assert.That(transformsB[1].Position, Is.EqualTo(new float3(6.4f, 2f, 6.25f)));
        }
    }
}
