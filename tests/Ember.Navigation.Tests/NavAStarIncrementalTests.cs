using System;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 寻路增量优化（P9）：世代标记重置 + 索引堆。
    ///
    /// 这批用例专门走「提供世代标记表与堆内位置表」的新路径：老的 <see cref="NavAStarTests"/>
    /// 不提供这两张表，走的是整体清零 + 惰性删除的兼容路径，两条路都得成立。
    /// </summary>
    [TestFixture]
    public unsafe class NavAStarIncrementalTests
    {
        private const int W = 24;
        private const int H = 24;

        private struct Fx : IDisposable
        {
            public NavGrid Grid;
            public TestMemory Occ, Levels, Costs, G, Parent, Stamps, Epoch, HeapF, HeapV, HeapPos;
            public int Voxels;

            public void Dispose()
            {
                Occ?.Dispose(); Levels?.Dispose(); Costs?.Dispose(); G?.Dispose();
                Parent?.Dispose(); Stamps?.Dispose(); Epoch?.Dispose();
                HeapF?.Dispose(); HeapV?.Dispose(); HeapPos?.Dispose();
            }
        }

        /// <summary>
        /// 双斜墙 + 逐格变化的代价层：走廊被折成蛇形，代价起伏又让同一格反复被松弛，
        /// 两种机制（世代重置、decrease-key）都会被真正用到。
        /// </summary>
        private static Fx Setup()
        {
            var grid = new NavGrid
            {
                Origin = float3.zero,
                VoxelSize = 1f,
                Dimensions = new int3(W, H, 1),
                TileSize = W,
            };
            long vc = grid.VoxelCount;
            int voxels = (int)vc;

            var fx = new Fx
            {
                Grid = grid,
                Voxels = voxels,
                Occ = TestMemory.Alloc((vc + 7) / 8),
                Levels = TestMemory.Alloc(vc),
                Costs = TestMemory.Alloc(vc),
                G = TestMemory.Alloc(vc * sizeof(float)),
                Parent = TestMemory.Alloc(vc * sizeof(int)),
                // 标记表 / 位置表必须显式清零：TestMemory 是裸 AllocHGlobal，不清零就是脏数据。
                Stamps = TestMemory.Alloc(vc * sizeof(int)),
                Epoch = TestMemory.Alloc(sizeof(int)),
                // 堆数组按体素数预留（不再是 ×8）—— 这正是索引堆带来的容量下调。
                HeapF = TestMemory.Alloc(vc * sizeof(float)),
                HeapV = TestMemory.Alloc(vc * sizeof(int)),
                HeapPos = TestMemory.Alloc(vc * sizeof(int)),
            };

            for (long i = 0; i < (vc + 7) / 8; i++) fx.Occ.As<byte>()[i] = 0;
            for (long i = 0; i < vc; i++)
            {
                fx.Levels.As<byte>()[i] = 255;
                fx.Costs.As<byte>()[i] = 85;
                fx.Stamps.As<int>()[i] = 0;
                fx.G.As<float>()[i] = float.MaxValue;
                fx.Parent.As<int>()[i] = -1;
            }
            fx.Epoch.As<int>()[0] = 0;
            for (int i = 0; i < voxels; i++) fx.HeapPos.As<int>()[i] = 0;

            // 竖墙 x=8：只在最上一行留口。
            for (int y = 0; y < H - 1; y++) Block(ref fx, new int3(8, y, 0));
            // 竖墙 x=16：只在最下一行留口 —— 两堵墙的开口方向相反，路径必须先上后下。
            for (int y = 1; y < H; y++) Block(ref fx, new int3(16, y, 0));

            // 代价起伏：同一格会被多条路径反复松弛，decrease-key 与世代判定都靠它被压到。
            for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
            {
                int index = (int)fx.Grid.VoxelIndex(new int3(x, y, 0));
                fx.Costs.As<byte>()[index] = (byte)(85 + (x * 7 + y * 13) % 120);
            }

            return fx;
        }

        private static void Block(ref Fx fx, int3 voxel)
        {
            long index = fx.Grid.VoxelIndex(voxel);
            fx.Occ.As<byte>()[index >> 3] |= (byte)(1u << (int)(index & 7));
        }

        /// <summary>提供世代标记与位置表的新路径。</summary>
        private static NavAStar.Context Ctx(in Fx fx, int3 goal, bool incremental)
        {
            return new NavAStar.Context
            {
                Grid = fx.Grid,
                Connectivity = 8,
                Occupancy = fx.Occ.As<byte>(),
                DistanceLevels = fx.Levels.As<byte>(),
                Costs = fx.Costs.As<byte>(),
                G = fx.G.As<float>(),
                Parent = fx.Parent.As<int>(),
                VisitedStamps = incremental ? fx.Stamps.As<int>() : null,
                Epoch = incremental ? fx.Epoch.As<int>() : null,
                VoxelNodes = null,
                HeapF = fx.HeapF.As<float>(),
                HeapVoxels = fx.HeapV.As<int>(),
                HeapPositions = incremental ? fx.HeapPos.As<int>() : null,
                HeapCapacity = incremental ? fx.Voxels : fx.Voxels * 8,
                HeapCount = 0,
                RequiredLevel = 0,
                Goal = goal,
                RestrictNode = -1,
            };
        }

        private static int3 Start => new(2, 2, 0);
        private static int3 Goal => new(W - 3, H - 3, 0);

        /// <summary>跑一次搜索并取出路径；返回航点数，失败为 -1。</summary>
        private static int Search(ref NavAStar.Context ctx, int3 start, int3 goal,
            int3* waypoints, int capacity)
        {
            NavAStar.Reset(ref ctx, ctx.Grid.VoxelCount);
            if (!NavAStar.Begin(ref ctx, start)) return -1;
            if (!NavAStar.RunToCompletion(ref ctx)) return -1;
            return NavAStar.ExtractPath(ref ctx, start, goal, waypoints, capacity);
        }

        private static float PathCost(in NavGrid grid, byte* costs, int3* waypoints, int count)
        {
            float total = 0f;
            for (int i = 1; i < count; i++)
            {
                float3 a = grid.VoxelToWorld(waypoints[i - 1]);
                float3 b = grid.VoxelToWorld(waypoints[i]);
                int index = (int)grid.VoxelIndex(waypoints[i]);
                total += math.length(b - a) * (costs[index] / 85f);
            }
            return total;
        }

        /// <summary>每一步都是 26 邻域内的一格，且落点可走 —— 证明父指针链没有被残留值污染。</summary>
        private static void AssertContiguousWalkablePath(in Fx fx, int3* waypoints, int count)
        {
            Assert.That(count, Is.GreaterThan(1));
            for (int i = 0; i < count; i++)
            {
                int3 v = waypoints[i];
                int index = (int)fx.Grid.VoxelIndex(v);
                Assert.That((fx.Occ.As<byte>()[index >> 3] & (byte)(1u << (index & 7))), Is.Zero,
                    $"航点 {i} = {v} 不可走");
                if (i == 0) continue;
                int3 delta = math.abs(v - waypoints[i - 1]);
                Assert.That(math.max(math.max(delta.x, delta.y), delta.z),
                    Is.LessThanOrEqualTo(1), $"航点 {i - 1} → {i} 不相邻");
            }
        }

        [Test]
        public void SameStartGoal_Twice_OnSameBuffers_ReturnsIdenticalPath()
        {
            using var fx = Setup();
            using var first = TestMemory.Alloc(fx.Voxels * sizeof(int3));
            using var second = TestMemory.Alloc(fx.Voxels * sizeof(int3));

            var ctx = Ctx(fx, Goal, incremental: true);
            int countA = Search(ref ctx, Start, Goal, first.As<int3>(), fx.Voxels);
            int countB = Search(ref ctx, Start, Goal, second.As<int3>(), fx.Voxels);

            Assert.That(countA, Is.GreaterThan(1), "第一次搜索必须成功");
            Assert.That(countB, Is.EqualTo(countA), "第二次搜索不受第一次残留状态影响");
            for (int i = 0; i < countA; i++)
                Assert.That(second.As<int3>()[i], Is.EqualTo(first.As<int3>()[i]), $"航点 {i} 不一致");

            AssertContiguousWalkablePath(fx, second.As<int3>(), countB);
        }

        [Test]
        public void DifferentGoal_AfterPreviousSearch_IgnoresPreviousEpoch()
        {
            using var fx = Setup();
            using var waypoints = TestMemory.Alloc(fx.Voxels * sizeof(int3));

            var ctx = Ctx(fx, Goal, incremental: true);
            Assert.That(Search(ref ctx, Start, Goal, waypoints.As<int3>(), fx.Voxels),
                Is.GreaterThan(1), "第一次搜索必须成功");

            // 换成另一对起止点：上一次搜索写下的 g / 父指针还完整留在缓冲里，
            // 世代号必须让它们全部失效，否则会读到上一次的父指针链。
            var start2 = new int3(W - 3, 2, 0);
            var goal2 = new int3(2, H - 3, 0);
            ctx.Goal = goal2;
            int count = Search(ref ctx, start2, goal2, waypoints.As<int3>(), fx.Voxels);

            Assert.That(count, Is.GreaterThan(1), "第二次搜索必须成功");
            Assert.That(waypoints.As<int3>()[0], Is.EqualTo(start2));
            Assert.That(waypoints.As<int3>()[count - 1], Is.EqualTo(goal2));
            AssertContiguousWalkablePath(fx, waypoints.As<int3>(), count);
        }

        [Test]
        public void TightHeapCapacity_MatchesLazyHeapCost()
        {
            using var fx = Setup();
            using var incrementalWaypoints = TestMemory.Alloc(fx.Voxels * sizeof(int3));
            using var lazyWaypoints = TestMemory.Alloc(fx.Voxels * sizeof(int3));

            // 索引堆：容量 = 体素数（每格至多一份）。若 decrease-key 失效导致重复入堆，
            // 这里的堆会满、松弛被丢弃，路径代价就会劣于惰性删除的基准。
            var incremental = Ctx(fx, Goal, incremental: true);
            int incrementalCount = Search(ref incremental, Start, Goal,
                incrementalWaypoints.As<int3>(), fx.Voxels);
            Assert.That(incrementalCount, Is.GreaterThan(1), "紧凑容量下搜索必须成功");

            // 基准：惰性删除（容量 8×、无位置表），同一份代价层。
            var lazy = Ctx(fx, Goal, incremental: false);
            int lazyCount = Search(ref lazy, Start, Goal, lazyWaypoints.As<int3>(), fx.Voxels);
            Assert.That(lazyCount, Is.GreaterThan(1));

            float incrementalCost = PathCost(fx.Grid, fx.Costs.As<byte>(),
                incrementalWaypoints.As<int3>(), incrementalCount);
            float lazyCost = PathCost(fx.Grid, fx.Costs.As<byte>(),
                lazyWaypoints.As<int3>(), lazyCount);

            Assert.That(incrementalCost, Is.EqualTo(lazyCost).Within(1e-3f),
                "容量收到体素数后仍须给出与惰性删除相同的最优代价 —— 没有松弛被堆满吞掉");
            AssertContiguousWalkablePath(fx, incrementalWaypoints.As<int3>(), incrementalCount);
        }
    }
}
