using System;
using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 簇级搜索的世代标记 + 索引堆验证（分层 A* 的「簇间」那一层）。
    ///
    /// 簇级 g / 父指针同样不再整体清零，簇级堆容量收到节点数。若世代推进失效，
    /// 第二次 <see cref="NavHpaPathfinder.FindPath"/> 会沿上一次搜索留下的父指针回溯，
    /// 得到一个与本次起止点无关的簇序列 —— 这里的第二次搜索换了起止点就是为了暴露它。
    /// </summary>
    [TestFixture]
    public unsafe class NavHpaStampedSearchTests
    {
        private const int Tile = 8;

        private static NavBakeInput MakeInput() => new()
        {
            Dimension = CollisionDimension.XY,
            VoxelSize = 1f,
            TileSize = Tile,
            DistanceBits = 8,
            MaxBakeRadius = 4f,
            Connectivity = 8,
        };

        /// <summary>3×1 tile 的 24×8 世界，错位墙逼出跨簇的蛇形路线。</summary>
        private static NavBakeCollider[] MakeColliders() => new[]
        {
            new NavBakeCollider { Collider = Collider.Box2D(new float2(12f, 0.5f), new float3(12f, 0.25f, 0f)), Pose = BodyPose.Identity },
            new NavBakeCollider { Collider = Collider.Box2D(new float2(12f, 0.5f), new float3(12f, 7.75f, 0f)), Pose = BodyPose.Identity },
            new NavBakeCollider { Collider = Collider.Box2D(new float2(0.5f, 4f), new float3(0.25f, 4f, 0f)), Pose = BodyPose.Identity },
            new NavBakeCollider { Collider = Collider.Box2D(new float2(0.5f, 4f), new float3(23.75f, 4f, 0f)), Pose = BodyPose.Identity },
            new NavBakeCollider { Collider = Collider.Box2D(new float2(0.4f, 2.4f), new float3(8f, 5.2f, 0f)), Pose = BodyPose.Identity },
            new NavBakeCollider { Collider = Collider.Box2D(new float2(0.4f, 2.4f), new float3(16f, 2.8f, 0f)), Pose = BodyPose.Identity },
        };

        private struct Fixture : IDisposable
        {
            public NavGrid Grid;
            public TestMemory Blob, VoxelNodes;
            public TestMemory ClusterG, ClusterParent, ClusterStamps, ClusterEpoch;
            public TestMemory ClusterHeapF, ClusterHeapV, ClusterHeapPos, ClusterPath;
            public TestMemory AG, AParent, AStamps, AEpoch, AHeapF, AHeapV, AHeapPos;
            public TestMemory Waypoints, Segment;
            public TestMemory ClusterEdges, EdgePortals;
            public NavBlobHeader Header;

            public void Dispose()
            {
                Blob?.Dispose(); VoxelNodes?.Dispose();
                ClusterG?.Dispose(); ClusterParent?.Dispose(); ClusterStamps?.Dispose();
                ClusterEpoch?.Dispose(); ClusterHeapF?.Dispose(); ClusterHeapV?.Dispose();
                ClusterHeapPos?.Dispose(); ClusterPath?.Dispose();
                AG?.Dispose(); AParent?.Dispose(); AStamps?.Dispose(); AEpoch?.Dispose();
                AHeapF?.Dispose(); AHeapV?.Dispose(); AHeapPos?.Dispose();
                Waypoints?.Dispose(); Segment?.Dispose();
                ClusterEdges?.Dispose(); EdgePortals?.Dispose();
            }
        }

        private static Fixture BuildFixture()
        {
            var input = MakeInput();
            var colliders = MakeColliders();
            fixed (NavBakeCollider* colliderPtr = colliders)
            {
                NavBaker.PlanResult plan = NavBaker.Plan(in input, colliderPtr, colliders.Length, null, 0, 0);

                using var distance = TestMemory.Alloc(plan.DistanceBytes);
                using var occupancy = TestMemory.Alloc(plan.OccupancyBytes);
                using var costs = TestMemory.Alloc(plan.CostBytes);
                using var parent = TestMemory.Alloc(plan.ParentBytes);
                using var region = TestMemory.Alloc(plan.RegionBytes);
                using var lookup = TestMemory.Alloc(plan.NodeLookupBytes);
                using var voxelNodesScratch = TestMemory.Alloc(plan.VoxelNodesBytes);
                using var scratch = TestMemory.Alloc(plan.ClusterCounts.Nodes * 2 * sizeof(int));
                using var nodes = TestMemory.Alloc(plan.ClusterCounts.Nodes * sizeof(NavClusterNode));
                using var portals = TestMemory.Alloc(plan.ClusterCounts.Portals * sizeof(NavPortal));
                using var edges = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(NavClusterEdge));
                using var edgeKeys = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(long));
                using var edgeCounts = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(int));
                using var edgePortals = TestMemory.Alloc((plan.ClusterCounts.Portals / 2 + 1) * sizeof(NavPortal));
                var blob = TestMemory.Alloc(plan.BlobBytes);

                NavBaker.Bake(in plan, in input, colliderPtr, colliders.Length,
                    null, 0, null, 0, null, 0,
                    distance.As<float>(), occupancy.As<byte>(), costs.As<float>(),
                    parent.As<int>(), region.As<int>(), lookup.As<int>(), voxelNodesScratch.As<int>(), scratch.As<int>(),
                    nodes.As<NavClusterNode>(), portals.As<NavPortal>(), edges.As<NavClusterEdge>(),
                    edgeKeys.As<long>(), edgeCounts.As<int>(), edgePortals.As<NavPortal>(),
                    blob.As<byte>());

                var header = NavBlobReader.ReadHeader(blob.As<byte>());
                var grid = NavBlobReader.GridOf(in header);
                long voxelCount = grid.VoxelCount;
                int nodeCount = header.ClusterNodeCount;

                var voxelNodes = TestMemory.Alloc(voxelCount * sizeof(int));
                var vnSrc = (int*)NavBlobReader.Segment(blob.As<byte>(), NavBlobSegment.VoxelNodes);
                for (long i = 0; i < voxelCount; i++) voxelNodes.As<int>()[i] = vnSrc[i];

                // 簇段在 blob 里是 v4 紧凑编码（簇下标 16/32 位），寻路器只吃原生结构：
                // 先展开到测试自己的 buffer，再交给 Context。
                var clusterEdges = TestMemory.Alloc((long)header.ClusterEdgeCount * sizeof(NavClusterEdge) + 8);
                NavBlobReader.ReadClusterEdges(blob.As<byte>(), clusterEdges.As<NavClusterEdge>(),
                    header.ClusterEdgeCount);
                int edgePortalCount = NavBlobReader.EdgePortalCount(in header);
                var expandedEdgePortals = TestMemory.Alloc((long)edgePortalCount * sizeof(NavPortal) + 8);
                NavBlobReader.ReadEdgePortals(blob.As<byte>(), expandedEdgePortals.As<NavPortal>(), edgePortalCount);

                var fixture = new Fixture
                {
                    Grid = grid,
                    Blob = blob,
                    Header = header,
                    VoxelNodes = voxelNodes,
                    ClusterEdges = clusterEdges,
                    EdgePortals = expandedEdgePortals,
                    ClusterG = TestMemory.Alloc(nodeCount * sizeof(float)),
                    ClusterParent = TestMemory.Alloc(nodeCount * sizeof(int)),
                    ClusterStamps = TestMemory.Alloc(nodeCount * sizeof(int)),
                    ClusterEpoch = TestMemory.Alloc(sizeof(int)),
                    // 簇级堆容量 = 节点数（索引堆不再需要 ×8 的余量）。
                    ClusterHeapF = TestMemory.Alloc(nodeCount * sizeof(float)),
                    ClusterHeapV = TestMemory.Alloc(nodeCount * sizeof(int)),
                    ClusterHeapPos = TestMemory.Alloc(nodeCount * sizeof(int)),
                    ClusterPath = TestMemory.Alloc(nodeCount * sizeof(int)),
                    AG = TestMemory.Alloc(voxelCount * sizeof(float)),
                    AParent = TestMemory.Alloc(voxelCount * sizeof(int)),
                    AStamps = TestMemory.Alloc(voxelCount * sizeof(int)),
                    AEpoch = TestMemory.Alloc(sizeof(int)),
                    AHeapF = TestMemory.Alloc(voxelCount * sizeof(float)),
                    AHeapV = TestMemory.Alloc(voxelCount * sizeof(int)),
                    AHeapPos = TestMemory.Alloc(voxelCount * sizeof(int)),
                    Waypoints = TestMemory.Alloc(voxelCount * sizeof(int3)),
                    Segment = TestMemory.Alloc(voxelCount * sizeof(int3)),
                };

                // 标记表 / 位置表：裸 AllocHGlobal 不清零就是脏数据。
                for (int i = 0; i < nodeCount; i++)
                {
                    fixture.ClusterStamps.As<int>()[i] = 0;
                    fixture.ClusterHeapPos.As<int>()[i] = 0;
                    fixture.ClusterG.As<float>()[i] = float.MaxValue;
                    fixture.ClusterParent.As<int>()[i] = -1;
                }
                fixture.ClusterEpoch.As<int>()[0] = 0;
                for (long i = 0; i < voxelCount; i++)
                {
                    fixture.AStamps.As<int>()[i] = 0;
                    fixture.AHeapPos.As<int>()[i] = 0;
                }
                fixture.AEpoch.As<int>()[0] = 0;

                return fixture;
            }
        }

        private static NavHpaPathfinder.Context MakeContext(in Fixture f)
        {
            byte* blob = f.Blob.As<byte>();
            int nodeCount = f.Header.ClusterNodeCount;
            return new NavHpaPathfinder.Context
            {
                Grid = f.Grid,
                Connectivity = 8,
                Occupancy = NavBlobReader.Segment(blob, NavBlobSegment.Occupancy),
                DistanceLevels = NavBlobReader.Segment(blob, NavBlobSegment.Distance),
                Costs = NavBlobReader.Segment(blob, NavBlobSegment.Cost),
                RequiredLevel = 0,
                Nodes = (NavClusterNode*)NavBlobReader.Segment(blob, NavBlobSegment.ClusterNodes),
                NodeCount = nodeCount,
                Edges = f.ClusterEdges.As<NavClusterEdge>(),
                EdgeCount = f.Header.ClusterEdgeCount,
                EdgePortals = f.EdgePortals.As<NavPortal>(),
                VoxelNodes = f.VoxelNodes.As<int>(),
                ClusterG = f.ClusterG.As<float>(),
                ClusterParent = f.ClusterParent.As<int>(),
                ClusterVisitedStamps = f.ClusterStamps.As<int>(),
                ClusterEpoch = f.ClusterEpoch.As<int>(),
                ClusterHeapF = f.ClusterHeapF.As<float>(),
                ClusterHeapV = f.ClusterHeapV.As<int>(),
                ClusterHeapPositions = f.ClusterHeapPos.As<int>(),
                ClusterHeapCapacity = nodeCount,
                ClusterPath = f.ClusterPath.As<int>(),
                ClusterPathCapacity = nodeCount,
                AStar = new NavAStar.Context
                {
                    Grid = f.Grid,
                    Connectivity = 8,
                    Occupancy = NavBlobReader.Segment(blob, NavBlobSegment.Occupancy),
                    DistanceLevels = NavBlobReader.Segment(blob, NavBlobSegment.Distance),
                    Costs = NavBlobReader.Segment(blob, NavBlobSegment.Cost),
                    G = f.AG.As<float>(),
                    Parent = f.AParent.As<int>(),
                    VisitedStamps = f.AStamps.As<int>(),
                    Epoch = f.AEpoch.As<int>(),
                    VoxelNodes = f.VoxelNodes.As<int>(),
                    HeapF = f.AHeapF.As<float>(),
                    HeapVoxels = f.AHeapV.As<int>(),
                    HeapPositions = f.AHeapPos.As<int>(),
                    HeapCapacity = (int)f.Grid.VoxelCount,
                    HeapCount = 0,
                    RequiredLevel = 0,
                    RestrictNode = -1,
                },
                SegmentWaypoints = f.Segment.As<int3>(),
                SegmentCapacity = (int)f.Grid.VoxelCount,
            };
        }

        [Test]
        public void TwoSearches_OnSameClusterBuffers_AreIndependent()
        {
            using var f = BuildFixture();
            var ctx = MakeContext(f);

            var startA = f.Grid.WorldToVoxelOnGrid(new float3(2f, 4f, 0f));
            var goalA = f.Grid.WorldToVoxelOnGrid(new float3(21f, 4f, 0f));
            int countA = NavHpaPathfinder.FindPath(ref ctx, startA, goalA,
                f.Waypoints.As<int3>(), (int)f.Grid.VoxelCount);
            Assert.That(countA, Is.GreaterThan(1), "第一次分层寻路必须成功");
            Assert.That(ctx.LastStatus, Is.EqualTo(NavHpaPathfinder.PathStatus.Success));
            Assert.That(f.Waypoints.As<int3>()[0], Is.EqualTo(startA));
            Assert.That(f.Waypoints.As<int3>()[countA - 1], Is.EqualTo(goalA));

            // 沿用同一份簇级缓冲换一对起止点：簇级 g / 父指针的世代若不推进，
            // 这里会回溯出上一次的簇序列（或直接 -1）。
            var startB = f.Grid.WorldToVoxelOnGrid(new float3(3f, 2f, 0f));
            var goalB = f.Grid.WorldToVoxelOnGrid(new float3(21f, 6f, 0f));
            int countB = NavHpaPathfinder.FindPath(ref ctx, startB, goalB,
                f.Waypoints.As<int3>(), (int)f.Grid.VoxelCount);
            Assert.That(countB, Is.GreaterThan(1), "第二次分层寻路不得受第一次残留状态影响");
            Assert.That(f.Waypoints.As<int3>()[0], Is.EqualTo(startB));
            Assert.That(f.Waypoints.As<int3>()[countB - 1], Is.EqualTo(goalB));

            // 再来一次与第一次起点相同的搜索：结果应与第一次一致（世代推进是确定性的）。
            Assert.That(NavHpaPathfinder.FindPath(ref ctx, startA, goalA,
                f.Waypoints.As<int3>(), (int)f.Grid.VoxelCount), Is.EqualTo(countA));
        }
    }
}
