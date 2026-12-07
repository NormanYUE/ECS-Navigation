using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 簇段紧凑编码（v4）的位宽回退与旧格式兼容。
    ///
    /// 覆盖 <see cref="NavBlobWriter.ClusterIndexBits"/> 的两条路径：
    /// · 簇数 ≤ 65535 → 16 位（门户 10 B / 边 16 B），见 <see cref="NavBakerTests"/> 的烘焙回环；
    /// · 簇数 > 65535 → 32 位（门户 12 B / 边 20 B），也就是 v3 的老布局 —— 顺手在这里验证
    ///   v3 旧文件仍然可加载（版本号降回 3 后展开结果必须逐字段不变）。
    /// </summary>
    [TestFixture]
    public unsafe class NavBlobCompactTests
    {
        private const int WideNodeCount = ushort.MaxValue + 1;
        private const int FarCluster = WideNodeCount - 1;

        private static NavBakeInput MakeInput() => new()
        {
            Dimension = CollisionDimension.XY,
            VoxelSize = 1f,
            TileSize = 2,
            DistanceBits = 8,
            MaxBakeRadius = 1f,
            Connectivity = 4,
        };

        [Test]
        public void WideClusterSet_Uses32BitLayout_AndLoadsAsV3()
        {
            var input = MakeInput();
            var grid = new NavGrid
            {
                Origin = float3.zero,
                VoxelSize = 1f,
                Dimensions = new int3(2, 1, 1),
                TileSize = 2,
            };
            long voxelCount = grid.VoxelCount;

            using var distance = TestMemory.Alloc(voxelCount * sizeof(float));
            using var occupancy = TestMemory.Alloc(1);
            using var costs = TestMemory.Alloc(voxelCount * sizeof(float));
            using var regionIds = TestMemory.Alloc(voxelCount * sizeof(int));
            using var voxelNodes = TestMemory.Alloc(voxelCount * sizeof(int));
            using var nodes = TestMemory.Alloc((long)WideNodeCount * sizeof(NavClusterNode));
            using var portals = TestMemory.Alloc(2 * sizeof(NavPortal));
            using var edges = TestMemory.Alloc(sizeof(NavClusterEdge));
            using var edgePortals = TestMemory.Alloc(sizeof(NavPortal));

            for (long i = 0; i < voxelCount; i++)
            {
                distance.As<float>()[i] = 1f;
                costs.As<float>()[i] = 1f;
                regionIds.As<int>()[i] = 1;
            }
            occupancy.As<byte>()[0] = 0;
            voxelNodes.As<int>()[0] = 0;
            voxelNodes.As<int>()[1] = FarCluster;

            var n = nodes.As<NavClusterNode>();
            for (int i = 0; i < WideNodeCount; i++)
            {
                n[i].TileIndex = -1;
                n[i].RegionId = -1;
            }
            n[0] = new NavClusterNode { TileIndex = 0, RegionId = 3, PortalStart = 0, PortalCount = 1 };
            n[FarCluster] = new NavClusterNode { TileIndex = 1, RegionId = 4, PortalStart = 1, PortalCount = 1 };

            // 远端簇下标 65535：16 位装不下，必须走 32 位布局。
            portals.As<NavPortal>()[0] = new NavPortal { VoxelA = 0, VoxelB = 1, OtherCluster = FarCluster };
            portals.As<NavPortal>()[1] = new NavPortal { VoxelA = 1, VoxelB = 0, OtherCluster = 0 };
            edges.As<NavClusterEdge>()[0] = new NavClusterEdge
            {
                ClusterA = 0,
                ClusterB = FarCluster,
                Weight = 1f,
                PortalStart = 0,
                PortalCount = 1,
            };
            edgePortals.As<NavPortal>()[0] = new NavPortal { VoxelA = 0, VoxelB = 1, OtherCluster = FarCluster };

            var bounds = new Aabb(grid.Origin, grid.Origin + (float3)grid.Dimensions * grid.VoxelSize);
            long blobBytes = NavBlobWriter.ComputeSizes(voxelCount, input.DistanceBits,
                WideNodeCount, 2, 1, 0).Total;
            using var blob = TestMemory.Alloc(blobBytes);
            byte* b = blob.As<byte>();

            long written = NavBlobWriter.Write(in grid, in input, in bounds,
                distance.As<float>(), occupancy.As<byte>(), costs.As<float>(),
                regionIds.As<int>(), voxelNodes.As<int>(), 1,
                nodes.As<NavClusterNode>(), WideNodeCount,
                portals.As<NavPortal>(), 2,
                edges.As<NavClusterEdge>(), 1,
                edgePortals.As<NavPortal>(), null, 0, b);

            Assert.That(written, Is.EqualTo(blobBytes));
            var header = NavBlobReader.ReadHeader(b);
            Assert.That(NavBlobReader.Validate(b, CollisionDimension.XY), Is.EqualTo(NavBlobReader.Status.Ok));
            Assert.That(header.ClusterIndexBits, Is.EqualTo(32), "簇数越过 65535 必须回退 32 位");
            Assert.That(NavBlobReader.ResolveClusterIndexBits(in header), Is.EqualTo(32));

            // 32 位布局 = 旧 v3 的原生布局。
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.ClusterPortals),
                Is.EqualTo(2L * sizeof(NavPortal)));
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.ClusterEdges),
                Is.EqualTo((long)sizeof(NavClusterEdge)));
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.EdgePortals),
                Is.EqualTo((long)sizeof(NavPortal)));

            CheckExpanded(b, header.ClusterNodeCount, edgeCount: 1, edgePortalCount: 1);

            // 版本号降回 3：模拟旧烘焙产物。位宽只能由版本推出（旧头部没有该字段）。
            var v3 = NavBlobReader.ReadHeader(b);
            v3.Version = 3;
            *(NavBlobHeader*)b = v3;
            var v3Header = NavBlobReader.ReadHeader(b);
            Assert.That(NavBlobReader.Validate(b, CollisionDimension.XY),
                Is.EqualTo(NavBlobReader.Status.Ok), "v3 旧文件仍须可加载");
            Assert.That(NavBlobReader.ResolveClusterIndexBits(in v3Header), Is.EqualTo(32));
            CheckExpanded(b, v3Header.ClusterNodeCount, edgeCount: 1, edgePortalCount: 1);

            // 越界的旧版本必须拒绝。
            var tooOld = NavBlobReader.ReadHeader(b);
            tooOld.Version = NavBlobHeader.MinSupportedVersion - 1;
            *(NavBlobHeader*)b = tooOld;
            Assert.That(NavBlobReader.Validate(b, CollisionDimension.XY),
                Is.EqualTo(NavBlobReader.Status.BadVersion));
        }

        /// <summary>展开簇段并与写入值逐字段对拍。</summary>
        private static void CheckExpanded(byte* b, int nodeCount, int edgeCount, int edgePortalCount)
        {
            using var expandedPortals = TestMemory.Alloc(2 * sizeof(NavPortal));
            using var expandedEdges = TestMemory.Alloc(edgeCount * sizeof(NavClusterEdge));
            using var expandedEdgePortals = TestMemory.Alloc(edgePortalCount * sizeof(NavPortal));
            using var expandedNodes = TestMemory.Alloc((long)nodeCount * sizeof(NavClusterNode));

            var source = (NavClusterNode*)NavBlobReader.Segment(b, NavBlobSegment.ClusterNodes);
            for (int i = 0; i < nodeCount; i++) expandedNodes.As<NavClusterNode>()[i] = source[i];

            NavBlobReader.ReadClusterPortals(b, expandedPortals.As<NavPortal>(), 2);
            NavBlobReader.ReadClusterEdges(b, expandedEdges.As<NavClusterEdge>(), edgeCount);
            NavBlobReader.ReadEdgePortals(b, expandedEdgePortals.As<NavPortal>(), edgePortalCount);

            Assert.That(expandedPortals.As<NavPortal>()[0].OtherCluster, Is.EqualTo(FarCluster));
            Assert.That(expandedPortals.As<NavPortal>()[1].OtherCluster, Is.EqualTo(0));
            Assert.That(expandedPortals.As<NavPortal>()[0].VoxelA, Is.EqualTo(0));
            Assert.That(expandedPortals.As<NavPortal>()[0].VoxelB, Is.EqualTo(1));

            var edge = expandedEdges.As<NavClusterEdge>()[0];
            Assert.That(edge.ClusterA, Is.EqualTo(0));
            Assert.That(edge.ClusterB, Is.EqualTo(FarCluster));
            Assert.That(edge.Weight, Is.EqualTo(1f));
            Assert.That(edge.PortalStart, Is.EqualTo(0));
            Assert.That(edge.PortalCount, Is.EqualTo(1));

            var ep = expandedEdgePortals.As<NavPortal>()[0];
            Assert.That(ep.VoxelA, Is.EqualTo(0));
            Assert.That(ep.VoxelB, Is.EqualTo(1));
            Assert.That(ep.OtherCluster, Is.EqualTo(FarCluster));

            var n = expandedNodes.As<NavClusterNode>();
            Assert.That(n[0].TileIndex, Is.EqualTo(0));
            Assert.That(n[0].RegionId, Is.EqualTo(3));
            Assert.That(n[FarCluster].TileIndex, Is.EqualTo(1));
            Assert.That(n[FarCluster].RegionId, Is.EqualTo(4));
            Assert.That(n[FarCluster].PortalStart, Is.EqualTo(1));
        }
    }
}
