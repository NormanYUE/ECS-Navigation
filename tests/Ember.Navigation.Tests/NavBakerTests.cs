using System;
using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// NavBaker 端到端 + blob 回环：小世界烘焙 → 校验头部 → 段内容对拍。
    /// </summary>
    [TestFixture]
    public unsafe class NavBakerTests
    {
        private static NavBakeInput MakeInput() => new()
        {
            Dimension = CollisionDimension.XY,
            VoxelSize = 0.5f,
            TileSize = 8,
            DistanceBits = 8,
            MaxBakeRadius = 4f,
            Connectivity = 8,
        };

        private static NavBakeCollider[] MakeRoomColliders()
        {
            // 12×12 米房间，中央一堵 2 米墙把房间分成左右两半，底部留门。
            return new[]
            {
                new NavBakeCollider
                {
                    Collider = Collider.Box2D(new float2(6f, 0.5f), new float3(6f, 0.25f, 0f)),
                    Pose = BodyPose.Identity,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Box2D(new float2(6f, 0.5f), new float3(6f, 11.75f, 0f)),
                    Pose = BodyPose.Identity,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Box2D(new float2(0.5f, 6f), new float3(0.25f, 6f, 0f)),
                    Pose = BodyPose.Identity,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Box2D(new float2(0.5f, 6f), new float3(11.75f, 6f, 0f)),
                    Pose = BodyPose.Identity,
                },
                // 中央隔墙：y ∈ [4,8]，x = 6，底部 y<4 留门。
                new NavBakeCollider
                {
                    Collider = Collider.Box2D(new float2(0.25f, 2f), new float3(6f, 6f, 0f)),
                    Pose = BodyPose.Identity,
                },
            };
        }

        private static long Bake(in NavBakeInput input, NavBakeCollider[] colliders, out TestMemory blob, out NavBaker.PlanResult plan)
        {
            fixed (NavBakeCollider* colliderPtr = colliders)
            {
                plan = NavBaker.Plan(in input, colliderPtr, colliders.Length, null, 0, 0);

                using var distance = TestMemory.Alloc(plan.DistanceBytes);
                using var occupancy = TestMemory.Alloc(plan.OccupancyBytes);
                using var costs = TestMemory.Alloc(plan.CostBytes);
                using var parent = TestMemory.Alloc(plan.ParentBytes);
                using var region = TestMemory.Alloc(plan.RegionBytes);
                using var lookup = TestMemory.Alloc(plan.NodeLookupBytes); // tile 前缀工作区
                using var voxelNodes = TestMemory.Alloc(plan.VoxelNodesBytes);
                using var scratch = TestMemory.Alloc(plan.ClusterCounts.Nodes * 2 * sizeof(int));
                using var nodes = TestMemory.Alloc(plan.ClusterCounts.Nodes * sizeof(NavClusterNode));
                using var portals = TestMemory.Alloc(plan.ClusterCounts.Portals * sizeof(NavPortal));
                using var edges = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(NavClusterEdge));
                using var edgeKeys = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(long));
                using var edgeCounts = TestMemory.Alloc(plan.ClusterCounts.EdgesBound * sizeof(int));
                using var edgePortals = TestMemory.Alloc((plan.ClusterCounts.Portals / 2 + 1) * sizeof(NavPortal));
                blob = TestMemory.Alloc(plan.BlobBytes);

                return NavBaker.Bake(in plan, in input, colliderPtr, colliders.Length,
                    null, 0, null, 0, null, 0,
                    distance.As<float>(), occupancy.As<byte>(), costs.As<float>(),
                    parent.As<int>(), region.As<int>(), lookup.As<int>(), voxelNodes.As<int>(), scratch.As<int>(),
                    nodes.As<NavClusterNode>(), portals.As<NavPortal>(), edges.As<NavClusterEdge>(),
                    edgeKeys.As<long>(), edgeCounts.As<int>(), edgePortals.As<NavPortal>(),
                    blob.As<byte>());
            }
        }

        [Test]
        public void Bake_RoomWithGappedWall_IsSingleRegion()
        {
            var input = MakeInput();
            long bytes = Bake(in input, MakeRoomColliders(), out var blob, out var plan);

            Assert.That(bytes, Is.GreaterThan(0));
            Assert.That(bytes, Is.LessThanOrEqualTo(plan.BlobBytes));

            var status = NavBlobReader.Validate(blob.As<byte>(), CollisionDimension.XY);
            Assert.That(status, Is.EqualTo(NavBlobReader.Status.Ok));

            // 隔墙只到 y=4，底部留门 → 门内外：房外圈与房内各一个区域。
            var header = NavBlobReader.ReadHeader(blob.As<byte>());
            Assert.That(header.RegionCount, Is.EqualTo(2), "outside ring + connected interior");
            blob.Dispose();
        }

        [Test]
        public void Bake_RoomWithSealedWall_IsTwoRegions()
        {
            var input = MakeInput();
            var colliders = MakeRoomColliders();
            // 整高隔墙 y ∈ [0.5, 11.25] 与原墙合并，彻底封死左右。
            Array.Resize(ref colliders, colliders.Length + 1);
            colliders[^1] = new NavBakeCollider
            {
                Collider = Collider.Box2D(new float2(0.25f, 5.375f), new float3(6f, 5.875f, 0f)),
                Pose = BodyPose.Identity,
            };

            Bake(in input, colliders, out var blob, out _);
            var header = NavBlobReader.ReadHeader(blob.As<byte>());
            Assert.That(header.RegionCount, Is.EqualTo(3), "sealed wall: outside + two interior halves");
            blob.Dispose();
        }

        [Test]
        public void Blob_RoundTrip_SegmentsIntact()
        {
            var input = MakeInput();
            Bake(in input, MakeRoomColliders(), out var blob, out var plan);

            var header = NavBlobReader.ReadHeader(blob.As<byte>());
            var grid = NavBlobReader.GridOf(in header);

            Assert.That(grid.Dimensions, Is.EqualTo(header.Dimensions));
            Assert.That(header.VoxelSize, Is.EqualTo(0.5f));

            // Occupancy 段：重建距离场对拍占据位。
            byte* occSegment = NavBlobReader.Segment(blob.As<byte>(), NavBlobSegment.Occupancy);
            long voxelCount = grid.VoxelCount;
            using var distance = TestMemory.Alloc(voxelCount * sizeof(float));
            using var occupancy = TestMemory.Alloc(plan.OccupancyBytes);

            fixed (NavBakeCollider* colliderPtr = MakeRoomColliders())
            {
                var colliders = MakeRoomColliders();
                fixed (NavBakeCollider* cp = colliders)
                {
                    NavVoxelizer.BakeDistanceField(in input, in grid, cp, colliders.Length,
                        null, 0, distance.As<float>(), occupancy.As<byte>());
                }
            }

            for (long i = 0; i < plan.OccupancyBytes; i++)
            {
                Assert.That(occSegment[i], Is.EqualTo(occupancy.As<byte>()[i]),
                    $"occupancy byte {i} mismatch between blob and re-baked reference");
            }

            // Distance 段量化对拍。
            byte* distSegment = NavBlobReader.Segment(blob.As<byte>(), NavBlobSegment.Distance);
            for (long i = 0; i < voxelCount; i++)
            {
                byte expected = NavBlobWriter.Quantize8(distance.As<float>()[i], input.MaxBakeRadius);
                Assert.That(distSegment[i], Is.EqualTo(expected), $"voxel {i} quantized distance mismatch");
            }

            blob.Dispose();
        }

        [Test]
        public void Blob_ClusterSegments_CompactEncoding_RoundTrips()
        {
            var input = MakeInput();
            Bake(in input, MakeRoomColliders(), out var blob, out _);
            byte* b = blob.As<byte>();

            var header = NavBlobReader.ReadHeader(b);
            var grid = NavBlobReader.GridOf(in header);
            int bits = NavBlobReader.ResolveClusterIndexBits(in header);
            int nodeCount = header.ClusterNodeCount;
            int portalCount = header.PortalCount;
            int edgeCount = header.ClusterEdgeCount;
            int edgePortalCount = NavBlobReader.EdgePortalCount(in header);

            Assert.That(header.Version, Is.EqualTo(NavBlobHeader.CurrentVersion));
            Assert.That(bits, Is.EqualTo(16), "小世界的簇下标必须按 16 位落盘");
            Assert.That(header.ClusterIndexBits, Is.EqualTo(NavBlobWriter.ClusterIndexBits(nodeCount)));
            Assert.That(NavBlobWriter.ClusterIndexBits(ushort.MaxValue), Is.EqualTo(16));
            Assert.That(NavBlobWriter.ClusterIndexBits(ushort.MaxValue + 1), Is.EqualTo(32));

            // 段字节数：紧凑编码真的生效（门户 12 → 10 B、边 20 → 16 B），节点表不缩。
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.ClusterPortals),
                Is.EqualTo((long)portalCount * 10));
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.ClusterEdges),
                Is.EqualTo((long)edgeCount * 16));
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.EdgePortals),
                Is.EqualTo((long)edgePortalCount * 10));
            Assert.That(NavBlobReader.SegmentLength(b, NavBlobSegment.ClusterNodes),
                Is.EqualTo((long)nodeCount * sizeof(NavClusterNode)));

            // 展开段（节点表仍为原生布局，直接拷）。
            using var expandedNodes = TestMemory.Alloc((long)nodeCount * sizeof(NavClusterNode) + 8);
            using var expandedPortals = TestMemory.Alloc((long)portalCount * sizeof(NavPortal) + 8);
            using var expandedEdges = TestMemory.Alloc((long)edgeCount * sizeof(NavClusterEdge) + 8);
            using var expandedEdgePortals = TestMemory.Alloc((long)edgePortalCount * sizeof(NavPortal) + 8);

            var nodeSrc = (NavClusterNode*)NavBlobReader.Segment(b, NavBlobSegment.ClusterNodes);
            for (int i = 0; i < nodeCount; i++) expandedNodes.As<NavClusterNode>()[i] = nodeSrc[i];
            NavBlobReader.ReadClusterPortals(b, expandedPortals.As<NavPortal>(), portalCount);
            NavBlobReader.ReadClusterEdges(b, expandedEdges.As<NavClusterEdge>(), edgeCount);
            NavBlobReader.ReadEdgePortals(b, expandedEdgePortals.As<NavPortal>(), edgePortalCount);

            // 参考量：拿 blob 里的 VoxelNodes / Region 段重新构建簇图（两者都是原生段）。
            int* voxelNodes = (int*)NavBlobReader.Segment(b, NavBlobSegment.VoxelNodes);
            int* regionIds = (int*)NavBlobReader.Segment(b, NavBlobSegment.Region);
            var counts = NavClusterGraphBuilder.Count(in grid, voxelNodes, regionIds, nodeCount);
            Assert.That(counts.Portals, Is.EqualTo(portalCount));
            Assert.That(counts.EdgesBound, Is.EqualTo(edgePortalCount));

            using var rebuiltNodes = TestMemory.Alloc((long)counts.Nodes * sizeof(NavClusterNode) + 8);
            using var rebuiltPortals = TestMemory.Alloc((long)counts.Portals * sizeof(NavPortal) + 8);
            using var rebuiltEdges = TestMemory.Alloc((long)counts.EdgesBound * sizeof(NavClusterEdge) + 8);
            using var edgeKeys = TestMemory.Alloc((long)counts.EdgesBound * sizeof(long) + 8);
            using var edgeCounts = TestMemory.Alloc((long)counts.EdgesBound * sizeof(int) + 8);
            using var rebuiltEdgePortals = TestMemory.Alloc((long)counts.Portals / 2 * sizeof(NavPortal) + 8);
            using var scratch = TestMemory.Alloc((long)counts.Nodes * 2 * sizeof(int) + 8);

            int rebuiltEdgeCount = NavClusterGraphBuilder.Build(in grid, voxelNodes, regionIds,
                counts.Nodes, scratch.As<int>(), rebuiltNodes.As<NavClusterNode>(),
                rebuiltPortals.As<NavPortal>(), rebuiltEdges.As<NavClusterEdge>(), edgeKeys.As<long>(),
                edgeCounts.As<int>(), rebuiltEdgePortals.As<NavPortal>());
            Assert.That(rebuiltEdgeCount, Is.EqualTo(edgeCount));

            // 逐字段对拍：展开的值必须与原始簇图完全一致（编码 / 解码无损）。
            var en = expandedNodes.As<NavClusterNode>();
            var rn = rebuiltNodes.As<NavClusterNode>();
            for (int i = 0; i < nodeCount; i++)
            {
                Assert.That(en[i].TileIndex, Is.EqualTo(rn[i].TileIndex), $"node {i} TileIndex");
                Assert.That(en[i].RegionId, Is.EqualTo(rn[i].RegionId), $"node {i} RegionId");
                Assert.That(en[i].PortalStart, Is.EqualTo(rn[i].PortalStart), $"node {i} PortalStart");
                Assert.That(en[i].PortalCount, Is.EqualTo(rn[i].PortalCount), $"node {i} PortalCount");
            }

            var ep = expandedPortals.As<NavPortal>();
            var rp = rebuiltPortals.As<NavPortal>();
            for (int i = 0; i < portalCount; i++)
            {
                Assert.That(ep[i].VoxelA, Is.EqualTo(rp[i].VoxelA), $"portal {i} VoxelA");
                Assert.That(ep[i].VoxelB, Is.EqualTo(rp[i].VoxelB), $"portal {i} VoxelB");
                Assert.That(ep[i].OtherCluster, Is.EqualTo(rp[i].OtherCluster), $"portal {i} OtherCluster");
            }

            var ee = expandedEdges.As<NavClusterEdge>();
            var re = rebuiltEdges.As<NavClusterEdge>();
            for (int i = 0; i < edgeCount; i++)
            {
                Assert.That(ee[i].ClusterA, Is.EqualTo(re[i].ClusterA), $"edge {i} ClusterA");
                Assert.That(ee[i].ClusterB, Is.EqualTo(re[i].ClusterB), $"edge {i} ClusterB");
                Assert.That(ee[i].Weight, Is.EqualTo(re[i].Weight), $"edge {i} Weight");
                Assert.That(ee[i].PortalStart, Is.EqualTo(re[i].PortalStart), $"edge {i} PortalStart");
                Assert.That(ee[i].PortalCount, Is.EqualTo(re[i].PortalCount), $"edge {i} PortalCount");
            }

            var eep = expandedEdgePortals.As<NavPortal>();
            var rep = rebuiltEdgePortals.As<NavPortal>();
            for (int i = 0; i < edgePortalCount; i++)
            {
                Assert.That(eep[i].VoxelA, Is.EqualTo(rep[i].VoxelA), $"edge portal {i} VoxelA");
                Assert.That(eep[i].VoxelB, Is.EqualTo(rep[i].VoxelB), $"edge portal {i} VoxelB");
                Assert.That(eep[i].OtherCluster, Is.EqualTo(rep[i].OtherCluster), $"edge portal {i} OtherCluster");
            }

            blob.Dispose();
        }

        [Test]
        public void ComputeSizes_ClusterSegments_FollowIndexWidth()
        {
            // 簇下标 16 位：门户 10 B / 边 16 B；越过 65535 簇后回退 32 位：12 B / 20 B。
            var narrow = NavBlobWriter.ComputeSizes(1000, 8, 64, 400, 100, 0);
            Assert.That(narrow.ClusterPortals, Is.EqualTo(400L * 10));
            Assert.That(narrow.ClusterEdges, Is.EqualTo(100L * 16));
            Assert.That(narrow.EdgePortals, Is.EqualTo(200L * 10));
            Assert.That(narrow.ClusterNodes, Is.EqualTo(64L * sizeof(NavClusterNode)));

            var wide = NavBlobWriter.ComputeSizes(1000, 8, ushort.MaxValue + 1, 400, 100, 0);
            Assert.That(wide.ClusterPortals, Is.EqualTo(400L * 12));
            Assert.That(wide.ClusterEdges, Is.EqualTo(100L * 20));
            Assert.That(wide.EdgePortals, Is.EqualTo(200L * 12));
        }

        [Test]
        public void Validate_RejectsWrongDimension()
        {
            var input = MakeInput();
            Bake(in input, MakeRoomColliders(), out var blob, out _);

            Assert.That(NavBlobReader.Validate(blob.As<byte>(), CollisionDimension.XYZ),
                Is.EqualTo(NavBlobReader.Status.BadDimension));

            // 破坏魔数。
            blob.As<byte>()[0] = (byte)'X';
            Assert.That(NavBlobReader.Validate(blob.As<byte>(), CollisionDimension.XY),
                Is.EqualTo(NavBlobReader.Status.BadMagic));

            blob.Dispose();
        }

    }
}

