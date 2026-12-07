using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 簇图（基于 tile 局部分量）：节点拆分、门户双向性、边去重、确定性。
    /// </summary>
    [TestFixture]
    public unsafe class NavClusterGraphBuilderTests
    {
        private const int TileSize = 4;
        private const int GridWidth = 8;

        private struct SetupResult
        {
            public NavGrid Grid;
            public TestMemory Occ;
            public TestMemory Region;
            public TestMemory Parent;
            public TestMemory TileOffsets;
            public TestMemory VoxelNodes;
            public int NodeCount;
        }

        private static SetupResult SetupWalkable()
        {
            var grid = new NavGrid
            {
                Origin = float3.zero,
                VoxelSize = 1f,
                Dimensions = new int3(GridWidth, 1, 1),
                TileSize = TileSize,
            };
            long voxelCount = grid.VoxelCount;
            var r = new SetupResult
            {
                Grid = grid,
                Occ = TestMemory.Alloc((voxelCount + 7) / 8),
                Region = TestMemory.Alloc(voxelCount * sizeof(int)),
                Parent = TestMemory.Alloc(voxelCount * sizeof(int)),
                TileOffsets = TestMemory.Alloc(grid.TileCount * sizeof(int)),
                VoxelNodes = TestMemory.Alloc(voxelCount * sizeof(int)),
            };
            for (long i = 0; i < (voxelCount + 7) / 8; i++) r.Occ.As<byte>()[i] = 0;
            for (long i = 0; i < voxelCount; i++) r.Region.As<int>()[i] = 0;
            r.NodeCount = NavTileLocalLabeler.Label(in grid, 8, r.Occ.As<byte>(),
                r.Parent.As<int>(), r.TileOffsets.As<int>(), r.VoxelNodes.As<int>());
            return r;
        }

        private static int BuildGraph(ref SetupResult s, out TestMemory nodes, out TestMemory portals,
            out TestMemory edges, out TestMemory edgeKeys, out TestMemory edgeCounts, out TestMemory edgePortals)
        {
            var counts = NavClusterGraphBuilder.Count(in s.Grid, s.VoxelNodes.As<int>(),
                s.Region.As<int>(), s.NodeCount);

            nodes = TestMemory.Alloc(counts.Nodes * sizeof(NavClusterNode));
            portals = TestMemory.Alloc(counts.Portals * sizeof(NavPortal));
            edges = TestMemory.Alloc(counts.EdgesBound * sizeof(NavClusterEdge));
            edgeKeys = TestMemory.Alloc(counts.EdgesBound * sizeof(long));
            edgeCounts = TestMemory.Alloc(counts.EdgesBound * sizeof(int));
            edgePortals = TestMemory.Alloc((counts.Portals / 2 + 1) * sizeof(NavPortal));
            using var scratch = TestMemory.Alloc(counts.Nodes * 2 * sizeof(int));

            return NavClusterGraphBuilder.Build(in s.Grid, s.VoxelNodes.As<int>(), s.Region.As<int>(),
                counts.Nodes, scratch.As<int>(),
                nodes.As<NavClusterNode>(), portals.As<NavPortal>(), edges.As<NavClusterEdge>(),
                edgeKeys.As<long>(), edgeCounts.As<int>(), edgePortals.As<NavPortal>());
        }

        /// <summary>
        /// 自建场景：全区域 0（单连通区域），按 <paramref name="occupied"/> 置占据位。
        /// 与 <see cref="SetupWalkable"/> 同一套工作缓冲，便于复用 <see cref="BuildGraph"/>。
        /// </summary>
        private static SetupResult Setup(int3 dims, int tileSize, int connectivity, params int3[] occupied)
        {
            var grid = new NavGrid
            {
                Origin = float3.zero,
                VoxelSize = 1f,
                Dimensions = dims,
                TileSize = tileSize,
            };
            long voxelCount = grid.VoxelCount;
            var r = new SetupResult
            {
                Grid = grid,
                Occ = TestMemory.Alloc((voxelCount + 7) / 8),
                Region = TestMemory.Alloc(voxelCount * sizeof(int)),
                Parent = TestMemory.Alloc(voxelCount * sizeof(int)),
                TileOffsets = TestMemory.Alloc(grid.TileCount * sizeof(int)),
                VoxelNodes = TestMemory.Alloc(voxelCount * sizeof(int)),
            };
            for (long i = 0; i < (voxelCount + 7) / 8; i++) r.Occ.As<byte>()[i] = 0;
            for (long i = 0; i < voxelCount; i++) r.Region.As<int>()[i] = 0;
            foreach (int3 voxel in occupied)
            {
                long index = grid.VoxelIndex(voxel);
                r.Occ.As<byte>()[index >> 3] |= (byte)(1u << (int)(index & 7));
            }

            r.NodeCount = NavTileLocalLabeler.Label(in grid, connectivity, r.Occ.As<byte>(),
                r.Parent.As<int>(), r.TileOffsets.As<int>(), r.VoxelNodes.As<int>());
            return r;
        }

        private static void DisposeSetup(SetupResult s)
        {
            s.Occ.Dispose();
            s.Region.Dispose();
            s.Parent.Dispose();
            s.TileOffsets.Dispose();
            s.VoxelNodes.Dispose();
        }

        /// <summary>
        /// 多簇、多门户、重复边键：边数 / 权重 / 门户分组全部按手算对拍。
        ///
        /// 场景（dims 16×4×1，tile 4，4 邻接）：四个 tile 沿 x 排开。
        ///   · tile1（x∈[4,7]）内 x=6 整列堵死，分成 A(x∈{4,5}) / B(x={7})；
        ///   · A 与 tile0 的交界又被 (4,1)、(4,2) 堵住，只剩 y=0 与 y=3 两个开口 ——
        ///     <b>同一边键的两次出现不相邻</b>，必须归并成一条权重 2 的边；
        ///   · tile2 / tile3 全通，B↔tile2、tile2↔tile3 各 4 个开口。
        /// 标签器按线性扫描顺序编号，故 n0=0 &lt; nA=1 &lt; nB=2 &lt; n2=3 &lt; n3=4。
        /// 手算期望：3 条边，权重 2 / 4 / 4，edgePortals 共 10 条、按边连续分段。
        /// </summary>
        [Test]
        public void DuplicateEdgeKeys_NonAdjacentOpenings_MergeIntoOneWeightedEdge()
        {
            var occupied = new int3[6]
            {
                new int3(6, 0, 0), new int3(6, 1, 0), new int3(6, 2, 0), new int3(6, 3, 0),
                new int3(4, 1, 0), new int3(4, 2, 0),
            };
            var s = Setup(new int3(16, 4, 1), 4, 4, occupied);
            Assert.That(s.NodeCount, Is.EqualTo(5), "tile0 + tile1(A,B) + tile2 + tile3");

            int edgeCount = BuildGraph(ref s, out var nodes, out var portals, out var edges,
                out var edgeKeys, out var edgeCounts, out var edgePortals);

            var vn = s.VoxelNodes.As<int>();
            int n0 = vn[s.Grid.VoxelIndex(new int3(0, 0, 0))];
            int nA = vn[s.Grid.VoxelIndex(new int3(4, 0, 0))];
            int nB = vn[s.Grid.VoxelIndex(new int3(7, 0, 0))];
            int n2 = vn[s.Grid.VoxelIndex(new int3(8, 0, 0))];
            int n3 = vn[s.Grid.VoxelIndex(new int3(12, 0, 0))];
            Assert.That(new[] { n0, nA, nB, n2, n3 }, Is.Unique);
            Assert.That(new[] { n0, nA, nB, n2, n3 }, Is.EqualTo(new[] { 0, 1, 2, 3, 4 }),
                "标签器按线性扫描顺序编号");

            Assert.That(edgeCount, Is.EqualTo(3), "tile0↔A、B↔tile2、tile2↔tile3 各一条（重复键归并）");

            var e = edges.As<NavClusterEdge>();
            var ep = edgePortals.As<NavPortal>();

            // 首现顺序：按 min 簇扫描序（n0 段在 nB 段之前，依此类推）。
            Assert.That(e[0].ClusterA, Is.EqualTo(n0));
            Assert.That(e[0].ClusterB, Is.EqualTo(nA));
            Assert.That(e[0].Weight, Is.EqualTo(2f), "两个不相邻开口同属一条边");
            Assert.That(e[0].PortalCount, Is.EqualTo(2));
            Assert.That(e[0].PortalStart, Is.EqualTo(0));

            Assert.That(e[1].ClusterA, Is.EqualTo(nB));
            Assert.That(e[1].ClusterB, Is.EqualTo(n2));
            Assert.That(e[1].Weight, Is.EqualTo(4f));
            Assert.That(e[1].PortalCount, Is.EqualTo(4));
            Assert.That(e[1].PortalStart, Is.EqualTo(2));

            Assert.That(e[2].ClusterA, Is.EqualTo(n2));
            Assert.That(e[2].ClusterB, Is.EqualTo(n3));
            Assert.That(e[2].Weight, Is.EqualTo(4f));
            Assert.That(e[2].PortalCount, Is.EqualTo(4));
            Assert.That(e[2].PortalStart, Is.EqualTo(6));

            // 门户分组：每条边的 edgePortals 区间逐条对上体素对手算值。
            // 边 0（min 侧 = tile0）只做 y=0 / y=3 两个开口。
            Assert.That(ep[0].VoxelA, Is.EqualTo(s.Grid.VoxelIndex(new int3(3, 0, 0))));
            Assert.That(ep[0].VoxelB, Is.EqualTo(s.Grid.VoxelIndex(new int3(4, 0, 0))));
            Assert.That(ep[0].OtherCluster, Is.EqualTo(nA));
            Assert.That(ep[1].VoxelA, Is.EqualTo(s.Grid.VoxelIndex(new int3(3, 3, 0))));
            Assert.That(ep[1].VoxelB, Is.EqualTo(s.Grid.VoxelIndex(new int3(4, 3, 0))));
            Assert.That(ep[1].OtherCluster, Is.EqualTo(nA));

            // 边 1（min 侧 = B）四个开口全在 x=7|8 交界。
            for (int y = 0; y < 4; y++)
            {
                Assert.That(ep[2 + y].VoxelA, Is.EqualTo(s.Grid.VoxelIndex(new int3(7, y, 0))));
                Assert.That(ep[2 + y].VoxelB, Is.EqualTo(s.Grid.VoxelIndex(new int3(8, y, 0))));
                Assert.That(ep[2 + y].OtherCluster, Is.EqualTo(n2));
            }

            // 边 2（min 侧 = tile2）在 x=11|12 交界。
            for (int y = 0; y < 4; y++)
            {
                Assert.That(ep[6 + y].VoxelA, Is.EqualTo(s.Grid.VoxelIndex(new int3(11, y, 0))));
                Assert.That(ep[6 + y].VoxelB, Is.EqualTo(s.Grid.VoxelIndex(new int3(12, y, 0))));
                Assert.That(ep[6 + y].OtherCluster, Is.EqualTo(n3));
            }

            // 门户表按节点分组且与边表自洽：edgePortal 总数 = 有向门户数 / 2。
            var nodeArray = nodes.As<NavClusterNode>();
            int portalTotal = 0;
            for (int n = 0; n < s.NodeCount; n++) portalTotal += nodeArray[n].PortalCount;
            int edgePortalTotal = 0;
            for (int i = 0; i < edgeCount; i++) edgePortalTotal += e[i].PortalCount;
            Assert.That(edgePortalTotal, Is.EqualTo(portalTotal / 2));
            Assert.That(portalTotal, Is.EqualTo(2 * (2 + 4 + 4)), "8 个开口两端各一条有向门户");

            nodes.Dispose(); portals.Dispose(); edges.Dispose();
            edgeKeys.Dispose(); edgeCounts.Dispose(); edgePortals.Dispose();
            DisposeSetup(s);
        }

        /// <summary>
        /// 边表结构不变量（多簇多门户网格）：A &lt; B、无自环、无重复键、
        /// edgePortals 按边连续无空隙、权重 = 门户数。这些是「单趟首现建边」重写必须守住的口径。
        /// </summary>
        [Test]
        public void EdgeTable_StructuralInvariants_HoldOnMultiClusterGrid()
        {
            // 8×6 网格、tile 2（4×3 = 12 个 tile），左右两列各堵一些体素制造多个局部分量。
            var occupied = new int3[10];
            for (int y = 0; y < 6; y += 2) occupied[y / 2] = new int3(1, y, 0);
            for (int y = 0; y < 6; y += 2) occupied[3 + y / 2] = new int3(6, y, 0);
            for (int x = 0; x < 4; x++) occupied[6 + x] = new int3(2 + x, 3, 0);

            var s = Setup(new int3(8, 6, 1), 2, 4, occupied);
            Assert.That(s.NodeCount, Is.GreaterThan(6));

            int edgeCount = BuildGraph(ref s, out var nodes, out var portals, out var edges,
                out var edgeKeys, out var edgeCounts, out var edgePortals);
            Assert.That(edgeCount, Is.GreaterThan(2));

            var e = edges.As<NavClusterEdge>();
            int cursor = 0;
            int previousMaxA = -1;
            for (int i = 0; i < edgeCount; i++)
            {
                Assert.That(e[i].ClusterA, Is.LessThan(e[i].ClusterB), "边的 A < B 规范化");
                Assert.That(e[i].ClusterA, Is.GreaterThanOrEqualTo(0));
                Assert.That(e[i].ClusterB, Is.LessThan(s.NodeCount));
                Assert.That(e[i].PortalStart, Is.EqualTo(cursor), "edgePortals 按边连续、无空隙");
                Assert.That(e[i].PortalCount, Is.GreaterThan(0));
                Assert.That(e[i].Weight, Is.EqualTo((float)e[i].PortalCount));
                cursor += e[i].PortalCount;
                // 首现顺序：min 侧簇号单调不减。
                Assert.That(e[i].ClusterA, Is.GreaterThanOrEqualTo(previousMaxA));
                previousMaxA = e[i].ClusterA;
            }

            for (int i = 0; i < edgeCount; i++)
            for (int j = i + 1; j < edgeCount; j++)
            {
                bool same = e[i].ClusterA == e[j].ClusterA && e[i].ClusterB == e[j].ClusterB;
                Assert.That(same, Is.False, $"边 {i} 与 {j} 键重复，去重失效");
            }

            nodes.Dispose(); portals.Dispose(); edges.Dispose();
            edgeKeys.Dispose(); edgeCounts.Dispose(); edgePortals.Dispose();
            DisposeSetup(s);
        }

        [Test]
        public void TwoTilesOneRegion_TwoNodesOneEdge()
        {
            var s = SetupWalkable();
            Assert.That(s.NodeCount, Is.EqualTo(2), "one local component per tile");

            int edgeCount = BuildGraph(ref s, out var nodes, out var portals, out var edges,
                out var edgeKeys, out var edgeCounts, out var edgePortals);
            Assert.That(edgeCount, Is.EqualTo(1), "single adjacency between the two tiles");

            var nodeArray = nodes.As<NavClusterNode>();
            Assert.That(nodeArray[0].TileIndex, Is.Not.EqualTo(nodeArray[1].TileIndex));

            // 门户双向。
            bool forward = false, backward = false;
            for (int p = 0; p < nodeArray[0].PortalCount; p++)
            {
                if (portals.As<NavPortal>()[nodeArray[0].PortalStart + p].OtherCluster == 1) forward = true;
            }
            for (int p = 0; p < nodeArray[1].PortalCount; p++)
            {
                if (portals.As<NavPortal>()[nodeArray[1].PortalStart + p].OtherCluster == 0) backward = true;
            }
            Assert.That(forward, Is.True, "portal tile0 -> tile1 must exist");
            Assert.That(backward, Is.True, "portal tile1 -> tile0 must exist");

            var edge = edges.As<NavClusterEdge>()[0];
            Assert.That(edge.PortalCount, Is.EqualTo(1));
            Assert.That(edge.Weight, Is.EqualTo(1f));

            nodes.Dispose(); portals.Dispose(); edges.Dispose();
            edgeKeys.Dispose(); edgeCounts.Dispose(); edgePortals.Dispose();
            s.Occ.Dispose(); s.Region.Dispose(); s.Parent.Dispose();
            s.TileOffsets.Dispose(); s.VoxelNodes.Dispose();
        }

        [Test]
        public void TileWithTwoLocalComponents_TwoNodesInThatTile()
        {
            var s = SetupWalkable();
            // 左 tile 中间一列占据（4 邻接）→ 左 tile 两个局部分量。
            for (int y = 0; y < 1; y++)
            {
                long idx = s.Grid.VoxelIndex(new int3(2, 0, 0));
                s.Occ.As<byte>()[idx >> 3] |= (byte)(1u << (int)(idx & 7));
            }
            int nodeCount = NavTileLocalLabeler.Label(in s.Grid, 4, s.Occ.As<byte>(),
                s.Parent.As<int>(), s.TileOffsets.As<int>(), s.VoxelNodes.As<int>());
            Assert.That(nodeCount, Is.EqualTo(3), "left tile splits into two local components");

            var counts = NavClusterGraphBuilder.Count(in s.Grid, s.VoxelNodes.As<int>(),
                s.Region.As<int>(), nodeCount);
            Assert.That(counts.Nodes, Is.EqualTo(3));

            s.Occ.Dispose(); s.Region.Dispose(); s.Parent.Dispose();
            s.TileOffsets.Dispose(); s.VoxelNodes.Dispose();
        }

        [Test]
        public void SameInput_BuildIsDeterministic()
        {
            void RunOnce(out int firstClusterA, out int edgeCount, out float firstWeight)
            {
                var s = SetupWalkable();
                using var nodes = TestMemory.Alloc(s.NodeCount * sizeof(NavClusterNode));
                var counts = NavClusterGraphBuilder.Count(in s.Grid, s.VoxelNodes.As<int>(),
                    s.Region.As<int>(), s.NodeCount);
                using var portals = TestMemory.Alloc(counts.Portals * sizeof(NavPortal));
                using var edges = TestMemory.Alloc(counts.EdgesBound * sizeof(NavClusterEdge));
                using var edgeKeys = TestMemory.Alloc(counts.EdgesBound * sizeof(long));
                using var edgeCounts = TestMemory.Alloc(counts.EdgesBound * sizeof(int));
                using var edgePortals = TestMemory.Alloc((counts.Portals / 2 + 1) * sizeof(NavPortal));
                using var scratch = TestMemory.Alloc(counts.Nodes * 2 * sizeof(int));

                edgeCount = NavClusterGraphBuilder.Build(in s.Grid, s.VoxelNodes.As<int>(),
                    s.Region.As<int>(), counts.Nodes, scratch.As<int>(),
                    nodes.As<NavClusterNode>(), portals.As<NavPortal>(), edges.As<NavClusterEdge>(),
                    edgeKeys.As<long>(), edgeCounts.As<int>(), edgePortals.As<NavPortal>());

                firstClusterA = edges.As<NavClusterEdge>()[0].ClusterA;
                firstWeight = edges.As<NavClusterEdge>()[0].Weight;
                s.Occ.Dispose(); s.Region.Dispose(); s.Parent.Dispose();
                s.TileOffsets.Dispose(); s.VoxelNodes.Dispose();
            }

            RunOnce(out int a, out int countA, out float weightA);
            RunOnce(out int b, out int countB, out float weightB);
            Assert.That(countA, Is.EqualTo(countB));
            Assert.That(a, Is.EqualTo(b));
            Assert.That(weightA, Is.EqualTo(weightB));
        }
    }
}
