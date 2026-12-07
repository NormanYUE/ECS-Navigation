using Ember.Collision;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 烘焙 blob 头部（Meta 段，磁盘布局的固定前缀）。
    /// 所有偏移相对于 blob 起始；段按 8 字节对齐。
    /// </summary>
    public unsafe struct NavBlobHeader
    {
        /// <summary>
        /// 当前 blob 格式版本。
        /// v3 起持久化连通度（求解器展开邻居时要用）；
        /// v4 起簇段（门户 / 边 / 边门户）的簇下标可缩成 16 位（见 <see cref="ClusterIndexBits"/>）。
        /// </summary>
        public const int CurrentVersion = 4;

        /// <summary>
        /// 仍可加载的最低版本。v3 文件的簇段是旧的原生布局（簇下标 32 位），
        /// 读路径只要按 32 位展开就完全兼容，不必强制重新烘焙。
        /// </summary>
        public const int MinSupportedVersion = 3;

        /// <summary>魔数 "NAVB"（小端 0x4E415642），校验文件类型。</summary>
        public const uint Magic = 0x4E415642;

        /// <summary>魔数。</summary>
        public uint MagicValue;

        /// <summary>格式版本。</summary>
        public int Version;

        /// <summary>导航维度。</summary>
        public CollisionDimension Dimension;

        /// <summary>距离场量化位宽（8 或 16）。</summary>
        public int DistanceBits;

        /// <summary>
        /// 邻居连通度（2D 4/8、3D 6/26）。烘焙时的簇图按它构建，
        /// 运行期求解器展开邻居必须用同一个值，否则与烘焙结果不一致。
        /// </summary>
        public byte Connectivity;

        /// <summary>体素边长（米）。</summary>
        public float VoxelSize;

        /// <summary>烘焙半径上限（距离场满量程，米）。</summary>
        public float MaxBakeRadius;

        /// <summary>tile 边长（体素数）。</summary>
        public int TileSize;

        /// <summary>体素原点（世界坐标）。</summary>
        public float3 Origin;

        /// <summary>各轴体素数（无效轴 = 1）。</summary>
        public int3 Dimensions;

        /// <summary>世界包围盒（烘焙范围）。</summary>
        public Aabb Bounds;

        /// <summary>连通区域数。</summary>
        public int RegionCount;

        /// <summary>簇节点数。</summary>
        public int ClusterNodeCount;

        /// <summary>簇有向门户数。</summary>
        public int PortalCount;

        /// <summary>簇无向边数。</summary>
        public int ClusterEdgeCount;

        /// <summary>off-mesh link 数。</summary>
        public int LinkCount;

        /// <summary>各段字节偏移（相对 blob 起始）。</summary>
        public fixed long SegmentOffsets[(int)NavBlobSegment.Count];

        /// <summary>各段字节长度。</summary>
        public fixed long SegmentLengths[(int)NavBlobSegment.Count];

        /// <summary>
        /// 簇段里 <c>OtherCluster</c> / <c>ClusterA</c> / <c>ClusterB</c> 的存储位宽：16 或 32。
        ///
        /// <b>为什么放在结构体末尾</b>：v3 文件的头部前缀与之逐字节相同（偏移表仍在同一位置），
        /// 读 v3 时只需按 <see cref="Version"/> 判定走 32 位路径，本字段不被信任。
        /// 放在中间会挪动两段 fixed 偏移表，反而让 v3 读存在性成本变高。
        ///
        /// 只缩簇下标，不缩体素下标（<c>VoxelA</c> / <c>VoxelB</c>）：大世界体素数远超 65535，
        /// 盲目降位会让门户指向错格子。
        /// </summary>
        public int ClusterIndexBits;
    }
}
