using System;
using Ember.Collision;

namespace Ember.Navigation
{
    /// <summary>
    /// blob 读取与校验：校验魔数 / 版本 / 维度，暴露各段视图。
    /// 加载方在拆段写入 World 托管 buffer 前先走 <see cref="Validate"/>。
    /// </summary>
    public static unsafe class NavBlobReader
    {
        /// <summary>校验结果。</summary>
        public enum Status
        {
            /// <summary>校验通过。</summary>
            Ok = 0,

            /// <summary>魔数不匹配（非导航 blob）。</summary>
            BadMagic = 1,

            /// <summary>版本不匹配。</summary>
            BadVersion = 2,

            /// <summary>维度不匹配。</summary>
            BadDimension = 3,
        }

        /// <summary>读取头部（调用方保证 buffer 长度 ≥ sizeof(NavBlobHeader)）。</summary>
        public static NavBlobHeader ReadHeader(byte* blob) => *(NavBlobHeader*)blob;

        /// <summary>校验 blob 头部。</summary>
        /// <param name="blob">blob 起始指针。</param>
        /// <param name="expectedDimension">期望维度（不匹配即拒绝）。</param>
        public static Status Validate(byte* blob, CollisionDimension expectedDimension)
        {
            var header = ReadHeader(blob);
            if (header.MagicValue != NavBlobHeader.Magic) return Status.BadMagic;
            if (header.Version < NavBlobHeader.MinSupportedVersion
                || header.Version > NavBlobHeader.CurrentVersion) return Status.BadVersion;
            if (header.Dimension != expectedDimension) return Status.BadDimension;
            return Status.Ok;
        }

        /// <summary>
        /// 解析簇段位宽（16 / 32）。
        ///
        /// v3 文件没有该字段，只能从版本推：v3 的簇段就是旧的原生布局，即 32 位。
        /// 于是 v3 / v4 共用同一条展开路径（32 位路径就是 memcpy），旧烘焙产物不用重烤。
        /// </summary>
        public static int ResolveClusterIndexBits(in NavBlobHeader header) =>
            header.Version >= 4 ? header.ClusterIndexBits : 32;

        /// <summary>
        /// 边门户元素个数。
        ///
        /// 不能再用「段字节长度 / sizeof(NavPortal)」推断：v4 的门户元素步长是 10 或 12 字节。
        /// 语义上它恒等于有向门户数的一半（每个无向开口只在 min 侧保留一条）。
        /// </summary>
        public static int EdgePortalCount(in NavBlobHeader header) => header.PortalCount / 2;

        /// <summary>
        /// 展开簇门户段（v4 紧凑编码 → 原生 <see cref="NavPortal"/> 数组）。
        /// 调用方保证 <paramref name="destination"/> 至少能放下 <paramref name="count"/> 个元素。
        /// </summary>
        public static void ReadClusterPortals(byte* blob, NavPortal* destination, int count)
        {
            var header = ReadHeader(blob);
            NavBlobCodec.ReadPortals(blob + header.SegmentOffsets[(int)NavBlobSegment.ClusterPortals],
                destination, count, ResolveClusterIndexBits(in header));
        }

        /// <summary>展开簇边段（v4 紧凑编码 → 原生 <see cref="NavClusterEdge"/> 数组）。</summary>
        public static void ReadClusterEdges(byte* blob, NavClusterEdge* destination, int count)
        {
            var header = ReadHeader(blob);
            NavBlobCodec.ReadEdges(blob + header.SegmentOffsets[(int)NavBlobSegment.ClusterEdges],
                destination, count, ResolveClusterIndexBits(in header));
        }

        /// <summary>展开边门户紧凑表（v4 紧凑编码 → 原生 <see cref="NavPortal"/> 数组）。</summary>
        public static void ReadEdgePortals(byte* blob, NavPortal* destination, int count)
        {
            var header = ReadHeader(blob);
            NavBlobCodec.ReadPortals(blob + header.SegmentOffsets[(int)NavBlobSegment.EdgePortals],
                destination, count, ResolveClusterIndexBits(in header));
        }

        /// <summary>取段数据指针（不做范围校验，调用方保证头部已 Validate）。</summary>
        public static byte* Segment(byte* blob, NavBlobSegment segment)
        {
            var header = ReadHeader(blob);
            return blob + header.SegmentOffsets[(int)segment];
        }

        /// <summary>取段字节长度。</summary>
        public static long SegmentLength(byte* blob, NavBlobSegment segment)
        {
            var header = ReadHeader(blob);
            return header.SegmentLengths[(int)segment];
        }

        /// <summary>从头部重建网格描述。</summary>
        public static NavGrid GridOf(in NavBlobHeader header) => new()
        {
            Origin = header.Origin,
            VoxelSize = header.VoxelSize,
            Dimensions = header.Dimensions,
            TileSize = header.TileSize,
        };
    }
}
