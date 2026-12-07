using System;

namespace Ember.Navigation
{
    /// <summary>
    /// 簇段的紧凑编码 / 解码原语（v4 磁盘布局；运行期结构体与 API 不变，加载时展开）。
    ///
    /// <b>为什么值得缩</b>：簇段是少数「按结构体原样落盘」的段，而它们只占两个真正大的字段：
    /// 门户的 <see cref="NavPortal.OtherCluster"/>、边的 <see cref="NavClusterEdge.ClusterA"/> /
    /// <see cref="NavClusterEdge.ClusterB"/>。这三者都是「簇下标」，上界就是簇节点数；
    /// 节点数 ≤ 65535 时它们是实打实的 16 位数据，按 32 位落盘纯属浪费
    /// （门户 12 → 10 B，边 20 → 16 B）。簇数更多时整段回退 32 位，行为与旧格式一致。
    ///
    /// <b>为什么不把体素下标也降位</b>：<see cref="NavPortal.VoxelA"/> / <see cref="NavPortal.VoxelB"/>
    /// 是体素线性下标，大世界体素数轻易越过 65535，降位会直接指错格子。
    ///
    /// <b>为什么手写小端而不是指针强转 / Unsafe</b>：紧凑步长 10（门户）/ 16（边）字节，
    /// 元素起点不保证 4 字节对齐；强转在非 x86 宿主上会硬件异常。逐字节拼装既对齐安全，
    /// 又把「blob 是小端」这条格式事实写实（旧实现在小端宿主上与之等价）。
    /// 32 位路径（也是 v3 旧布局）直接 <see cref="Buffer.MemoryCopy"/>，零换算。
    /// </summary>
    internal static unsafe class NavBlobCodec
    {
        /// <summary>门户元素的紧凑步长：<c>VoxelA(4) + VoxelB(4) + OtherCluster(bits/8)</c>。</summary>
        internal static int PortalStride(int bits) => 8 + (bits >> 3);

        /// <summary>
        /// 边元素的紧凑步长：<c>ClusterA(bits/8) + ClusterB(bits/8) + Weight(4) +
        /// PortalStart(4) + PortalCount(4)</c>。
        /// PortalStart / PortalCount 保持 32 位：门户总数与单簇门户数都可能越过 65535。
        /// </summary>
        internal static int EdgeStride(int bits) => 12 + 2 * (bits >> 3);

        /// <summary>写 32 位小端整数。</summary>
        internal static void WriteI32(byte* p, int value)
        {
            uint v = (uint)value;
            p[0] = (byte)v;
            p[1] = (byte)(v >> 8);
            p[2] = (byte)(v >> 16);
            p[3] = (byte)(v >> 24);
        }

        /// <summary>读 32 位小端整数。</summary>
        internal static int ReadI32(byte* p) =>
            (int)((uint)p[0] | ((uint)p[1] << 8) | ((uint)p[2] << 16) | ((uint)p[3] << 24));

        /// <summary>写 16 位小端整数。</summary>
        internal static void WriteU16(byte* p, ushort value)
        {
            p[0] = (byte)value;
            p[1] = (byte)(value >> 8);
        }

        /// <summary>读 16 位小端整数。</summary>
        internal static ushort ReadU16(byte* p) => (ushort)(p[0] | (p[1] << 8));

        /// <summary>簇下标写入（按位宽选长度）。</summary>
        internal static void WriteClusterIndex(byte* p, int value, int bits)
        {
            if (bits == 16) WriteU16(p, (ushort)value);
            else WriteI32(p, value);
        }

        /// <summary>簇下标读取（按位宽选长度）。</summary>
        internal static int ReadClusterIndex(byte* p, int bits) =>
            bits == 16 ? ReadU16(p) : ReadI32(p);

        /// <summary>写门户段。</summary>
        internal static void WritePortals(byte* destination, NavPortal* source, int count, int bits)
        {
            if (count <= 0) return;
            if (bits == 32)
            {
                // 32 位包的布局与原生结构体逐字节相同（12 B、全 4 字节字段），直接搬。
                Buffer.MemoryCopy(source, destination, (long)count * sizeof(NavPortal),
                    (long)count * sizeof(NavPortal));
                return;
            }

            int stride = PortalStride(bits);
            byte* p = destination;
            for (int i = 0; i < count; i++)
            {
                WriteI32(p, source[i].VoxelA);
                WriteI32(p + 4, source[i].VoxelB);
                WriteU16(p + 8, (ushort)source[i].OtherCluster);
                p += stride;
            }
        }

        /// <summary>读门户段并展开成原生 <see cref="NavPortal"/>。</summary>
        internal static void ReadPortals(byte* source, NavPortal* destination, int count, int bits)
        {
            if (count <= 0) return;
            if (bits == 32)
            {
                Buffer.MemoryCopy(source, destination, (long)count * sizeof(NavPortal),
                    (long)count * sizeof(NavPortal));
                return;
            }

            int stride = PortalStride(bits);
            byte* p = source;
            for (int i = 0; i < count; i++)
            {
                destination[i] = new NavPortal
                {
                    VoxelA = ReadI32(p),
                    VoxelB = ReadI32(p + 4),
                    OtherCluster = ReadU16(p + 8),
                };
                p += stride;
            }
        }

        /// <summary>写边段。</summary>
        internal static void WriteEdges(byte* destination, NavClusterEdge* source, int count, int bits)
        {
            if (count <= 0) return;
            if (bits == 32)
            {
                Buffer.MemoryCopy(source, destination, (long)count * sizeof(NavClusterEdge),
                    (long)count * sizeof(NavClusterEdge));
                return;
            }

            int stride = EdgeStride(bits);
            byte* p = destination;
            for (int i = 0; i < count; i++)
            {
                WriteU16(p, (ushort)source[i].ClusterA);
                WriteU16(p + 2, (ushort)source[i].ClusterB);
                float weight = source[i].Weight;
                WriteI32(p + 4, *(int*)&weight);
                WriteI32(p + 8, source[i].PortalStart);
                WriteI32(p + 12, source[i].PortalCount);
                p += stride;
            }
        }

        /// <summary>读边段并展开成原生 <see cref="NavClusterEdge"/>。</summary>
        internal static void ReadEdges(byte* source, NavClusterEdge* destination, int count, int bits)
        {
            if (count <= 0) return;
            if (bits == 32)
            {
                Buffer.MemoryCopy(source, destination, (long)count * sizeof(NavClusterEdge),
                    (long)count * sizeof(NavClusterEdge));
                return;
            }

            int stride = EdgeStride(bits);
            byte* p = source;
            for (int i = 0; i < count; i++)
            {
                int weightBits = ReadI32(p + 4);
                destination[i] = new NavClusterEdge
                {
                    ClusterA = ReadU16(p),
                    ClusterB = ReadU16(p + 2),
                    Weight = *(float*)&weightBits,
                    PortalStart = ReadI32(p + 8),
                    PortalCount = ReadI32(p + 12),
                };
                p += stride;
            }
        }
    }
}
