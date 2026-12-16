using Ember.Core;
using Unity.Burst;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 主线程同步执行的 Burst direct-call 快照工具：按行复制 SoA 列与聚合包围盒，
    /// 供 <see cref="NavAgentSystem"/> 在调度建表 Job 前收拢稠密快照、以及 Job 完成后写回。
    /// 无持久化状态、无分配、无 GC；不增加 Job 调度或跨帧缓存。
    /// 非基本类型参数一律走裸指针或 ref，方法不返回 struct，满足 Burst ILPP direct-call 约束；
    /// 同一调用顺序与逐行 <c>math.min</c>/<c>math.max</c> 与原串行循环位级一致。
    /// </summary>
    [BurstCompile]
    internal static unsafe class NavAgentSnapshot
    {
        /// <summary>
        /// 把单个 chunk 的四列组件逐行收拢到连续快照尾部（调用方已按 cursor 偏移输出指针），
        /// 并原地累加最大半径与包围盒。顺序与逐行参考实现一致。
        /// </summary>
        [BurstCompile]
        internal static void GatherChunk(
            LocalTransform* transforms,
            LinearVelocity* velocities,
            NavAgent* agents,
            NavDesiredVelocity* desired,
            int count,
            float3* outPositions,
            float3* outVelocities,
            float3* outPreferred,
            float* outRadii,
            float* outMaxSpeeds,
            float* outNeighborDists,
            byte* outModes,
            ref float maxRadius,
            ref float3 min,
            ref float3 max)
        {
            if (count <= 0) return;

            // 累加器留在寄存器 / 栈局部，循环结束再写回，避免每次 math.min/max 反复读写
            // ref 指向的内存；运算顺序与原逐行循环完全相同。
            float localMaxRadius = maxRadius;
            float3 localMin = min;
            float3 localMax = max;
            for (int row = 0; row < count; row++)
            {
                NavAgent agent = agents[row];
                float3 position = transforms[row].Position;
                outPositions[row] = position;
                outVelocities[row] = velocities[row].Value;
                outPreferred[row] = desired[row].Value;
                outRadii[row] = agent.Radius;
                outMaxSpeeds[row] = agent.MaxSpeed;
                outNeighborDists[row] = agent.NeighborDist;
                outModes[row] = (byte)agent.Mode;

                localMaxRadius = MaxOrdered(localMaxRadius, agent.Radius);
                localMin = MinOrdered(localMin, position);
                localMax = MaxOrdered(localMax, position);
            }
            maxRadius = localMaxRadius;
            min = localMin;
            max = localMax;
        }

        // ---- 托管 math.min/max 的位级等价实现（语义对齐 Unity.Mathematics 1.3.2 math.cs:929/1061）----
        // 托管语义：min(a,b) = float.IsNaN(b) || a < b ? a : b；max 把 < 换成 >。
        // 平局（含 +0/-0 相等）时第二个输入 b（较新行）获胜并保留其零符号；b 为 NaN 时保留 a。
        // Burst 原生 min/max 对 +0/-0 平局可能返回另一符号，与托管不一致；故显式逐 lane 比较，
        // 并用整数位模式 select 选取原位，避免 Burst 折回硬件 MinMax。Burst Strict 模式下语义不变。

        private static float MinOrdered(float a, float b)
        {
            return math.asfloat(math.select(math.asint(b), math.asint(a), math.isnan(b) | (a < b)));
        }

        private static float MaxOrdered(float a, float b)
        {
            return math.asfloat(math.select(math.asint(b), math.asint(a), math.isnan(b) | (a > b)));
        }

        private static float3 MinOrdered(float3 a, float3 b)
        {
            return new float3(MinOrdered(a.x, b.x), MinOrdered(a.y, b.y), MinOrdered(a.z, b.z));
        }

        private static float3 MaxOrdered(float3 a, float3 b)
        {
            return new float3(MaxOrdered(a.x, b.x), MaxOrdered(a.y, b.y), MaxOrdered(a.z, b.z));
        }

        /// <summary>
        /// 把每个 chunk 的求解结果按相同索引关系写回 <see cref="LinearVelocity"/> 列。
        /// 逐行单字段赋值，不依赖两个 struct 的内存布局相同。
        /// </summary>
        [BurstCompile]
        internal static void WriteBackChunk(
            float3* newVelocities,
            LinearVelocity* velocities,
            int count)
        {
            if (count <= 0) return;
            for (int row = 0; row < count; row++)
                velocities[row].Value = newVelocities[row];
        }
    }
}
