using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 静止代理休眠的纯判定（工具类，Burst 兼容，零分配）。
    ///
    /// 休眠 = 本 tick 跳过约束构建与线性规划，直接写回零速度。合法性的唯一依据：
    /// 下列条件同时成立时，原求解器的输出恰好为零，跳过与执行等价 ——
    /// <list type="number">
    /// <item>本代理实际速度与期望速度都精确为零，且全部判定参数为正且有限；</item>
    /// <item>没有产生静态障碍约束线（距离场缺失、采样出界或梯度为零）；</item>
    /// <item>每个选中邻居的速度精确为零，且平面内中心距严格大于半径和加安全余量。</item>
    /// </list>
    /// 此时每条代理约束都落在「切锥外」分支（二维与三维解析式不同但结论一致）：
    /// 半平面边界的 Offset 严格为负，v = 0 满足全部约束，且它是离零期望速度唯一的
    /// 最优解，线性规划结果必为零。
    ///
    /// 任何一项不满足 —— 重叠、邻居速度非零、期望速度非零、参数异常、存在静态约束线、
    /// 浮点不确定 —— 都立即走原求解器。判定只读当前 tick 的完整查询结果
    /// （速度 / 距离平方 / 半径），不读跨帧标志，也不用距离阈值屏蔽邻居影响；
    /// 余量只为把「恰好相切」的临界态推离浮点比较边界，不是可调阈值。
    /// </summary>
    internal static unsafe class NavAgentSleepMath
    {
        /// <summary>分离安全余量系数：余量距离 = 系数 × 时间视界，只把恰好相切的临界态推离浮点比较边界。</summary>
        private const float SeparationMarginScale = 0.01f;

        /// <summary>半径和退化保护下限，与 <see cref="NavOrcaMath"/> 的 combinedRadius 下限一致。</summary>
        private const float MinCombinedRadius = 1e-5f;

        /// <summary>
        /// 本代理自身状态是否允许考虑休眠。任一项不满足必须走原求解器：
        /// 速度 / 期望速度不精确为零（新命令、动态注入速度或被碰后的非零速度都落在这里），
        /// 位置或判定参数含 NaN / 无穷，时间视界 / 时间步长非正，半径或最大速度为负。
        /// </summary>
        public static bool BasicsAreSleepable(
            float3 position,
            float3 velocity,
            float3 preferred,
            float radius,
            float maxSpeed,
            float timeHorizon,
            float timeHorizonObst,
            float timeStep)
        {
            // 严格逐分量精确为零：不走 lengthsq（次正规小量平方会下溢成 0 被吞掉），
            // 也不放任何容差 —— 新命令 / 动态注入 / 被碰后的非零速度必须当步触发原求解。
            if (math.any(velocity != float3.zero)) return false;
            if (math.any(preferred != float3.zero)) return false;
            if (!math.all(math.isfinite(position))) return false;
            if (!(radius >= 0f) || !(maxSpeed >= 0f)) return false;
            if (!(timeHorizon > 0f) || !(timeHorizonObst > 0f) || !(timeStep > 0f)) return false;
            if (!math.isfinite(radius) || !math.isfinite(maxSpeed)) return false;
            if (!math.isfinite(timeHorizon) || !math.isfinite(timeHorizonObst) || !math.isfinite(timeStep)) return false;
            return true;
        }

        /// <summary>
        /// 全部选中邻居是否都「精确静止且安全分离」。
        /// <paramref name="neighborDistancesSq"/> 为邻居查询写出的平面内中心距平方
        /// （与约束构建使用的相对位置同一口径）；邻居速度按当前完整查询读取。
        /// 距离比较用严格大于：NaN 距离、恰好相切与余量内一律回退原求解器；
        /// 邻居半径非有限时直接回退（原求解器在 NaN 半径下结果不确定）。
        /// </summary>
        public static bool NeighborsAreSleepSafe(
            float radius,
            float timeHorizon,
            int neighborCount,
            int* neighborIndices,
            float* neighborDistancesSq,
            float3* velocities,
            float* radii)
        {
            if (neighborCount <= 0) return true;

            float margin = SeparationMarginScale * timeHorizon;

            for (int i = 0; i < neighborCount; i++)
            {
                int other = neighborIndices[i];
                if (math.any(velocities[other] != float3.zero)) return false;

                float otherRadius = radii[other];
                if (!(otherRadius >= 0f) || !math.isfinite(otherRadius)) return false;
                float combinedRadius = radius + otherRadius;
                if (combinedRadius < MinCombinedRadius) combinedRadius = MinCombinedRadius;
                float threshold = combinedRadius + margin;
                if (!math.isfinite(threshold)) return false;

                // 严格大于才放行：恰好相切、NaN / 无穷距离、余量内一律回退原求解器。
                float distSq = neighborDistancesSq[i];
                if (!math.isfinite(distSq)) return false;
                if (!(distSq > threshold * threshold)) return false;
            }

            return true;
        }
    }
}
