namespace Ember.Navigation
{
    /// <summary>
    /// 一次投影 tick 的统计（诊断口径）。
    ///
    /// <b>为什么是值而不是系统引用</b>：诊断面板、基准脚本只需要读数。静态持有一个
    /// <see cref="NavProjectionSystem"/> 实例会把它的 World 一起钉住 —— 退出播放模式后
    /// 世界不释放，下一次进播放就是两个世界。这里只留一个值类型快照。
    /// </summary>
    public readonly struct ProjectionTickStats
    {
        /// <summary>本 tick 的墙钟耗时（毫秒）。含扫描 + 越界搜索 + 写回。</summary>
        public readonly double Milliseconds;

        /// <summary>自上次 <see cref="NavProjectionSystem.ResetPeak"/> 以来的峰值耗时（毫秒）。
        /// 稳态均值会把出生/拥堵尖尖抹平，验收要看这个。</summary>
        public readonly double PeakMilliseconds;

        /// <summary>本 tick 扫描过的代理数。</summary>
        public readonly int ScannedAgents;

        /// <summary>本 tick 落在不可走体素上的代理数（按代理半径判定，即进入纠正路径的数量）。</summary>
        public readonly int PenetratingAgents;

        /// <summary>本 tick 成功纠正位置的数量。与 <see cref="CorrectedAgents"/> 同值，
        /// 保留旧名以免打断既有诊断脚本。</summary>
        public readonly int ProjectedAgents;

        /// <summary>本 tick 被纠正到可走体素上的代理数（沿同侧外推逐体素走过去，
        /// 且写入后复验通过）。稳态应为 0：修好速度级约束后代理不该再进墙。</summary>
        public readonly int CorrectedAgents;

        /// <summary>本 tick 仍是穿透、但没能被纠正的代理数：沿外推方向走到步数用尽或
        /// 撞上占据体素，或写入后复验仍不可走 —— 一律<b>保持原位</b>，绝不瞬移到墙另一侧。
        /// 这个数持续 &gt; 0 说明速度级约束没接上（见 <see cref="NavWallConstraintSystem"/>）。</summary>
        public readonly int UnresolvedAgents;

        /// <summary>本 tick 因为「下一个体素被占据或越过网格边界」而拒绝外推的代理数 ——
        /// 即旧实现里会被瞬移到墙另一侧、现在被挡下来的那些。它是跨墙纠正的免疫计数，
        /// 不是问题计数。</summary>
        public readonly int CrossedWallPrevented;

        /// <summary>构造一份统计快照（兼容旧调用：新增字段取 0 / 与 <paramref name="projectedAgents"/> 同值）。</summary>
        public ProjectionTickStats(
            double milliseconds, double peakMilliseconds, int scannedAgents, int penetratingAgents, int projectedAgents)
            : this(milliseconds, peakMilliseconds, scannedAgents, penetratingAgents, projectedAgents,
                projectedAgents, 0, 0)
        {
        }

        /// <summary>构造一份统计快照。</summary>
        public ProjectionTickStats(
            double milliseconds,
            double peakMilliseconds,
            int scannedAgents,
            int penetratingAgents,
            int projectedAgents,
            int correctedAgents,
            int unresolvedAgents,
            int crossedWallPrevented)
        {
            Milliseconds = milliseconds;
            PeakMilliseconds = peakMilliseconds;
            ScannedAgents = scannedAgents;
            PenetratingAgents = penetratingAgents;
            ProjectedAgents = projectedAgents;
            CorrectedAgents = correctedAgents;
            UnresolvedAgents = unresolvedAgents;
            CrossedWallPrevented = crossedWallPrevented;
        }
    }
}
