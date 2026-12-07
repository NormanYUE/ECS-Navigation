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

        /// <summary>本 tick 扫描过的代理数。</summary>
        public readonly int ScannedAgents;

        /// <summary>本 tick 落在不可走体素上的代理数（按代理半径判定，即进入最近可走点搜索的数量）。</summary>
        public readonly int PenetratingAgents;

        /// <summary>本 tick 成功纠正位置的数量。</summary>
        public readonly int ProjectedAgents;

        /// <summary>构造一份统计快照。</summary>
        public ProjectionTickStats(double milliseconds, int scannedAgents, int penetratingAgents, int projectedAgents)
        {
            Milliseconds = milliseconds;
            ScannedAgents = scannedAgents;
            PenetratingAgents = penetratingAgents;
            ProjectedAgents = projectedAgents;
        }
    }
}
