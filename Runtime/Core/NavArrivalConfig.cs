namespace Ember.Navigation
{
    /// <summary>
    /// 平滑抵达配置（opt-in）。<see cref="Enabled"/> 默认 false，关闭时完全走旧路径行为。
    /// 终点减速带从 <see cref="SlowdownRadius"/> 到 <see cref="StopRadius"/> 线性降速；
    /// 停止/恢复用独立半径形成迟滞，避免停在边界来回抖。
    /// </summary>
    public struct NavArrivalConfig
    {
        public bool Enabled;
        /// <summary>进入该距离即停止（期望速度归零）。</summary>
        public float StopRadius;
        /// <summary>已停止后，距离超过该值才恢复运动。</summary>
        public float ResumeRadius;
        /// <summary>距离不小于该值时为满速，带内线性降速。</summary>
        public float SlowdownRadius;
        /// <summary>单 tick 位移超过该阈值（同时不低于速度×dt 的数倍）视为传送并重置迟滞。</summary>
        public float TeleportDistance;

        public static NavArrivalConfig Default => new NavArrivalConfig
        {
            Enabled = false,
            StopRadius = 0.35f,
            ResumeRadius = 0.7f,
            SlowdownRadius = 2f,
            TeleportDistance = 2f,
        };
    }
}
