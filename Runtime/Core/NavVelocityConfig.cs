namespace Ember.Navigation
{
    /// <summary>
    /// 期望速度平滑配置（opt-in）。<see cref="SmoothingTime"/> 是指数平滑时间常数（秒），
    /// 使用 1-exp(-dt/tau) 保证不同 dt 下时间响应一致。
    /// </summary>
    public struct NavVelocityConfig
    {
        public bool Enabled;
        /// <summary>平滑时间常数（秒）；&lt;= 0 或非有限值退化为直通。</summary>
        public float SmoothingTime;

        public static NavVelocityConfig Default => new NavVelocityConfig
        {
            Enabled = false,
            SmoothingTime = 0.1f,
        };
    }
}
