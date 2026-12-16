namespace Ember.Navigation
{
    /// <summary>
    /// 单个分块处理后的独占统计；主线程 <c>Complete</c> 后逐块归并到
    /// <see cref="ProjectionTickStats"/> 口径的计数里。
    /// </summary>
    internal struct NavProjectionChunkResult
    {
        public int Scanned;
        public int Penetrating;
        public int Projected;
        public int Unresolved;
        public int CrossedWallPrevented;
    }
}
