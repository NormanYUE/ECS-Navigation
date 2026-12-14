namespace Ember.Navigation
{
    /// <summary>
    /// 一个投影分块的工作描述：四列连续存储的组件基址 + 实体数。
    ///
    /// 地址统一用 <see cref="long"/> 存（池化在 <c>NativeArray</c> 里，跨线程安全），
    /// 行步长由框架 <c>ChunkColumn&lt;T&gt;.UnsafePtr</c> 的约定决定 = <c>sizeof(T)</c>。
    /// 缺失的可选列（<see cref="Ember.Core.LinearVelocity"/> / <see cref="Ember.Core.LocalToWorld"/>）
    /// 以 0 表示，投影时跳过对应写回，不要求所有原型都带可选组件。
    /// </summary>
    internal struct NavProjectionChunk
    {
        /// <summary><c>LocalTransform*</c> 基址（每 chunk 必有）。</summary>
        public long TransformsPtr;

        /// <summary><c>NavAgent*</c> 基址（每 chunk 必有）。</summary>
        public long AgentsPtr;

        /// <summary><c>LinearVelocity*</c> 基址；原配色原型缺失时为 0。</summary>
        public long VelocitiesPtr;

        /// <summary><c>LocalToWorld*</c> 基址；原配色原型缺失时为 0。</summary>
        public long MatricesPtr;

        /// <summary>该 chunk 内的实体行数。</summary>
        public int Count;
    }
}
