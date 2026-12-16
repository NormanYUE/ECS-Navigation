using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 投影并行作业：每个 chunk 一个任务，各自只写本 chunk 的组件列与结果槽。
    /// 网格与距离场指针本 tick 有效，内部只调用纯函数，不访问 World / 托管方法。
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance)]
    internal unsafe struct NavProjectionJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<NavProjectionChunk> Chunks;
        public NativeArray<NavProjectionChunkResult> Results;

        public NavGrid Grid;

        [NativeDisableUnsafePtrRestriction] public long OccupancyPtr;
        [NativeDisableUnsafePtrRestriction] public long Distance8Ptr;
        [NativeDisableUnsafePtrRestriction] public long Distance16Ptr;

        public byte DistanceBits;
        public float MaxBakeRadius;

        public void Execute(int index)
        {
            NavProjectionChunk chunk = Chunks[index];
            NavGrid grid = Grid;
            Results[index] = NavProjectionChunkProcessor.ProcessChunk(
                in grid,
                (byte*)OccupancyPtr,
                (byte*)Distance8Ptr,
                (ushort*)Distance16Ptr,
                DistanceBits,
                MaxBakeRadius,
                in chunk);
        }
    }
}
