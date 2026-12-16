using Ember.Core;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 投影的纯 chunk 处理函数：不碰 World / 托管状态，主线程与 Burst Job 共用同一份逻辑。
    ///
    /// 语义与串行版逐条对齐：扫描计数在网格界外判定之前累加，可走/穿透/纠正/未解决/
    /// 跨墙拦截的判定顺序不变，可选列（速度 / 世界矩阵）缺失时只跳过对应写回。
    /// 每个 chunk 的实体列由调用方保证互不重叠，因此 Job 并行写回无数据竞争。
    /// </summary>
    internal static unsafe class NavProjectionChunkProcessor
    {
        public static NavProjectionChunkResult ProcessChunk(
            in NavGrid grid,
            byte* occupancy,
            byte* distance8,
            ushort* distance16,
            byte distanceBits,
            float maxBakeRadius,
            in NavProjectionChunk chunk)
        {
            var result = new NavProjectionChunkResult();
            int count = chunk.Count;
            if (count <= 0) return result;

            LocalTransform* transforms = (LocalTransform*)chunk.TransformsPtr;
            NavAgent* agents = (NavAgent*)chunk.AgentsPtr;
            LinearVelocity* velocities = (LinearVelocity*)chunk.VelocitiesPtr;
            LocalToWorld* matrices = (LocalToWorld*)chunk.MatricesPtr;

            for (int row = 0; row < count; row++)
            {
                result.Scanned++;

                float3 position = transforms[row].Position;
                float radius = agents[row].Radius;

                // 网格外的代理不纠正（与旧行为一致）：界外没有「同侧」可言，
                // 逐体素外推也无处可去。挡界外是速度约束（NavWallConstraintSystem）的活。
                int3 voxel = grid.WorldToVoxelOnGrid(position);
                if (!grid.IsInside(voxel)) continue;

                int required = NavWorldView.RequiredLevelFor(radius, distanceBits, maxBakeRadius);
                if (NavProjectionSystem.IsWalkableRaw(
                        in grid, occupancy, distance8, distance16, voxel, required)) continue;

                result.Penetrating++;

                // 同侧外推：只沿梯度方向逐体素走，撞上占据体素/边界就停 —— 不跨墙。
                float3 exit = NavWallMath.ExitDirection(
                    in grid, occupancy, distance8, distance16, voxel, position, required);

                if (!NavWallMath.TryStepToWalkable(
                        in grid, occupancy, distance8, distance16, voxel, exit, required,
                        NavWallMath.MaxExitSteps, out int3 target, out bool blockedByObstacle))
                {
                    result.Unresolved++;
                    if (blockedByObstacle) result.CrossedWallPrevented++;
                    continue;
                }

                float3 projectedPosition = NavProjectionSystem.ProjectOntoGridAxes(
                    position, grid.VoxelToWorld(target), in grid);

                // 复验：外推目标的可走性是按体素判的，写回的位置还要能落回同一体素
                // （第三个轴保留原值，理论上不会变，但不赌）。不通过就保持原位。
                int3 verify = grid.WorldToVoxelOnGrid(projectedPosition);
                if (!grid.IsInside(verify)
                    || !NavProjectionSystem.IsWalkableRaw(
                        in grid, occupancy, distance8, distance16, verify, required))
                {
                    result.Unresolved++;
                    continue;
                }

                transforms[row].Position = projectedPosition;
                result.Projected++;

                // 连带清速度法向（留切向），否则下一帧原样顶回去。
                if (velocities != null)
                    velocities[row].Value = NavWallMath.RemoveNormal(
                        velocities[row].Value,
                        NavWallMath.QuantizeDirection(exit, in grid));

                // 同 tick 写世界矩阵：只写 LocalTransform 的话渲染会滞后一帧。
                if (matrices != null)
                    matrices[row].Value.c3 = new float4(projectedPosition, 1f);
            }

            return result;
        }
    }
}
