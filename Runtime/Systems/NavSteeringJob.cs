using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 路径跟随作业（每个代理一次并行执行）：推进航点并算出期望速度。
    /// 启用平滑抵达时只在最后一个航点应用减速带与停止迟滞；中间航点保持原推进。
    /// 每个代理只碰自己的元素与只读的航点数组，无竞争，结果与调度顺序无关。
    /// </summary>
    [BurstCompile(OptimizeFor = OptimizeFor.Performance)]
    public struct NavSteeringJob : IJobParallelFor
    {
        public NativeArray<NavSteeringAgent> Agents;

        public void Execute(int index)
        {
            unsafe
            {
                NavSteeringAgent agent = Agents[index];
                NavArrivalConfig arrivalConfig = agent.ArrivalConfig;
                float3* waypoints = (float3*)agent.WaypointPtr;
                bool resetVelocity = false;
                bool tracking = agent.DetectRetarget || arrivalConfig.Enabled;

                if (tracking && agent.WaypointCount > 0 && waypoints != null)
                {
                    float3 finalTarget = waypoints[agent.WaypointCount - 1];
                    int hash = NavArrivalMath.TargetHash(finalTarget, agent.WaypointCount);
                    NavArrivalState state = agent.ArrivalState;
                    if (!state.HasTarget)
                    {
                        state.HasTarget = true;
                        state.TargetHash = hash;
                        state.Stopped = false;
                        state.LastPosition = agent.Position;
                        resetVelocity = true;
                    }
                    else
                    {
                        float threshold = NavArrivalMath.TeleportThreshold(
                            arrivalConfig.TeleportDistance, agent.Speed, agent.DeltaTime);
                        bool targetChanged = state.TargetHash != hash;
                        bool teleported = math.distancesq(agent.Position, state.LastPosition) > threshold * threshold;
                        if (targetChanged || teleported)
                        {
                            state.TargetHash = hash;
                            state.Stopped = false;
                            resetVelocity = true;
                        }
                        state.LastPosition = agent.Position;
                    }
                    agent.ArrivalState = state;
                }

                int currentIndex = agent.CurrentIndex;
                float3 desired;
                if (arrivalConfig.Enabled)
                {
                    NavArrivalMath.SanitizeRadii(in arrivalConfig, out float stopRadius,
                        out float resumeRadius, out float slowdownRadius);
                    bool active = NavPathFollower.Step(
                        waypoints,
                        agent.WaypointCount,
                        agent.Position,
                        agent.Speed,
                        agent.ArriveRadius,
                        stopRadius,
                        agent.LookAheadDistance,
                        ref currentIndex,
                        out desired);

                    if (waypoints != null && agent.WaypointCount > 0 &&
                        currentIndex >= agent.WaypointCount - 1)
                    {
                        float3 finalTarget = waypoints[agent.WaypointCount - 1];
                        float distance = math.distance(agent.Position, finalTarget);
                        float scale = NavArrivalMath.EvaluateSpeedScale(
                            distance, ref agent.ArrivalState, in arrivalConfig);
                        if (agent.ArrivalState.Stopped)
                        {
                            desired = float3.zero;
                        }
                        else if (active)
                        {
                            desired *= scale;
                            // 最后航点：限制单步前进不超过到终点距离，避免大步长越过目标往复。
                            if (math.isfinite(agent.DeltaTime) && agent.DeltaTime > 0f && distance > 0f)
                            {
                                float stepLimit = distance / agent.DeltaTime;
                                float desiredSq = math.lengthsq(desired);
                                if (desiredSq > stepLimit * stepLimit)
                                    desired *= stepLimit * math.rsqrt(desiredSq);
                            }
                        }
                    }
                    else
                    {
                        agent.ArrivalState.Stopped = false;
                    }
                }
                else
                {
                    NavPathFollower.Step(
                        waypoints,
                        agent.WaypointCount,
                        agent.Position,
                        agent.Speed,
                        agent.ArriveRadius,
                        agent.LookAheadDistance,
                        ref currentIndex,
                        out desired);
                }

                agent.CurrentIndex = currentIndex;
                agent.DesiredVelocity = desired;
                agent.ResetVelocitySmoothing = resetVelocity;
                Agents[index] = agent;
            }
        }
    }
}
