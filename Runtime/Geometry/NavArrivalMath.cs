using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 平滑抵达纯数学（无状态，Burst 兼容，无托管分配）。
    /// 供标准导航管线与自定义流场/移动代码共用；状态由调用方按实体持有。
    /// </summary>
    public static class NavArrivalMath
    {
        private const float Epsilon = 1e-6f;

        /// <summary>由终点位置与航点数构造稳定的目标签名，用于检测重新指定目标。</summary>
        public static int TargetHash(float3 finalTarget, int waypointCount)
        {
            uint hash = 2166136261u;
            hash = (hash ^ (uint)math.asint(finalTarget.x)) * 16777619u;
            hash = (hash ^ (uint)math.asint(finalTarget.y)) * 16777619u;
            hash = (hash ^ (uint)math.asint(finalTarget.z)) * 16777619u;
            hash = (hash ^ (uint)waypointCount) * 16777619u;
            return (int)hash;
        }

        /// <summary>清空实体的抵达迟滞状态（重新指定目标/传送/业务显式重置）。</summary>
        public static void Reset(ref NavArrivalState state)
        {
            state = default;
        }

        /// <summary>清空路径组件内的抵达迟滞状态。</summary>
        public static void Reset(ref NavPathState state)
        {
            Reset(ref state.Arrival);
        }

        /// <summary>把半径配置规整为有限的非负值，并保证 Stop &lt;= Resume &lt;= Slowdown。</summary>
        public static void SanitizeRadii(in NavArrivalConfig config,
            out float stopRadius, out float resumeRadius, out float slowdownRadius)
        {
            stopRadius = SanitizeNonNegative(config.StopRadius, 0f);
            resumeRadius = SanitizeNonNegative(config.ResumeRadius, stopRadius);
            if (resumeRadius < stopRadius) resumeRadius = stopRadius;
            slowdownRadius = SanitizeNonNegative(config.SlowdownRadius, resumeRadius);
            if (slowdownRadius < resumeRadius) slowdownRadius = resumeRadius;
        }

        /// <summary>计算传送判定阈值：显式距离与单 tick 可能位移取大者。</summary>
        public static float TeleportThreshold(float configuredDistance, float maxSpeed, float deltaTime)
        {
            float configured = math.isfinite(configuredDistance) && configuredDistance > 0f
                ? configuredDistance
                : 2f;
            float speed = math.isfinite(maxSpeed) && maxSpeed > 0f ? maxSpeed : 0f;
            float dt = math.isfinite(deltaTime) && deltaTime > 0f ? deltaTime : 0f;
            return math.max(configured, speed * dt * 4f + 1e-3f);
        }

        /// <summary>
        /// 评估终点距离对应的速度比例（0..1），并原地更新停止迟滞状态（<see cref="NavArrivalState.Stopped"/>）。
        /// 距终点 &lt;= StopRadius 立即停止；停止后须超过 ResumeRadius 才恢复；
        /// 运动时在 StopRadius 外按 distance / SlowdownRadius 降速（到达前保持非零速度，
        /// 避免直线单位无限趋近停止半径而永不锁住 Stopped）；到 SlowdownRadius 渐近满速。
        /// 配置关闭时直通返回 1。
        /// </summary>
        public static float EvaluateSpeedScale(float distance, ref NavArrivalState state, in NavArrivalConfig config)
        {
            if (!config.Enabled) return 1f;
            if (!math.isfinite(distance))
            {
                state.Stopped = true;
                return 0f;
            }

            SanitizeRadii(in config, out float stopRadius, out float resumeRadius, out float slowdownRadius);
            float d = math.max(distance, 0f);

            if (state.Stopped)
            {
                if (d > resumeRadius) state.Stopped = false;
                else return 0f;
            }
            else if (d <= stopRadius)
            {
                state.Stopped = true;
                return 0f;
            }

            if (d >= slowdownRadius) return 1f;
            if (slowdownRadius <= Epsilon) return 1f;
            return math.saturate(d / slowdownRadius);
        }

        private static float SanitizeNonNegative(float value, float fallback)
        {
            if (!math.isfinite(value) || value < 0f) return fallback;
            return value;
        }
    }
}
