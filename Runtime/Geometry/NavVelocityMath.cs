using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>
    /// 期望速度平滑纯数学（无状态，Burst 兼容，无托管分配）。
    /// 指数平滑按 dt 归一（1 - exp(-dt/tau)），输出始终受速度上限约束；
    /// 零目标立即清零历史，停止时不残留爬动。
    /// </summary>
    public static class NavVelocityMath
    {
        private const float ZeroSq = 1e-12f;
        private const float Epsilon = 1e-6f;

        /// <summary>清空实体的速度平滑历史（重新指定目标/传送/显式重置）。</summary>
        public static void Reset(ref NavVelocityState state)
        {
            state = default;
        }

        /// <summary>清空期望速度组件里的平滑历史。</summary>
        public static void Reset(ref NavDesiredVelocity state)
        {
            Reset(ref state.VelocityState);
        }

        /// <summary>给定 dt 与时间常数返回指数平滑系数（非法参数返回 0）。</summary>
        public static float ComputeAlpha(float deltaTime, float smoothingTime)
        {
            if (!math.isfinite(deltaTime) || deltaTime <= 0f) return 0f;
            if (!math.isfinite(smoothingTime) || smoothingTime <= 0f) return 1f;
            return math.saturate(1f - math.exp(-deltaTime / smoothingTime));
        }

        /// <summary>
        /// 向 <paramref name="target"/> 平滑一步并返回本帧可用期望速度。
        /// 首次调用/历史失效时立即取目标；配置关闭、平滑时间 &lt;= 0 时直通（仅截速度上限）；
        /// dt &lt;= 0 或非有限时保持历史不变（首次仍初始化）；目标为零或上限为 0 时输出零并清历史。
        /// </summary>
        public static float3 Smooth(float3 target, float deltaTime, in NavVelocityConfig config,
            float maxSpeed, ref NavVelocityState state)
        {
            float cap = math.isfinite(maxSpeed) && maxSpeed > 0f ? maxSpeed : 0f;
            float3 cleanTarget = math.all(math.isfinite(target)) ? target : float3.zero;
            bool zeroTarget = math.lengthsq(cleanTarget) <= ZeroSq;
            float3 clampedTarget = zeroTarget ? float3.zero : ClampLength(cleanTarget, cap);

            if (!config.Enabled)
            {
                state.Value = clampedTarget;
                state.Initialized = true;
                return clampedTarget;
            }

            if (!state.Initialized || !math.all(math.isfinite(state.Value)))
            {
                state.Value = zeroTarget ? float3.zero : clampedTarget;
                state.Initialized = true;
                return state.Value;
            }

            if (zeroTarget || cap <= 0f)
            {
                state.Value = float3.zero;
                return float3.zero;
            }

            float tau = config.SmoothingTime;
            if (!math.isfinite(tau) || tau <= 0f)
            {
                state.Value = clampedTarget;
                return state.Value;
            }

            if (!math.isfinite(deltaTime) || deltaTime <= 0f)
            {
                state.Value = ClampLength(state.Value, cap);
                return state.Value;
            }

            float alpha = ComputeAlpha(deltaTime, tau);
            if (alpha >= 1f - Epsilon)
            {
                state.Value = clampedTarget;
                return state.Value;
            }

            float3 value = ClampLength(math.lerp(state.Value, clampedTarget, alpha), cap);
            if (!math.all(math.isfinite(value))) value = float3.zero;
            state.Value = value;
            return value;
        }

        private static float3 ClampLength(float3 value, float maxLength)
        {
            if (maxLength <= 0f) return float3.zero;
            float lengthSq = math.lengthsq(value);
            if (!math.isfinite(lengthSq) || lengthSq <= ZeroSq) return float3.zero;
            if (lengthSq <= maxLength * maxLength) return value;
            return value * (maxLength * math.rsqrt(lengthSq));
        }
    }
}
