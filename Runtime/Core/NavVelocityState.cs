using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>每实体的期望速度平滑历史（存放在 NavDesiredVelocity 内）。</summary>
    public struct NavVelocityState
    {
        public float3 Value;
        public bool Initialized;
    }
}
