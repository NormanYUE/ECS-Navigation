using Unity.Mathematics;

namespace Ember.Navigation
{
    /// <summary>每实体的平滑抵达迟滞状态（存放在 NavPathState 内）。</summary>
    public struct NavArrivalState
    {
        public float3 LastPosition;
        public int TargetHash;
        public bool HasTarget;
        public bool Stopped;
    }
}
