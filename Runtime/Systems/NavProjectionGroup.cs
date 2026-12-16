namespace Ember.Navigation
{
    /// <summary>
    /// 位置投影系统组：只含 <see cref="NavProjectionSystem"/>，把它的注册位置固定下来。
    ///
    /// <b>它是兜底，不是主防线</b>：积分前的 <see cref="NavWallConstraintSystem"/> 负责不让位置
    /// 写进墙里；本组覆盖它管不到的情形（速度约束没接上、传送、出生点、烘焙变更）。
    ///
    /// <b>为什么单独成组</b>：投影必须在<b>积分之后</b>跑（代理位置已更新）。放在
    /// <see cref="NavAvoidanceSystemGroup"/> 里会在积分之前 —— 纠正的是上一帧的穿透，
    /// 积分之后又能被推回去，等于白做。注册顺序在这里不是风格问题，是语义问题。
    /// <code>
    /// manager.GetTicker(fixedIdx).Register&lt;NavAvoidanceSystemGroup&gt;();
    /// manager.GetTicker(fixedIdx).Register&lt;MotionSystemGroup&gt;();   // 积分
    /// manager.GetTicker(fixedIdx).Register&lt;NavProjectionGroup&gt;();   // 投影，必须在积分之后
    /// </code>
    ///
    /// <b>不注册 = 速度约束管不到的情形没有兜底</b>：ORCA 是软约束，被挤进墙里的代理不会自己出来，
    /// 且起点不可走时寻路直接失败、不重试 —— 实测 10k 单位、关闭投影后穿墙率随时间单调累积
    /// （4.2% → 30.9% → 38.3%，见 docs~/measurements/nav-projection-baseline.md）。
    /// 需要关掉时不要注册本组，并把这一条写进你自己的文档。
    /// </summary>
    public sealed class NavProjectionGroup : SystemGroup
    {
        // 框架将基类无参 Configure 标记 Obsolete 以强制显式重写（未来大版本改为 abstract）；
        // 重写 Obsolete 成员触发 CS0672，此处属框架过渡期的预期用法，抑制之。
#pragma warning disable CS0672
        public override void Configure(SystemTicker ticker)
#pragma warning restore CS0672
        {
            ticker.Register<NavProjectionSystem>();
        }
    }
}
