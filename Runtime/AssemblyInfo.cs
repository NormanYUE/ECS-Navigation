using Ember;

// 显式 Burst 策略：导航避障 / 寻路 Job 要求生成 Burst 调度器。
// Unity.Burst 不可用或调度器无法解析时在编译期 / BuildAccess 显式失败，绝不静默回退托管调度。
[assembly: EmberJobCompilation(EmberJobCompilationMode.Burst)]

// 内部接缝：BakeDistanceField 的「显式 slab 数」重载与 slab 切分几何
// 只对测试程序集可见 —— 串行 / 并行逐位等价性对拍需要能直接指定 slab 数。
[assembly: System.Runtime.CompilerServices.InternalsVisibleTo("Ember.Navigation.Tests")]
