# Ember Navigation 使用手册

Ember ECS 框架的导航包：导航网格烘焙、分层寻路与双层 ORCA 避障。

- 基于 Ember 的 Job 调度与 Burst，热路径零分配
- 距离场表述（一次烘焙支持任意代理半径：`distanceField[v] >= r` 即可行走）
- 2D / 3D 统一：地面走平面内二维求解，飞行走真三维

## 安装

`manifest.json` 里加依赖：

```json
"com.ember.navigation": "https://github.com/NormanYUE/ECS-Navigation.git"
```

依赖 `com.ember.ecs` 1.17.0、`com.ember.core` 2.3.2、`com.ember.collision` 1.2.2。

> **依赖与构建注意（0.8.2）**：本版同步 `com.ember.core` 2.3.2 与 `com.ember.collision` 1.2.2，并将 `.NET` 测试构建输出移至 Unity 忽略的 `dotnet~/tests/` 目录，导航运行时行为不变。上游性能修订中，生命周期事件须在所属 Ticker 执行后只读消费，不得跨 Tick 缓存或释放；接触索引由调用方单实例持有，每帧按需 `Rebuild`、用后 `Dispose`，并释放查询输出容器。

> **Unity 2022 在 Apple Silicon + CLT 27.0 上拉不下来**：UPM 辅助进程是 x86_64，
> 而新 CLT 的 `libxcrun` 只剩 arm64。装转发脚本或改用 Unity 6，详见仓库 issue。

## 接入

导航代理需要一组固定的组件，**创建时一次挂齐**（导航系统不中途增删组件）：

```csharp
var entity = world.CreateEntity();
world.AddComponent(entity, new LocalTransform(position, quaternion.identity, 1f));
world.AddComponent(entity, new LinearVelocity(float3.zero));   // Ember.Core
world.AddComponent(entity, new NavAgent(radius: 0.5f, maxSpeed: 3.5f, mode: NavAgentMode.Ground));
world.AddComponent(entity, new NavRequest { Target = target, Status = NavRequestStatus.None });
world.AddComponent(entity, new NavPathState());
world.AddComponent(entity, new NavDesiredVelocity());
```

系统组挂两个 ticker：

```csharp
manager.GetTicker(updateIdx).Register<NavSystemGroup>();          // 寻路：变步长
manager.GetTicker(fixedIdx).Register<NavAvoidanceSystemGroup>();  // 避障：定步长
manager.GetTicker(fixedIdx).Register<MotionSystemGroup>();        // 积分，须在避障之后
```

ORCA 的时间视界预测要求稳定步长，所以避障链跑定步长。积分用 `Ember.Core` 的
`MotionSystemGroup`；业务已有自己的积分系统时不注册它，自行接管即可。

三包组合（Ember.Core / Ember.Collision / Ember.Navigation）时，除导航系统组外，跨包管线的推荐顺序为
`MotionSystemGroup` → `TransformSystemGroup` → `CollisionSystemGroup`（采集 Job 生成 `BoundingVolume`）→
`SpatialSystemGroup` → `PresentationSystemGroup`；导航系统组仍按本节顺序接入各自 Ticker。

0.7.3 起，邻居网格由单个保序 Burst 作业建表，避让求解在它之后并行执行；投影也按 chunk 分块
并行检测与纠正。上面的 ticker 接入顺序没有变化 —— 投影仍必须注册在积分之后。

0.7.4 起，上次建表有效且网格布局与代理数不变时，邻居网格会逐行核验当前格归属。格归属全部相同时
跳过计数重建、前缀和与散布。格变化时差量维护计数，再保序重建前缀和与散布。布局或代理数变化时回退全量重建。
避障求解中，静止代理每帧仍参与邻居查询与障碍检测。只有速度与期望速度均为零、无静态约束且选中的邻居静止
并安全分离时，才跳过该 tick 冗余的 ORCA 求解并写回零速度。任一条件变化时同一 tick 恢复原求解路径。
这是内部优化，无公共 API 变动，接入顺序与默认行为不变，无须迁移。

0.7.5 起，网格由生产计数排序生成时，邻居查询整行一次扫描：同一行连续格占据连续区间，从首格起点扫到末格终点。遍历顺序与等距邻居的排序和旧逐格合同一致。公开查询签名不变，外部手工构造的网格仍走逐格兼容路径。快照收集改为主线程按 chunk 同步调用 Burst 复制函数，同一趟合并包围盒与最大半径，速度按 chunk 批量写回。这是内部优化，ORCA 数学、接入顺序与阈值不变，无须迁移。

`NavAvoidanceSystemGroup` 的最后一个是 `NavWallConstraintSystem`：积分前预测 `p + v·dt`，落点不可走
就清掉速度的法向分量、只留切向，位置不会写进墙里。裁剪后还会用同一套逐段判定复验切向与轴回退候选
（每条候选路径最多 4 段）：墙角处切向若撞上另一面墙，会改保留可走的单轴，而不是把撞墙切向直接放行。
自己逐个注册系统时，必须把它插在 **所有写速度的系统之后、积分之前**，否则等于没接 —— 位置照旧进墙，
只能靠事后投影拉回（抖动）。

### 投影（防穿墙）——兜底，**仍然要注册**

行程积分之后还要注册一个投影组：

```csharp
manager.GetTicker(fixedIdx).Register<NavProjectionGroup>();   // 必须在积分之后
```

**它现在是兜底，不是主防线**：积分前的 `NavWallConstraintSystem` 负责不让位置进墙；投影覆盖它管不到
的情形（速度约束没接上、传送、出生点落进墙里、烘焙变更）。

**纠正不会跨墙**：只沿距离场梯度给出的同侧方向逐体素外推（最多 3 步），每步要求候选体素未被占据；
走不到就**保持原位**并计入 `ProjectionTickStats.UnresolvedAgents`，绝不瞬移到墙另一侧。纠正成功时
连带清速度法向，并在同一 tick 写 `LocalToWorld`，避免渲染滞后一帧。`CrossedWallPrevented` 统计的是
「因占据体素挡住而拒绝外推」的次数 —— 这是免疫计数，不是问题计数。

**顺序不能省**：投影读的是积分后的位置。并进 `NavAvoidanceSystemGroup` 会在积分之前跑，
纠正完又被积分推回去，等于没做。

**代价**：稳态下穿透应为 0，投影只剩每代理一次体素判定的全量扫描（10k 单位此前基线为 2.1 ms，
峰值 2.4 ms，含旧纠正路径，仅作历史数据）。不注册投影时，速度约束管不到的情形没有兜底；
真关掉时请把这条写进你自己的文档。

## 平滑抵达与期望速度平滑（0.8.0，默认关闭）

两项配置都是 opt-in，默认关闭时保持旧行为。在 `NavConfig` 单例上开启：

```csharp
Entity configOwner = world.GetOrCreateSingleton<NavConfig>();
NavConfig config = world.GetComponent<NavConfig>(configOwner);

config.Arrival = NavArrivalConfig.Default;
config.Arrival.Enabled = true;
config.VelocitySmoothing = NavVelocityConfig.Default;
config.VelocitySmoothing.Enabled = true;

world.SetComponent(configOwner, config);
```

### 平滑抵达（`NavArrivalConfig`）

启用后，减速带与停止迟滞只作用于路径的**最后一个航点**；中间航点仍按 `NavConfig.ArriveRadius`
推进，终点判定半径改用 `StopRadius`。所有距离字段单位为米：

| 字段 | 默认 | 说明 |
| --- | --- | --- |
| `StopRadius` | 0.35 | 距终点 ≤ 该值即把期望速度置零并标记停止 |
| `ResumeRadius` | 0.7 | 停止后，距终点 > 该值才恢复运动（与 `StopRadius` 组成迟滞） |
| `SlowdownRadius` | 2.0 | 距终点 ≥ 该值为满速；`StopRadius`–`SlowdownRadius` 间按距离线性缩放速度 |
| `TeleportDistance` | 2.0 | 单 tick 位移超过 `max(TeleportDistance, 4 × MaxSpeed × dt + 0.001)` 判为传送 |

恢复后速度按同一 `StopRadius`–`SlowdownRadius` 区间缩放。半径在计算前会规整为有限非负值，并强制
`StopRadius <= ResumeRadius <= SlowdownRadius`。配置关闭时完全走原有终点到达逻辑。

### 期望速度平滑（`NavVelocityConfig`）

启用后在 `NavAgentSystem` 收集快照时、邻居网格建表与 ORCA 避障求解**之前**，对每代理的期望速度
做指数平滑：

`alpha = 1 - exp(-dt / SmoothingTime)`（`SmoothingTime` 单位秒，默认 `0.1`；`<= 0` 或非有限值退化为直通）

- 首次采样（历史尚未初始化）直接取目标；输出按代理 `MaxSpeed` 截断，不会超过速度上限。
- 目标近似为零或 `MaxSpeed <= 0` 时立即输出零并清空历史，避免停止后残留爬动。
- 平滑只改变送入 ORCA 的期望速度；实际 `LinearVelocity` 仍由避障、墙体约束与积分决定。

### 状态重置与限制

- 状态按实体存放在 `NavPathState.Arrival` 与 `NavDesiredVelocity.VelocityState`，无静态状态。
- `NavSteeringSystem` 在首次取得路径、终点签名（终点位置 + 航点数）变化或检测到传送时，重置抵达
  迟滞（`Stopped = false`）和期望速度平滑历史；离开最后航点阶段时也会清 `Stopped`。关闭
  `VelocitySmoothing` 时在路径代理写回时清空平滑历史。需手动重置时用 `NavArrivalMath.Reset` /
  `NavVelocityMath.Reset`。
- 自动重置与终点减速只覆盖 `NavSteeringSystem` 跟随非空路径的代理；直接写 `NavDesiredVelocity`
  的代理仍会经过 `NavAgentSystem` 平滑，但不会触发上述目标/传送自动重置，需要自行管理状态。
- 平滑抵达的停止是令期望速度为零，不是跳过下游系统；ORCA、墙体约束仍在运行，积分前实际速度
  仍可能被避障或约束改变。
- 终点签名只含终点位置与航点数：重新寻路得到同终点、同航点数时可能不会触发自动重置（除非被
  判为传送）。若需要精确控制，请手动调用 `Reset`。

## 烘焙

**离线**：编辑器窗口 `Ember/Navigation/烘焙窗口`（随包的 `Editor/` 程序集提供）。烘焙在 Play 模式进行 ——
碰撞体在 ECS 世界里，编辑模式没有那个世界。产物存成 `NavBakedAsset`。

**运行时**：

```csharp
using var workspace = new NavRuntimeBakeWorkspace();
var colliders = new NativeArray<NavBakeCollider>(capacity, Allocator.Temp);

int count = NavRuntimeBake.GatherColliders(world, staticOnly: true,
    (NavBakeCollider*)colliders.GetUnsafePtr(), colliders.Length);

NavRuntimeBake.BakeAndLoad(world, input, (NavBakeCollider*)colliders.GetUnsafePtr(), count,
    vertexPool, vertexPoolLength, workspace);
```

**只烘焙静态碰撞体**：动态障碍进烘焙会把会动的东西固化进距离场，
它们由 `NavDynamicObstacleSystem` 局部失效处理。

烘焙参数要与 `NavConfig` 对齐 —— 两处不一致会让运行期求解器按错误的连通度展开邻居。

## 导航标注

场景里挂 `NavAnnotationVolume`，圈出轴对齐世界 AABB：

| 模式 | 作用 |
| --- | --- |
| `ForceWalkable` | 覆盖距离场的不可走判定 |
| `ForceBlocked` | 强制阻挡 |
| `None` | 只改代价乘数（0.5 快，3 慢） |

范围只取位置不取旋转 —— `Aabb` 本身是轴对齐语义，需要斜置区域时叠几个轴对齐块。

## 运行时查询

流场梯度可直接查，不必等寻路：

```csharp
if (world.TryGetNavWorld(out var nav) && nav.IsReady)
{
    // 体素级查询
    bool walkable = nav.IsWalkable(voxel, agentRadius);
    int region = nav.RegionAt(voxel);
    bool blocked = nav.IsOccupied(voxel);

    // 流场梯度：播种 / 推进 / 查询三处必须传同一个净空半径
    nav.SeedFlowSlot(ref slot, targetVoxel, nav.Generation, agentRadius);
    nav.StepFlowSlot(ref slot, popBudget, agentRadius);
    if (nav.TryGetFlowNext(ref slot, worldPosition, out var next, agentRadius))
    {
        // next = 下一步落点（体素中心）
    }

    // 自己写 Burst 采样作业时才需要这个：同一个等级，别自己再算一遍
    var state = nav.StateSnapshot;
    int requiredLevel = NavWorldView.RequiredLevelFor(
        agentRadius, state.DistanceBits, state.MaxBakeRadius);
}
```

## 调参（NavConfig 单例）

| 字段 | 说明 |
| --- | --- |
| `Dimension` | XY / XZ 为 2D，XYZ 为 3D |
| `VoxelSize` | 体素边长（米），初步 0.25–0.5，须实机校准 |
| `MaxBakeRadius` | 烘焙支持的最大代理半径，距离场满量程 |
| `RequestBudgetPerFrame` / `RequestBudgetMs` | 双限预算：数量与时间，先到为准 |
| `TimeHorizon` / `TimeHorizonObst` | ORCA 时间视界（代理间 / 静态障碍） |
| `MaxNeighbors` | 每代理参与 ORCA 的最大邻居数 |
| `FlowFieldCacheSize` / `FlowFieldPopBudget` | 流场缓存槽位数与每帧总弹出预算 |
| `FlowClearanceRadius` | 流场建场 / 查询的净空半径（米）。0 = 只看占据（默认）；设成代理半径才与 `IsWalkable` 同口径 |
| `ArriveRadius` / `LookAheadDistance` | 路径跟随的到达半径与前瞻距离（米） |
| `Arrival` | 平滑抵达配置（`NavArrivalConfig`，默认关闭）；见「平滑抵达与期望速度平滑」 |
| `VelocitySmoothing` | 期望速度平滑配置（`NavVelocityConfig`，默认关闭）；见同名章节 |

## 已知边界

- **系统层与 Job 层未在 CLI 下验证** —— 依赖 Unity 运行时，需在 Unity Test Runner 中执行。
  算法内核有纯逻辑测试覆盖。
- 距离场求解当前按 8 位等级解释；16 位需要先把求解器的等级宽度参数化。
- `NavHpaPathfinder` 的 `LastStatus` / `DebugLastSegment*` 是静态状态，
  多 World 并行时会互相覆盖；并行化前需要搬进 `Context`。
- 编辑器工具（烘焙窗口、标注体编辑、网格可视化）以 `Editor/Ember.Navigation.Editor.dll` 随包提供，
  无需手动拷贝源码。
- **blob 格式 v4 起簇段是紧凑编码**：簇数 ≤ 65535 时门户 / 边的簇下标按 16 位落盘
  （门户 12 → 10 B、边 20 → 16 B），加载时展开回原生 `NavPortal` / `NavClusterEdge`，
  运行期结构与 API 不娈。读 v3 旧文件仍支持（按 32 位旧布局展开）；想拿到紧凑段的好处需重新烘焙。
  体素下标不降位（可能超过 65535）。

## 说明

- 版本号使用纯 `a.b.c`。
- 仓库根即包根（`package.json` / `Runtime/` / `Editor/` / `tests/` 都在根），以源码形式发布；
  `dotnet~/`、`docs~/`、`Libs~/` 是开发用目录，`~` 后缀让 Unity 忽略导入。
