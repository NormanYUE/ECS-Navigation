# Changelog

All notable changes to Ember Navigation.

[English](CHANGELOG_EN.md)

## [0.8.2] — 2026-12-16 — 测试构建输出移出 Unity 可见包目录

### Fixed

- **Unity 不可变包缺 `.meta` 警告**：新增 `tests/Directory.Build.props` 将 `.NET` 测试工程的 `bin` / `obj` 输出重定向到被 Unity 忽略的 `dotnet~/tests/Ember.Navigation.Tests/` 目录，并在运行时工程排除 `tests/**` 防止测试生成源码被默认通配编入运行库；清理旧产物后 Unity 不再为包内 `tests/Ember.Navigation.Tests/bin` 与 `obj` 中缺少 `.meta` 的文件发出警告。

### Changed

- **依赖更新**：同步精确依赖为 `com.ember.core` 2.3.2、`com.ember.collision` 1.2.2；`com.ember.ecs` 保持 1.17.0。本版本导航运行时、公开 API 与默认行为不变。

## [0.8.1] — 2026-12-16 — 同步依赖版本

### Changed

- 同步精确依赖为 `com.ember.core` 2.3.1、`com.ember.collision` 1.2.1；`com.ember.ecs` 保持 1.17.0。本版本仅同步依赖，导航运行时、公开 API 与默认行为不变。

### Notes

- 上游性能注意事项：生命周期事件按 Tick 只读消费且不得释放或跨 Tick 缓存（Core）；接触索引单实例持有、按需 `Rebuild`、用后 `Dispose` 且查询输出由调用方释放（Collision）。

## [0.8.0] — 2026-12-16 — 平滑抵达与期望速度平滑

### Added

- **平滑抵达**（`NavArrivalConfig` / `NavArrivalMath`）：默认关闭（`Enabled = false`）。启用后只对路径终点生效：进入 `StopRadius`（默认 0.35 米）时期望速度归零并停止，停止后超过 `ResumeRadius`（默认 0.7 米）才恢复；`StopRadius`–`SlowdownRadius`（默认 2.0 米）之间线性降速。`TeleportDistance`（默认 2 米）与 `4 × MaxSpeed × dt + 0.001` 取大者判定传送并重置状态。中间航点仍按 `NavConfig.ArriveRadius` 推进。
- **期望速度平滑**（`NavVelocityConfig` / `NavVelocityMath`）：默认关闭（`Enabled = false`）。启用后在 `NavAgentSystem` 收集快照、ORCA 避障前按 `1 - exp(-dt / SmoothingTime)` 指数平滑期望速度，`SmoothingTime` 单位秒、默认 `0.1`；输出限制在代理 `MaxSpeed` 内，零目标立即清零历史。平滑作用于期望速度，不改变避障后的实际速度语义。
- **每实体状态与重置**（`NavPathState.Arrival` / `NavDesiredVelocity.VelocityState`）：首次取得路径、终点签名（终点位置 + 航点数）变化或检测到传送时重置抵达迟滞与平滑历史；关闭平滑时在路径代理写回时清空平滑历史。提供 `NavArrivalMath.Reset` / `NavVelocityMath.Reset` 供自定义代码显式重置。
- **`NavPathFollower.Step` 重载**：新增独立终点到达半径参数，中间航点行为不变。

### Changed

- 依赖更新为 `com.ember.core` 2.3.0、`com.ember.collision` 1.2.0；`com.ember.ecs` 保持 1.17.0。

### Notes

- 两项新配置均为 opt-in，默认关闭时保持旧行为；仅作用于 `NavSteeringSystem` / `NavAgentSystem` 管线中的代理。本版本未做性能跑分，不附性能或样例验证数据。

## [0.7.7] — 依赖更新

### Changed

- 依赖更新为 `com.ember.core` 2.2.0 与 `com.ember.collision` 1.1.0；`com.ember.ecs` 仍为 1.17.0。**本包源码未变** —— 提升版本只为让依赖链上的精确版本一致：UPM 按精确版本解析，上游包移动后本包必须跟随。

### Notes

- 无 API 变化、无行为变化（Navigation 自身运行时代码零改动），现有接入无须迁移。
- 本版本未做性能跑分，不附任何估算数字。

## [0.7.6] — 依赖更新

### Changed

- 依赖更新为 `com.ember.core` 2.1.12 与 `com.ember.collision` 1.0.21。**本包源码未变** ——
  Core 2.1.12 修复运动积分双速度块并发覆盖、表现层槽位泄漏、空间树插入不打戳与
  同步系统查询掩码四个缺陷，并含空间索引批量维护与表现层按槽变化同步两项内部优化；
  提升版本只为让依赖链上的精确版本一致 —— UPM 按精确版本解析，上游包移动后本包必须跟随。

### Notes

- 无 API 变化、无行为变化（Navigation 自身运行时代码零改动），现有接入无须迁移。
- 本版本未做性能跑分，不附任何估算数字。

## [0.7.5] — 整行紧凑邻居扫描与快照收集回写

### Changed

- **邻居网格整行紧凑扫描**（`NavNeighborGrid`）：网格由生产 `Build`/`Refresh` 计数排序生成时，同一行连续格在 `SortedAgents` 中占据连续区间，整行从首格起点到末格终点一次扫描，不再逐格读取区间。遍历顺序、候选判据与等距邻居的插入顺序和旧逐格合同一致。公开查询签名不变；外部手工构造的网格仍走逐格兼容路径（`NavAgentJob.CompactGrid` 默认 0）。扫描半径的取整与夹取改为先比较后截断，超大邻居距离不再发生整型溢出。
- **快照收集与速度回写**（`NavAgentSnapshot`、`NavAgentSystem`）：主线程按 chunk 同步调用无状态 Burst 复制函数，收集位置、速度、期望速度、半径等列，并在同一趟合并包围盒与最大半径；速度按 chunk 批量写回。结果与旧逐行实现位级一致。

### Notes

- 内部优化，无新增公共 API。ORCA 数学、接入顺序、阈值与依赖均不变，现有接入无须迁移。

## [0.7.4] — 邻居网格增量刷新与静止代理求解跳过

### Changed

- **邻居网格增量刷新**（`NavNeighborGrid.Refresh` / `NavNeighborGridBuildJob`）：上次建表有效且网格布局与代理数均未变化时，逐行按当前位置重算并比较格归属。全部相同时跳过格计数清零、前缀和与散布。有变化时对移出格与新格差量调整计数，再稳定重建前缀和与散布，保持原有保序语义。布局或代理数变化、工作区重分配、空世界或缺少配置时回到全量 `Build`。重建结果与同输入全量建表位级一致。
- **静止代理跳过冗余 ORCA 求解**（`NavAgentSleepMath`）：静止代理仍留在邻居网格中，每帧继续参与邻居查询与障碍检测。仅当实际速度与期望速度均为零、未产生静态约束线，且选中的邻居全部精确静止并安全分离时，跳过该 tick 的约束构建与线性规划并写回零速度。邻居计数照常记录。任一条件变化时同一 tick 回退原求解路径。

### Notes

- 内部性能优化，无新增公共 API，默认行为、系统顺序与参数不变，无新增依赖，现有接入无须迁移。

## [0.7.3] — 保序网格建表与并行投影

### Changed

- **`NavAgentSystem`**：邻居网格建表改由单个保序的 Burst `IJob`（`NavNeighborGridBuildJob`）执行；
  依赖它的 `NavAgentJob` 仍按代理并行求解，两个作业在同一次 `OnTick` 内按依赖链完成。建表语义保持
  保序（同格内按代理下标升序、格计数与散布结果与旧版一致）。收集快照时按 chunk 直接取列指针，
  并在同一趟里合并包围盒与最大半径。
- **动态增员的容量安全**：`m_CellIndices` 随代理容量一起扩容（不再与网格分配绑定），避免网格大小
  未变而代理增加时越界；网格工作区改为几何增长，减少包围盒微增触发的重分配。
- **`NavProjectionSystem`**：检测与纠正改为 Burst 分块并行（`NavProjectionJob`，每 chunk 一个任务），
  同一 tick 内 `Complete` 后由主线程汇总逐块统计。保持原有行为：可选组件
  `LinearVelocity` / `LocalToWorld` 按原型存在与否写回、只沿同侧外推不跨墙、投影仍是积分后的兜底；
  系统顺序与默认参数不变。

### Notes

- 无 API 与默认值变动，无新增公共 API 或依赖；原有接入方式仍可用，无需迁移。逐个注册系统的业务
  仍需保证 `NavProjectionGroup` 在积分之后。

## [0.7.2] — 墙角裁剪复验

### Fixed

- **`NavWallMath.ClipVelocity` 复验裁剪后的路径**：清掉主轴法向后，切向仍可能撞上另一面墙（L 形/方块拐角）。
  现在主路径与候选复验共用同一逐段判定，切向不通时从原始受限速度按轴回退，并在 3D 双轴墙中保留仅剩的
  可走单轴；每条候选路径最多 4 段。修复了代理在墙角被写入不可走体素、随后被投影 0.3–0.8 m 拉回的抖动。
- `NavWallConstraintSystem` / `NavWallMath` 的成本与预测范围说明同步为“每条候选路径最多四段”。

## [0.7.1] — 更新框架依赖

- 依赖更新为 `com.ember.ecs` 1.17.0、`com.ember.core` 2.1.11、`com.ember.collision` 1.0.20。Navigation 运行时代码保持不变。

## [0.7.0] — 墙体约束：积分前挡墙 + 纠正不跨墙

### Added

- **`NavWallConstraintSystem`**（随 `NavAvoidanceSystemGroup` 自动注册，排在组内最后）：积分前预测
  `p + v·dt`，落点不可走就清掉速度的法向分量、只留切向，位置**从来不会被写进墙里**，代理沿墙滑动。
  每条候选路径最多 4 段预测体素判定；静止代理直接跳过，不付任何查询。
- **`NavWallMath`**：`ClipVelocity` / `ExitDirection` / `TryStepToWalkable` / `RemoveNormal` /
  `QuantizeDirection`，纯函数、零分配，CLI 单测直接钉住（`NavWallMathTests`）。
- **`ProjectionTickStats.CorrectedAgents` / `UnresolvedAgents` / `CrossedWallPrevented`**：区分
  「纠正成功」「仍穿透但拒绝跨墙（保持原位）」「因前方被占据体素挡住而拒绝外推」。
  `ProjectedAgents` 保留旧名，与 `CorrectedAgents` 同值。

### Changed

- **`NavProjectionSystem` 改为同侧逐体素外推**：不再「环形搜索第一个可走体素」—— 1.5 m 薄墙两侧
  都在搜索范围内，旧实现会把代理甩到墙的另一侧。现在只沿距离场梯度给出的同侧方向走
  ≤ `MaxExitSteps`（3）步，每步要求候选体素未被占据，撞上占据体素或越界就保持原位；写回后复验落点。
- 纠正成功时**连带清速度法向**（留切向），并**同 tick 写 `LocalToWorld.c3`**，消除
  「顶墙 → 拉回 → 再顶」的每帧阶跃与渲染滞后一帧。
- `ProjectionTickStats` 增加 8 参数构造函数；旧 5 参数构造函数保留（新增字段取 0 / 与
  `projectedAgents` 同值），既有诊断脚本不必改。
- 投影的成本结构随之改变：正道是每代理 ≤3 次体素判定，环形搜索只在距离场梯度为零时用来取方向。
  稳态下 `PenetratingAgents` 应为 0，投影只剩全量扫描。

### Notes

- 自己逐个注册系统的业务侧，必须把 `NavWallConstraintSystem` 插在「所有写速度的系统之后、积分之前」；
  否则位置照旧进墙，只能靠事后投影拉回，表现为抖动。
- 行为由 `NavWallMathTests`（速度裁剪 / 同侧外推 / 不跨墙）与 `NavProjectionRawTests`
  （位集边界、距离场、扫描顺序）锁定。

## [0.6.1] — 更新框架依赖

### Changed

- 依赖更新为 `com.ember.ecs` 1.16.1、`com.ember.core` 2.1.10、`com.ember.collision` 1.0.19，接入 Ember 1.16.1 的实体和组件增删改查优化。

## [0.6.0] — 投影：默认接入 + 4.2 倍提速

### Added

- **`NavProjectionGroup`**：只装 `NavProjectionSystem` 的系统组，把「必须在积分之后」这条顺序约束
  固化成一个可注册的对象。并进避障组会在积分前跑 —— 纠正完又被积分推回去，等于没做。
- **`ProjectionTickStats` / `NavProjectionSystem.LastTick` / `ResetPeak()`**：投影的耗时、峰值、
  扫描数、越界数、纠正数现在可归因，不再靠「开/关投影的 sim 差值」反推。

### Changed

- **投影默认开启**。示例改为注册 `NavProjectionGroup`，`enableProjection` 默认 `true`；README 中英
  都写明「不注册 = 允许永久穿墙」，附 10k 单位实测的累积曲线（4.2% → 30.9% → 38.3%）。
- 删掉示例里「流场按半径 × 1.5、投影按半径，会撕出夹缝带所以默认关投影」的过期理由 ——
  `Sample14FlowFieldSystem.ClearanceFactor` 已经是 1，两套判定同口径。
- 修正 `.gitignore`：全局 `*~` 规则会命中 `docs~/` 这个目录名，导致该目录下的新文件被静默忽略。

### Performance

- **10k 单位：投影 8.93 ms → 2.14 ms（4.2×）**，峰值 2.34 ms。原因：候选可走判定每次都在调
  `NavWorldView.IsWalkable`，而它每次要两次 `World.GetBuffer`；越界代理的环形搜索最多问 1225 个
  候选体素，60–80 个越界代理就吃掉 9 ms。改成每 tick 只取一次 occupancy / distance 指针 + 裸指针
  判定，`RequiredLevelFor` 每代理算一次。环形搜索顺序未变，输出逐位一致。
- 同场景穿墙率 0.6–0.8% → 0.19–0.46%，仿真总计 14.7–14.9 → 8.2 ms。

### Notes

- 测量口径、复现步骤与优化前后数据固定在 `docs~/measurements/nav-projection-baseline.md`；
  行为一致性由 `NavProjectionRawTests` 锁住（位集边界、8/16 位距离场、环形扫描顺序、全堵返回 false）。
- 投影仍然是逐代理串行：需要读 World 托管侧缓冲（非 job-safe）。本轮没做并行 —— 先把逐候选的
  查表成本去掉后，60–80 个越界代理已不到 0.1 ms 的量级。

## [0.5.0] — P9 优化：寻路增量、簇图压缩、烘焙并行

### Added

- **`NavIndexedHeap`**：带 decrease-key 的索引二叉堆，替换 A* / 簇间搜索的惰性删除堆。同一个
  节点在堆里最多存在一份，堆容量从 `体素数 × 8` 降到 `max(体素数, 1024)` —— 那 8 倍原本是给
  重复入堆留的余量。内存占用降到 O(V) 常系数（不再乘 8）。
- **`NavBlobCodec`**：blob 簇段的紧凑编解码原语（手写小端，10 B 步长不保证 4 字节对齐）。

### Changed

- **blob 格式 v3 → v4**：簇下标（`OtherCluster` / `ClusterA` / `ClusterB`）在簇数 ≤ 65535 时
  按 16 位存，否则整段回退 32 位，位宽写进头部 `ClusterIndexBits`。门户 12 → 10 B、边 20 → 16 B，
  簇段体积 −16.7%，整包 −2.2% ~ −8.4%。**v3 旧文件仍可读**：32 位路径与 v3 原生布局逐字节相同，
  位宽按版本号推导而不是信任旧文件里的新字段。运行期结构体与 API 不变，加载时展开。
- 依赖提升：`com.ember.core` 2.1.8 → 2.1.9、`com.ember.collision` 1.0.17 → 1.0.18
  （两者只改了包元数据与框架依赖，无 API 变化）。

### Performance

- **簇图边去重：O(门户 × 边) → O(门户)。** 门户成对发射，键 `(a,b)` 的首次出现必然落在簇 a
  自己的门户段里，所以单趟扫描 + 按簇索引的世代标记表就能去重 —— 不需要排序也不需要哈希，
  建边顺序仍是「首次出现序」，输出逐位一致。最重测试场景（119 万门户 / 1.15 万边）
  1600 ms → 73.3 ms（21.8×）。
- **寻路缓冲改世代重置**：单次搜索不再整体清零 `G` / `Parent`，只付触碰过的节点。世代号由
  `NavPathWorkspace` 持有 —— 放进每 tick 重建的 `Context` 会从头计数、与标记表旧值撞号。
- **烘焙距离场按 slab 并行**：沿一个轴切成线性下标 8 对齐的 slab，各 slab 写不相交的
  `distance` / `occupancy` 区间 —— 无 atomic、结果确定。实测 128×32×128 网格 + 100 碰撞体
  752.6 ms → 64.1 ms（M5 Pro / 18 核 / CoreCLR，与串行逐位一致）。小网格自动回退串行。
- 距离场 / 占据位集初始化改 64 位宽写：0.14 ms → 0.06 ms。
- 航点清扫去掉每帧 `Allocator.Temp` 分配与全图扫描，改为 30 tick 摊还 + 复用容器；
  判活改用版本感知的 `IsAlive(Entity)`。

### Notes

- 实测 `ShapeQuery.ClosestPoint` 占烘焙耗时约 95%，内层循环再优化天花板只有 ~5%。本轮试过的
  「x 增量浮点推进」与「float4 一次算 4 个体素」都**没有**保留：前者只在特定体素尺寸下逐位一致，
  后者更慢且不逐位一致。
- `Parallel.For` 不依赖 Unity 运行时，CLI 测试与 Unity 里走同一条并行路径。

## [0.4.2] — 包布局：开发文件移出 Unity 可见范围

### Changed

- **dotnet 工程移入 `dotnet~/`，`docs/` 改为 `docs~/`。** `Ember.Navigation.csproj` / `.sln` 与
  `Editor/Ember.Navigation.Editor.csproj`（移到 `dotnet~/Editor/`）都只是 dotnet 侧
  IDE / 命令行工程，不属于 UPM 包；`~` 后缀让 Unity 忽略它们（git 里仍在）。

- 依赖提升：`com.ember.core` 2.1.7 → 2.1.8、`com.ember.collision` 1.0.16 → 1.0.17。

配套两处工程改动：

1. 显式 `<Compile Include="../Runtime/**/*.cs" />` —— 工程移出仓库根后 MSBuild 默认通配只看得到
   `dotnet~/` 自己，否则会「编译 0 个源文件」却报 0 错误。
2. Editor 工程目录整目录排除（`<DefaultItemExcludes>…;Editor/**</DefaultItemExcludes>`）——
   它在 `dotnet~/Editor/obj/` 生成的 AssemblyInfo 会被默认通配扫进主工程，报 CS0579 重复特性。

**无 API 变化**，Unity 侧编译行为不变（asmdef 与源码未动）。

## [0.4.1] — 补上 0.4.0 漏掉的一个 .meta

### Fixed

- **`tests/Ember.Navigation.Tests/NavWorldViewClearanceTests.cs` 缺 `.meta`**：Unity 对不可变包目录
  （`Library/PackageCache`）里没有 `.meta` 的资源**直接忽略**，只在控制台丢一条警告。
  同源包（`Ember.Collision` 0.3.1）曾因此整个程序集不加载。
  由框架侧 `tools/stamp-package-metas.py` 补写：GUID 从「包名 + 包内相对路径」派生，
  幂等、跨机器一致，已存在的 `.meta` 不改 GUID。

### Notes

- 除这个测试文件外包内无缺漏（`--check` 全绿）。发布前一并跑一下这个门禁。

## [0.4.0] — 流场可走判定支持代理半径（净空）

### Added

- **`NavWorldView.RequiredLevelFor(agentRadius, distanceBits, maxBakeRadius)`**：把代理半径换算成距离场
  的量化等级，全包唯一口径。此前这段公式内联在 `NavWorldView.IsWalkable`、又抄在 `NavPathSystem` 里，
  而自建 `NavFlowFieldSolver.Context` 的消费方还得再复刻第三份 —— 三份公式漂移，就等于
  「一边判可走、一边判不可走」。
- **流场 API 的带半径重载**：`SeedFlowSlot` / `StepFlowSlot` / `TryGetFlowNext` / `TryExtractFlowPath`
  各多一个 `agentRadius` 参数。旧签名保留，等价于传 0（只看占据、不看净空），既有调用方行为不变。
- **`NavConfig.FlowClearanceRadius`**（默认 `0`）：包内 `NavFlowFieldSystem` 的净空半径。设成代理半径
  （通常就是 `DefaultRadius`）才与 `IsWalkable`、投影系统同口径。

### Fixed

- **`NavPathSystem` 走流场快速路径时丢了净空等级**：A* 搜索按代理半径算出的 `level` 判可走，而随后的
  `TryExtractFlowPath` 用的是 0 —— 梯度会在「A* 认为要绕、流场认为可走」的临界格上断开，白回退到
  HPA*。现在两者共用同一个 `level`。

### Notes

- 播种 / 推进 / 查询**必须传同一个半径**：不一致会让场在「播种时算可走、查询时算不可走」的体素上留下
  空洞（梯度指向不可走格）。多代理共用一条场时，取其中最大的半径。
- `NavFlowFieldSystem` 的默认值没变（0 = 旧行为）。包不替使用者决定可走区大小：净空一大，密集处的
  临界格可能被掐成孤岛（示例实测：净空取 1.5 × 半径会把拐角处的临界体素判死）。

## [0.3.0] — 调试图层默认只保留路径与目标点

### Changed

- **场景视图默认只开路径层**（航点连线 + 当前寻路目标点），体素网格 / 区域 / 代理三层默认关。

  此前网格层按目标量反推采样步长铺满全屏，代理层又是每单位三笔（半径圆 + 当前速度 +
  期望速度），几百个单位就是上千条线，把「去哪、走哪条线」这个真正的信息淹掉。要诊断路网
  拓扑或避障行为，在调试窗口里单独打开。

  开关存在 `EditorPrefs` 里，而 `GetBool(key, default)` 只读不写 —— 光改默认值对动过设置的
  人完全无效。配套加了 `LayoutVersion`：版本不符时清掉那四个图层开关（保留 `MeshBudget` /
  `AgentRadius` / `DrawPlaneZ` 这些调好的参数），让新默认值生效。**今后改动这四个默认值必须
  递增 `LayoutVersion`。**

- 依赖提升：`com.ember.ecs` 1.13.2、`com.ember.core` 2.1.7、`com.ember.collision` 1.0.16。
  本包源码未因此变化 —— 提升版本只为让依赖链上的精确版本一致（UPM 按精确版本解析）。

## [0.2.24] — 路径 Gizmo 不再画出「穿过禁区」的假线

### Fixed

- **Gizmo 从单位位置直接连到 `waypoints[CurrentIndex]`，画出笔直穿过整个地图的线。**

  `CurrentIndex` 是「正在赶往的那个航点」，路径一经平滑常在二十几米外 —— 于是屏幕上
  出现一条穿过大片禁区的直线。**那不是路径**：单位沿折线走，前瞻点只取折线上前方
  一米处，从不走这条线。这条假线误导性极强，看着就像「规划穿过了禁区」。

  改成从**折线上的投影点**起画（与 `NavPathFollower.LookAhead` 同一口径），
  单位到投影点的横向偏离单独用速度色画一段短的。画出来的就是它实际跟的那条线。

### Changed

- 评估过在 `NavPathFollower` 上加「横向偏离就先回路径」的规则，**放弃**：
  判据无法与正常纯追踪区分 —— 实测故障现场只偏离 0.39 米，而两个既有用例
  故意构造了 1 米与 2 米的偏离并断言仍走前瞻。真正的约束是「往某个轴走会被挡住」，
  那是**移动层**的事（消费方按体素边界削轴即可），跟随器手里没有可走性，判不了。

## [0.2.23] — 通视改超覆盖遍历，对角步不许切角

### Fixed

- **平滑后的路径会擦着不可走体素过，代理沿它走会踩进去。**

  `HasLineOfSight` 按「半个体素边长」点采样判通视。线段只要在某个不可走体素里
  掠过一小段（比采样步长短），采样点就会整体跨过去、判成通视。

  这不是偶发：8 邻接的对角步长 `0.5×√2`，**中点精确落在四个体素共享的角上** ——
  正是最容易擦到被堵角落的位置；而按半格采样时采样点落在 1/3、2/3 处，
  恰好跨过那个中点。

  实测（消费工程）：23 条路径边里 **7 条按代理半径走不通，按旧口径全部判成通视**。
  代理沿这条线走会踩进不可走体素，被自己的防穿墙层拦下，站在原地再也过不去 ——
  外部看到的就是「卡弯」。

  改成**超覆盖遍历**：逐格点出线段经过的每一个体素；恰好从格点穿过时，
  把这些轴的所有非空组合格子都查一遍（最多 7 格）。格对齐几何下这条路径是常态，
  不是例外。

- **A* 与流场的对角步允许「切角」。**

  一次对角位移只校验终点可走，于是搜索会给出从两堵墙的夹角斜切过去的路径：
  两端都可走、中间擦过的那一格不可走，半径大于零的代理根本过不去。

  现在对角位移会把它擦到的所有**中间格**（分量的非空真子集：2D 两个、3D 六个）
  一并校验。`NavAStar.Relax`、`NavFlowFieldSolver.Relax`、`NavFlowFieldSolver.TryGetNext`
  三处都补上了，分解逻辑收在 `NavCorner`。

  这条不变式还有第二个消费者：`PullString` 退回「最低等级」那趟兜底，
  前提是「相邻航点在同一等级的 A* 里必然相连」。A* 允许切角时这条前提就破了 ——
  兜底那趟也通视失败，整条请求被判 Failed。

### Tests

- 新增 `NavPathSmootherTests`：夹角斜切、单侧邻居被堵、正交步不受影响，
  以及端到端「A* 路径的相邻航点必然通视」。

## [0.2.22] — 前瞻从「进来的那一段」投影，不再斜切弯角

### Fixed

- **代理还差一点没到当前航点时，期望速度会从侧面切出路径。**

  0.2.20 让前瞻先把位置投影到折线上。但投影只扫「当前航点**及之后**」的段，
  而 `currentIndex` 是「正在赶往的那个航点」—— 代理通常还差一点没到它。
  于是投影被迫落在该航点本身，前瞻再从那里沿**下一段**走，方向就从侧面切了出去：

  ```
  直角路径 (0,0)→(0,10)→(10,10)，代理在 (0,5) 正沿直路段前进、当前航点 (0,10)
    → 期望方向 (0.37, 0.93)   ← 斜切向拐角的另一侧
  应为 (0, 1)                 ← 先笔直走到拐角
  ```

  战场上表现为：路径本身没问题（实测全程净空 0.75 米），期望方向却把代理推向路径
  侧面的低净空带 —— 进去、被位置投影弹出、再进去，就是弯角处的反复抖动。

  修复：投影改从「当前航点的**前一段**」开始扫（`clamp(currentIndex - 1, 0, lastSegment)`）。
  `currentIndex` 是目标航点，通向它的那一段才是代理脚下这一段。

## [0.2.21] — 搜索也留净空余量，路径不再贴着弯角切

### Fixed

- **直角弯的最短路贴着弯角切过去，代理在禁区边缘反复进出、抖动。**

  2.0.16 起平滑用「半径 × 1.6」的偏好人等级，但**搜索仍按半径**。于是有些情形下
  搜出来的最短路本身就在贴着弯角 —— 实测某直角弯：路径段最低净空 0.36 米，
  而代理半径 0.30 米，只剩 **6 厘米**余量。平滑拉不开它（拉绳只能省点、不能改路），
  于是 0.2.17 的两趟扫描退回半径等级，路径就这样贴了过去。

  贴到禁区边缘的后果是代理在「可走 / 不可走」两个体素之间来回跨 —— 表现就是
  卡在弯角反复进出、抖动。**它的方向与墙的贴墙推力还正好相反**，两者互相顶。

  修复：**搜索也先用偏好等级，搜不到再退回半径等级**（保留完备性）。
  有余量时走有余量的路，窄到只有半径能过时才将就。

  仍未覆盖：共用流场的等级写死为 0（非障碍物即可走），流场路径照旧贴墙；
  它一份场服务多种半径的代理，等级该取谁是个设计问题，未在本版处理。

## [0.2.20] — 路径跟随的前瞻点先投影到折线上

### Fixed

- **代理偏离路径时，前瞻点会切过弯角 —— 表现为顶着墙角原地磨、来回抖。**

  `NavPathFollower.LookAhead` 原先从**代理的实际位置**起步沿折线前进。但代理并不总在折线上：
  避障与分离力随时把它推开。于是「起点」是个偏离点，而第一个航点可能在十几米之外 ——
  从偏离点朝它直线前进，方向与路径无关，中间隔着一堵墙也照走不误。

  修复：**先把代理位置投影到折线上（取最近的那一段），再从投影点沿折线前进**。
  投影段取最近而非第一段：折线可能自交，取第一段会把投影点甩到代理身后。

  行为上有一处**刻意的语义变更**：「代理 → 折线起点」那一段不再计入前瞻里程。
  那段不是路径，算进去等于让代理朝一个偏离点直冲 —— 正是这个 bug 本身。
  既有用例 `LookAhead_CrossesWaypointBoundary` 的期望值已按新语义更正。

## [0.2.19] — 场景 Gizmos 防花屏

### Fixed

- **Scene 视图偶发整屏花屏（与 Collision 1.0.6 同一病根）。**

  导航 Gizmo 绘制器同样存在「非 Repaint 事件发 GL」与「坏坐标入批」两个污染源：
  代理位置 / 速度、寻路目标点、航点缓冲现在逐一做有限性检查，入口加 Repaint 门控。
  `DrawArrow` 原 `lengthsq < 1e-6` 守卫对 NaN 比较恒为 false，拦不住坏速度，一并修复。

## [0.2.18] — 二维 ORCA 的约束轴差了一个 90°

### Fixed

- **侧面的墙会把前进方向堵死，代理期望速度有值却纹丝不动（速度被解成零）。**

  `NavOrcaLine` 的半平面是 `dot(v, Normal) >= Offset`，而 `Normal = cross(planeNormal, direction)`
  —— 交给 `FromDirectionPoint` 的 `direction` 是**边界方向**，比「背离障碍的法线」多一个平面内 90°。
  RVO2 原版写的正是 `line.direction = (unitW.y, -unitW.x)`。

  二维求解器在「相对速度落在切锥外」与「已重叠」这两条分支里把 `unitW` 直接当 `direction` 传了，
  半平面因此转了 90°，卡到与障碍**垂直**的那个轴上。更糟的是这条分支下 `Offset` 恰好为 0
  （边界过原点），线性规划把期望速度投影上去的结果正好落回原点 —— 速度归零。

  症状极具迷惑性：距离场显示障碍在**侧面**（沿前进方向投影 0.00 米、侧向 2.24 米），
  几何上完全不该挡住前进，代理却原地钉死；把 `TimeHorizonObst` 置 0（不生成静态障碍约束）
  立即解冻 —— 因为问题从来不是约束**该不该**生成，而是它生成错了轴。

  三维版（`NavOrcaMath3D`）用的是 `normal = unitW`，本来就是对的，未受影响。

  同类问题在「已重叠」分支里也各有一份，一并修正。既有用例
  `CoincidentAgents_CollisionBranchEscapesAlongRelativeVelocity` 原先锁的是转错 90° 的那个轴，
  已按 RVO2 语义更正为分离轴。

## [0.2.17] — 平滑的净空是偏好，不再是门槛

### Fixed

- **A\* 明明搜到了路，请求却被判 `Failed` —— 0.2.16 引入的回归。**

  `PullString` 要求「线段上每个采样体素的净空 ≥ `requiredLevel`」才算通视，
  而 0.2.16 把平滑的 `requiredLevel` 从**半径**提到了**半径 × 1.6**，搜索仍按半径。
  两个等级一旦不同，只要 A\* 路径上有任何一个体素的净空落在两者之间
  （半径 0.3 时即 0.30~0.48 米，一条稍收窄的走廊就够），
  通视就到处不成立 → `furthest < 0` → 返回 -1 → 请求判 `Failed`。
  0.2.16 之前两个等级相同，路径体素**必然**通过，所以这条路走不通是新出现的问题。

  症状：队长卡在某处不动，换一个目标格仍然失败，重试多少遍都无效 ——
  而两端坐标在即时失败判定里（越界 / 命中占据 / 区域不同）**全部合法**，
  日志上看不出任何异常。

  修复：**平滑改成两趟扫描**。第一趟按偏好等级（半径 × 1.6）找最远可抄近道的点，
  够不着就退到第二趟按路径成立等级（= A\* 的等级）再找一次。
  于是偏好等级只影响「跳多远」，不再影响路径成不成立：
  走廊收窄时平滑退化成「少省几个点」，而不是把整条请求判失败。

## [0.2.16] — 拉绳平滑留出净空余量

### Fixed

- **路径贴到「刚好可走」的临界线上，代理在墙边前进/后退反复。**

  `PullString` 的净空判据原先是**恰好等于代理半径**的量化等级，于是平滑后的路径可以贴到
  距墙一个半径的位置 —— 那正是可走判定的边界。代理稍有偏差就出界，而距离场是量化的
  （8 位 / MaxBakeRadius 4 米 ≈ 0.016 米一格），梯度在相邻体素之间会翻向，
  ORCA 的静态障碍约束随之来回翻，表现为原地进退抖动、过直角弯时尤其明显。

  修复：**平滑用半径 × 1.6 的等级，搜索（A*）仍用半径本身**。搜索不收紧，
  否则本来就窄的通道会直接搜不到路；平滑收紧只是让路径离墙远一点，
  拉不动时保留更多航点而已。

## [0.2.15] — 平面代理的航点落在代理自己的运动平面上

### Fixed

- **地面代理拿到的航点写在网格的常数平面上，与代理所在平面不重合时路径跟随直接输出零期望速度。**

  `grid.VoxelToWorld` 给出的第三个分量是**烘焙时选定的那一层**（本工程网格原点 z = -4，
  即 z ≈ -3.75），与代理实际所在的平面（z = 0）差了好几米。
  `NavPathFollower` 以「代理在不在路径上」为前提，偏离时返回零速度；
  于是请求状态是 `Ready`、航点数也在，代理却一步不动。

  这个缺陷先前被另一个缺陷掩盖着：在 0.2.13 把地面代理的速度压回运动平面之前，
  代理会一路沉到网格那一层，恰好与航点同平面，路径跟随反而正常。

  修复：写航点时按运动平面法线把点投影到**过代理当前位置**的那个平面
  （`point − n·dot(point − origin, n)`）。三维烘焙不受影响（法线为零，`planar` 为假）。
  维度口径与 `NavDynamicObstacleSystem` 一致，从网格形状反推。

## [0.2.14] — 新增导航位置投影系统

### Added

- **`NavProjectionSystem`：把越出可行走区的代理拉回最近的可行走体素。**

  ORCA 是软约束 —— 它求「尽量不撞」的速度，不保证结果落在可行走区内。人挤人时编队
  外圈的代理会被持续挤进墙边的间隔不足带甚至墙里，之后一直卡住：起点不可走时
  `NavAStar.Begin` 的可走性校验直接让寻路失败，而失败不会被重试。

  实测一个 50 人编队推进到最后一段时：51 个代理里 45 可走、**5 个在间隔不足带、
  1 个在墙里**，全部集中在编队外圈（编队半宽 ±3.925 米 > 道路可用半宽 ±3.25 米）。

  逐环向外找最近可走体素（上限 4 环），位移最小，因此不会把代理甩到墙的另一侧；
  只改写网格铺开的那两个轴，第三个轴保持不变（否则会把代理挪到网格的常数平面上）。

  **注册位置**：必须在**积分之后**且同一 tick 内，包内不放进任何系统组 ——
  各家的积分系统不同，由消费方自行注册：
  `<c>ticker.Register&lt;NavProjectionSystem&gt;();</c>`

## [0.2.13] — 地面代理的速度压回运动平面

### Fixed

- **地面代理会一路沉到导航烘焙平面，z 与游戏平面错开数米。**

  期望速度来自路径跟随 `NavPathFollower`，而它的航点是 `NavGrid.VoxelToWorld` 的产物、
  带**烘焙平面**的 z。`NavLinearProgram2D` 在无约束时直接返回期望速度
  （平面法线只用于构造约束线），于是那个指向烘焙平面的分量原样进了积分。

  实测一个 2D 关卡（网格原点 z = -4）：51 个代理里 **30 个的 z 停在 -3.75**、20 个在
  漂移途中，只有 1 个还在 0。后果不只是位置漂移 —— 代理的碰撞体、调试可视化
  全部跟着错开，看起来像「和道路对不上」。

  修复：`NavAgentJob` 求解后按运动平面压平结果（`NavPlane.Flatten`）。
  飞行代理与三维烘焙不受影响（平面法线为零，`planar` 为假）。

## [0.2.12] — 2D 网格按设定平面绘制

### Fixed

- **导航可视化画在烘焙平面而不是游戏平面上，透视视角下整体偏移。**

  本工程网格原点 z = -4（烘焙平面 z ≈ -3.75），而道路摆在 z = 0；
  透视场景视图里两者会错开一大截，看上去「形状像路、位置却偏移很多」。

  2D 网格（`Grid.Dimensions.z == 1`）的网格、代理、航点、目标点现在统一画到
  新增的 `DrawPlaneZ`（默认 0）上；调试窗口里可调，统计面板同时显示烘焙平面 Z
  以便发现两者不一致。

## [0.2.11] — HPA* 失败后回退全图 A*

### Fixed

- **HPA* 无解而全图有解时，请求被判 `Failed`（且不再重试），单位走到某格后集体站死。**

  簇图与门户是烘焙期按**无半径边界**的可走性建出来的，而请求搜索按
  `Context.RequiredLevel`（由 `NavAgent.Radius` 换算）过滤体素。于是存在这种局面：
  全图 A* 有解 —— 连通与净空都够 —— 但 HPA* 必须穿过某个净空不足的门户，
  簇内搜索穷尽后返回 `SegmentSearchFailed`。

  实测：一个 50 人编队推进到第 10 格时 50 条请求全部 `Failed`；重新置 `Pending` 后
  11 条成功、**39 条仍然失败**，而按同一净空口径做的并查集证明这些起终点之间
  存在净空 0.753 米的通路（要求 0.5）。

  HPA* 的定位是加速，因此失败时回退一次全图 A*（`FindPathExhaustive`，
  `RestrictNode = -1`）把完备性补回来 —— 比把代理半径耦合进烘焙期的门户数据结构
  更小、也不易出错。只有失败请求才会付这一次全图搜索。新增 `PathStatus.FallbackSuccess`
  用于区分「HPA* 直达」与「回退成功」。

## [0.2.10] — 网格改为可走/不可走二元配色

### Changed

- **体素网格从「四态线框立方体」改成「绿色空心 = 可走 / 红色实心 = 不可走」。**

  原先四态（占据 / 距离不足 / 孤立 / 可走）都是低透明度线框，糊成一片，看不出哪里能走。
  现在判据是二元的 `IsWalkable`（与寻路同一个函数），可走只描绿色边、不可走填红：
  通行走廊的边界一眼可辨，墙外那圈「距离不足」也被算作不可走，画的正是代理实际走不了的地方。

  逐格画的是平面方格（`DrawSolidRectangleWithOutline`）而不是立方体 ——
  2D 网格只有一层体素，有线框才会显示成面。四点坐标走复用缓冲，不逐格分配。

## [0.2.9] — 新增导航调试窗口与场景可视化

### Added

- **`Ember/Navigation/调试窗口`：开关各图层，并显示体素 / 区域 / 请求统计。**

  统计面板给出请求状态直方图（无 / 待调度 / 搜索中 / 就绪 / 失败）与体素四态计数
  （占据 / 孤立 / 距离不足 / 可走）。这两组数字能直接回答「单位为什么不动」：
  大面积 `Failed` 通常意味着目标点落在墙里或请求发出时导航数据还没就绪，
  可走体素数骤降则说明可行走区域被切碎了。

  请求失败会被明确提示：`NavRequestStatus.Failed` 不会被任何系统重试。

- **场景视图可视化扩展为三层**（原先只有可行走体素）：

  | 图层 | 内容 |
  | --- | --- |
  | 体素网格 | 占据 / 距离不足 / 区域外孤立 / 可走 四态配色，可按连通区域着色 |
  | 代理 | 代理半径圆 + 当前速度 + ORCA 期望速度（两者背离即为正在避障） |
  | 路径 | 航点连线（从当前推进下标起画）+ 当前寻路目标点 |

### Changed

- 管理器解析改为 `NavBakeContext.Manager ?? ECSManager.Active`：业务侧不注册也能直接用。
- `NavGizmoDrawer` 的开关与预算迁移到 `NavDebugSettings`（EditorPrefs 持久化），
  窗口与场景绘制器共用同一份状态；网格绘制上限默认 4000 → 16000。

## [0.2.8] — 源码包形态下补两处 Editor 引用

### Fixed

- **`Ember.Navigation.Editor.asmdef` 补 `Ember.Collision.Runtime` 引用。**

  编辑器程序集里的 `NavBakeWindow` 与 `NavAnnotationVolumeEditor` 都 `using Ember.Collision`，
  而 asmdef 的 references 里没有它。DLL 时代编辑器程序集是预编译件、Collision 的符号烤在里面，
  所以从未暴露；改为「仓库根即包根」、由 Unity 编译源码之后，缺引用直接报 `CS0234`。

- **烘焙窗口跟随 Collision 1.0.0 的裸指针快照 API。**

  Collision 1.0.0 把公开快照从 `NativeArray` 改为裸指针（`ConvertExistingDataToNativeArray`
  造出的数组其 `m_Safety` 是 `default`，按值取出后索引会失败），`VertexPool` 随之拆成
  `VertexPoolPtr`(`long`) + `VertexCount`(`int`)。那轮改动同步了 `NavRuntimeBake`，漏了
  `NavBakeWindow`；源码包形态下编译报 `CS1061` 才暴露。

## [0.2.7] — 包仓库迁移到 ECS-Navigation.git

### Changed

- **包仓库由 `Ember-Navigation.git` 迁到 `ECS-Navigation.git`，仓库根即 UPM 包根。**

  源码库与包库合并成一个仓库：源码库转公开直接当 UPM 包，独立的 DLL/源码副本包库删除。
  从此一份代码一条历史，不再有「同步到另一个仓库」这一步，也没有副本漂移的可能。

  布局按 Unity 包约定整理：

  | 旧 | 新 | 说明 |
  | --- | --- | --- |
  | `src/` | `Runtime/` | 配 `Ember.Navigation.Runtime.asmdef` |
  | `libs/` | `Libs~/` | `~` 后缀让 Unity 忽略；否则 `Unity.Burst.dll` 会被当包内插件导入，与 `com.unity.burst` 撞名 |
  | `tests/` | `tests/`（加 asmdef） | `defineConstraints = UNITY_INCLUDE_TESTS`，否则测试代码会被编进包 |
  | 包库的 `package.json` / README / CHANGELOG / LICENSE | 仓库根 | — |

  包内每个资源都补了 `.meta`。Unity 对不可变包目录里没有 `.meta` 的资源**直接忽略**，
  只丢一条警告 —— 源码包资源上百个，漏一个就少一个文件。

  **消费方需改 manifest URL**：

  ```
  - https://github.com/NormanYUE/Ember-Navigation.git
  + https://github.com/NormanYUE/ECS-Navigation.git
  ```

  改完要删掉 `Library/PackageCache`，否则 UPM 不会重新解析。

- 依赖提升：com.ember.ecs 1.13.0、com.ember.core 2.1.4、com.ember.collision 1.0.4

## [0.2.6] — 改为源码包发布（不再发预编译 DLL）

### Changed

- **包内容由 `Runtime/*.dll` 改为 `Runtime/**/*.cs` 源码。**

  **为什么**：预编译 DLL 里的 `[BurstCompile]` 不会被 Unity 的 Burst ILPP 处理 ——
  那条流水线只跑 Unity 自己编译的程序集。实测 22 个 Job（Collision 19 / Navigation 1 /
  Core 2）在运行期报 `not a known Burst entry point`，退回托管路径。
  改成源码包后由 Unity 编译，这条流水线才成立。

  **附带解决**：
  - `#if ENABLE_UNITY_COLLECTIONS_CHECKS` 之类 Unity 侧符号在源码编译下**真正有定义**，
    不会再出现「包内那段其实是死代码」（`Ember.Collision` 曾因此把碰撞管线整个跑崩）
  - 不再需要在包库里维护 `.meta`（那是 0.3.1 / 0.3.2 两次事故的根源）
  - 交付的是可读、可调试、可步进的源码

  **消费方无需改动**：包库 URL 不变，公开 API 不变。

- `Runtime/Ember.navigation.Runtime.asmdef` 的 `precompiledReferences` 由指自己的 DLL
  改为 **`Ember.dll`**（框架仍以预编译形式提供）。`references` 显式列出 Unity 侧依赖
  （`Unity.Collections` / `Unity.Mathematics` / `Unity.Burst`）与上游 Ember 程序集。
- 补上 `com.unity.collections` 依赖声明 —— 之前是 DLL 包，编译期引用是 dotnet 侧的
  `libs/Unity.Collections.dll`，包本身不声明；改为源码包后必须声明。
- 依赖提升：com.ember.ecs 1.13.0、com.ember.core 2.1.3、com.ember.collision 1.0.3

### Notes

- 同步工具：`Ember.Framework/tools/deploy-package-sources.py`（源码库 → 包库，
  确定性生成 `.meta`）。发布流程见根目录 `CLAUDE.md`。
- 未验证：Unity 运行期。asmdef 的跨包预编译引用（`Ember.dll`）需要在 Unity 里确认能解析。

## [0.2.5] — 修复：5 个 buffer 从未设过长度

### Fixed

- **`FlowSlots`、`Distances`、`HeapCosts`、`HeapVoxels`、航点 buffer 原先都是「建了容量、
  从未设长度」。**

  `World.CreateBuffer<T>(initialCapacity)` 只设**容量**，逻辑长度是 **0**。这五处创建之后
  都没有 `ResizeBuffer`，消费方却是按数量取 `UnsafePtr` 再按下标索引 —— 底层内存按容量分配过，
  所以**一直没炸**，只是每一处都踩在「读不到就静默返回空 span」的边缘上。
  Collision 侧同类的 `DiagnosticFlags` 已经炸了（见 Collision 1.0.2），这五处是同类隐患。

  全部改用 `World.CreateSizedBuffer<T>(n)`（Ember 1.13.0 新增），创建即定长。

- **`NavWorldView.FlowSlots()` 补长度校验**：`GetBuffer` 回来的 span 长度小于
  `FlowSlotCount` 时返回 `null`，不再直接把空 span 的指针交出去。

### Changed

- 依赖提升至 `com.ember.ecs` 1.13.0、`com.ember.core` 2.1.2、`com.ember.collision` 1.0.2。

### Notes

- 未验证：Unity 运行期。CLI 侧编译与 89 项测试通过。

## [0.2.4] — 修复：ORCA 跨元素读需要 [NativeDisableParallelForRestriction]

### Fixed

- **`NavAgentJob` 不再抛 `IndexOutOfRangeException: Index N is out of restricted
  IJobParallelFor range`。**

  `IJobParallelFor` 默认把每个 `NativeArray` 字段限制在 `[index, index]`。本 Job 需要按
  邻居下标跨元素读，四个字段因此补上 `[NativeDisableParallelForRestriction]`：

  | 字段 | 访问点 |
  | --- | --- |
  | `NeighborIndices` | `NeighborIndices[neighborOffset + i]` |
  | `Positions` / `Velocities` / `Radii` | `Positions[other]` / `Velocities[other]` / `Radii[other]` |

  其余字段只按 `index` 访问（`Modes` / `MaxSpeeds` / `Preferred` / `NewVelocities` /
  `NeighborCounts`），或只经裸指针访问（`NeighborDists` / `NeighborDistances` /
  `Lines` / `Scratch` —— 裸指针不做范围检查），**都不需要**该 attribute。

  上一轮把方法开头的 `GetUnsafePtr` 改成 `GetUnsafeReadOnlyPtr` 之后，异常点从方法开头
  后移到了索引器这里，所以这一轮才暴露 —— 同一个方法里的下一个限制问题。

### Changed

- 依赖 `com.ember.collision` 由 1.0.0 提升至 **1.0.1**（该版本把容量不足时的静默空指针
  改为抛出并指名访问器）。

### Notes

- 未验证：Unity 运行期。CLI 侧已验证编译与全部 89 项测试。

## [0.2.3] — 修复：ORCA 只读数组的写指针；跟随 Collision 1.0.0

### Fixed

- **`NavAgentJob` 不再抛 `declared as [ReadOnly] in the job, but you are writing to it`。**

  该 Job 在六个 `[ReadOnly]` 字段上调了 `GetUnsafePtr()`
  （`CellStarts` / `CellCounts` / `SortedAgents` / `Positions` / `Radii` / `NeighborDists`）。
  `GetUnsafePtr` 内部走 `AtomicSafetyHandle.CheckWriteAndThrow`，而 Job 系统已把
  `[ReadOnly]` 字段的句柄置为只读，故必然抛。改用 `GetUnsafeReadOnlyPtr()` ——
  该 API 自 Collections 2.x 起即存在，在 2.4.3 与 6.6.0 两个实体里都已确认存在。

  这是纯写法问题，与 Unity / Collections 版本无关。

### Changed

- 依赖 `com.ember.collision` 由 0.3.2 提升至 **1.0.0**。该版本把 body 快照与两个查询入口
  从 `NativeArray` 改成裸指针（原因见 Collision 的 CHANGELOG：裸内存构造的 `NativeArray`
  句柄恒为 `default`）。本包的两处消费方同步改造：
  - `NavRuntimeBake.GatherColliders` 改吃裸指针
  - `NavDynamicObstacleSystem` 改吃裸指针，快照拷贝由 `NativeArray.Copy` 改为
    `UnsafeUtility.MemCpy`
- **本包自身的公开 API 未变**（`NavRuntimeBake.GatherColliders` 签名原样）。

### Notes

- 未验证：Unity 运行期。CLI 侧已验证编译与全部 89 项测试。

## [0.2.2] — 修复：系统构造早于 World 创建时抛未注册组件

### Fixed
- **按官方装配顺序注册 `NavSystemGroup` / `NavAvoidanceSystemGroup` 不再抛
  `unregistered component type`。**

  `SystemTicker.Register` 会**立即构造**系统，而它在官方示例里早于 `ECSManager.Start()`，
  也就早于 `World` 创建；但组件类型注册原本只发生在 `World` 构造函数里。系统的字段初始化器
  一旦构造 `EntityQuery`（`ComponentMask.With<T>()` 当场读 `ComponentTypeRegistry`），
  全新 AppDomain 的第一次运行就必然抛异常。

  受影响：`NavFlowFieldSystem`、`NavRequestSystem`、`NavSteeringSystem`、`NavAgentSystem`、
  `NavPathSystem`。五者的 query 字段去掉初始化器与 `readonly`，改在 `OnCreate()` 内构造 ——
  `OnCreate` 由 `SystemTicker.Init` 调用，晚于 `World` 构造；`BuildAccess` 紧随其后，
  `DeclareAccess` 不依赖这些字段。

### Changed
- 依赖 `com.ember.ecs` 提升至 1.12.0、`com.ember.core` 提升至 2.1.1、
  `com.ember.collision` 提升至 0.3.2 —— 三者都修了同一缺陷，UPM 按精确版本解析，不跟版本拿不到修复。

## [0.2.1] — 依赖指向 Ember.Collision 0.3.1

### Fixed

- 依赖 `com.ember.collision` 由 0.3.0 提升到 0.3.1。UPM 按**精确版本**解析依赖，
  0.3.0 包里缺 `.meta`，Unity 会忽略其中的 `Ember.Collision.dll`，
  于是 `Ember.Navigation.dll` 报 `Unable to resolve reference 'Ember.Collision'`、
  整个程序集不加载。

## [0.2.0] — 编辑器工具纳入包

### Added

- **`Editor/Ember.Navigation.Editor.dll`**：烘焙窗口、`NavAnnotationVolume` 场景编辑、
  导航网格可视化现在随包提供。0.1.0 只含运行时 DLL，装了也烘焙不出导航数据。

  Unity 对名为 `Editor` 的文件夹有特殊规则 —— 其下的 DLL 自动只进编辑器程序集，
  因此不需要 asmdef，与 `Ember.Package/Editor/` 同构。
  DLL 的 `platformData` 显式关掉 `Any`、只开 `Editor`，避免运行时加载到它。

### Notes

- 编辑器 DLL 针对 Unity 2022.3 的 `UnityEditor` 编译。所用 API
  （`EditorWindow` / `Handles` / `MenuItem` / `EditorPrefs` / `AssetDatabase` / `SerializedProperty`）
  在 2022 与 6 上均存在，故编译目标取较旧的那个。

## [0.1.0] — 首次发布：烘焙、分层寻路与双层 ORCA

### Added

**烘焙（离线与运行时共用一条管线）**
- `NavVoxelizer` 体素化：逐格取到全部碰撞体的最小有符号距离（基于 `ShapeQuery.ClosestPoint`），
  距离场精度直接决定可行走判定、贴墙法线与路径平滑安全距离。
- `NavRegionLabeler` 全图连通区域标记；`NavTileLocalLabeler` tile 内局部连通分量 ——
  **HPA\* 的节点粒度是「tile 内局部连通分量」，不是「tile × 全局区域」**：
  后者不保证 tile 内连通，簇内 A\* 会永远够不到另一侧的门户。
- `NavClusterGraphBuilder` 簇图与双向门户。
- `NavBaker` 两阶段烘焙（Plan 定尺寸 → Bake 填充）；`NavBlobWriter` / `NavBlobReader`
  8 字节对齐的段式 blob（魔数 `NAVB`，版本校验）。
- 距离场按等级量化存储（8 位 0–255 / 16 位 0–65535），满量程对应 `MaxBakeRadius`。

**寻路**
- `NavFlowFieldSolver` 多源 Dijkstra 流场（分帧推进，惰性删除堆，同代价按下标升序保证确定性）。
- `NavAStar` 簇内体素 A\*；`NavHpaPathfinder` 分层 A\*（簇间搜索 + 簇内连接）。
- `NavPathSmoother` 拉绳平滑：沿线段按半步长采样查距离场通视，替代逐段射线检测。
- `NavDistanceField` 采样与中心差分梯度 —— 静态障碍约束的几何来源，
  无需对障碍做形状查询或射线。

**避障**
- `NavOrcaMath` / `NavOrcaMath3D` 约束构建（RVO2 / RVO2-3D 语义）：
  二维走切锥外沿与两条切线，三维走圆锥切平面；静态障碍按全责、代理间各半责。
- `NavLinearProgram2D` 移植 RVO2 的 `linearProgram1/2/3`
  （增量半平面求交 + 不可行时的投影线回退，回退始终保留静态障碍约束）。
- `NavLinearProgram3D` 用精确顶点枚举：凸可行域边界由平面片、球面片及其交线构成，
  最优解必在枚举集内，结果确定且可证最优。
- `NavNeighborGrid` 均匀网格邻居查询（计数排序建表，复用 `BlockScan`）；
  扫描半径按实际查询半径换算，2D 模式在建表阶段钉住无效轴。

**系统**
- 固定步长（`NavAvoidanceSystemGroup`）：`NavSteeringSystem`（路径跟随 → 期望速度）、
  `NavAgentSystem`（邻居查询 + ORCA → `LinearVelocity`）。
- 可变步长（`NavSystemGroup`）：`NavDynamicObstacleSystem`、`NavRequestSystem`、
  `NavFlowFieldSystem`、`NavPathSystem`。
- 双限预算拆成两半：数量上限在请求调度，时间上限在寻路求解，二者先到为准。
- 流场缓存池按目标体素索引、LRU 淘汰、分帧推进；距离场代际变化时自动作废。

**运行时**
- `NavRuntimeBake` 从碰撞世界当前帧快照取静态碰撞体烘焙（不重扫场景）。
- `NavDynamicObstacleSystem` 动态障碍局部失效：只重算受影响体素块的距离场与占据位。
- `NavBakedAsset` / `NavBakedAssetLoader`：blob 存为 ScriptableObject，运行时加载。

**编辑器**（随包提供源码，需自行纳入 Unity 工程）
- 烘焙窗口（Play 模式从运行中的碰撞世界烘焙并保存产物）。
- `NavAnnotationVolume` 标注体：轴对齐 AABB 覆盖可行走判定或调整代价乘数，场景视图可拖拽。
- 导航网格可视化：按目标绘制量反推采样步长，避免百万级体素拖垮编辑器。

### Notes

- 依赖 `com.ember.ecs` 1.11.0、`com.ember.core` 2.1.0、`com.ember.collision` 0.3.0。
- **系统层与 Job 层未在 CLI 下验证** —— 依赖 Unity 运行时，需在 Unity Test Runner 中执行。
  算法内核（几何 / ORCA / 两个线性规划 / 网格 / 路径跟随 / 距离场）有纯逻辑测试覆盖。
- 距离场求解当前按 8 位等级解释；16 位需要先把求解器的等级宽度参数化。
- 标注体范围是轴对齐世界 AABB，旋转不参与判定；需要斜置区域时叠几个轴对齐块。
