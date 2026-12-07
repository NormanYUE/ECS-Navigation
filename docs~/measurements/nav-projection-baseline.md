# 投影系统测量口径与基线

测量对象：`NavProjectionSystem`（`Runtime/Systems/NavProjectionSystem.cs`）。
判据与复现步骤固定在这里，性能改动前后都用同一套，避免「换了口径所以变快了」。

## 两个指标

| 指标 | 来源 | 口径 |
|---|---|---|
| 投影耗时 | `NavProjectionSystem.LastTick.Milliseconds` | 系统 `OnTick` 内的 `Stopwatch` 墙钟差，含扫描 + 越界搜索 + 写回 |
| 穿墙率 | 探针逐个读单位视图位置，`NavWorldView.IsWalkable(voxel, 0)` 为假计数 | **实体占据**判据（不含「离墙太近」），分母 = 活跃单位数 |

`LastTick` 还带 `ScannedAgents` / `PenetratingAgents` / `ProjectedAgents`：`PenetratingAgents`
是「按代理半径判不可走」的数量，等于进入最近可走点搜索的代理数 —— 它和穿透率一起看，
才能区分「扫得慢」和「搜得慢」。

## 复现步骤

1. Unity 打开消费工程，加载 `Assets/Samples/Scenes/14_NavigationCrowd2D/14_NavigationCrowd2D.unity`。
2. 编辑模式下把 `Sample14Bootstrap` 的字段改成测量配置（反射改，不要保存场景）：

   ```csharp
   unitCount      = 10000;
   unitRadius     = 0.15f;
   enableProjection = true;
   ```

3. 进播放模式，等 8 秒让仿真稳定。
4. 用 MCP 执行下面这段（`unityMCP_execute_code`，`action: "execute"`），读一条样本：

   ```csharp
   // 关键部分：读统计快照
   var stats = typeof(NavProjectionSystem)
       .GetProperty("LastTick", BindingFlags.Public | BindingFlags.Static)
       .GetValue(null);
   double projectionMs = (double)stats.GetType().GetField("Milliseconds").GetValue(stats);
   int penetrating = (int)stats.GetType().GetField("PenetratingAgents").GetValue(stats);

   // 穿墙率：遍历 UnitViews 的子物体，逐个体素判定
   var go = GameObject.Find("UnitViews");
   int total = 0, solid = 0;
   for (int i = 0; i < go.transform.childCount; i++)
   {
       var c = go.transform.GetChild(i);
       if (!c.gameObject.activeSelf) continue;
       total++;
       int3 voxel = grid.WorldToVoxelOnGrid(c.position);
       if (!view.IsWalkable(voxel, 0f)) solid++;
   }
   ```

   `view` 由 `NavWorldExtensions.TryGetNavWorld(world, out view)` 取得，
   `world` 由 `Sample14Bootstrap.m_Manager.World` 取得。

5. 退出播放模式，把三个字段改回 `100 / 0.2f / true`，**不要保存场景**。

## 基线（0.5.0 + 统计快照，未优化）

环境：Apple M5 Pro / macOS，Editor PlayMode，10k 单位，`r=0.15`，投影开。

| 时刻 | 投影耗时 | 扫描 | 越界 | 纠正 | 穿墙率 | sim 总计 |
|---|---:|---:|---:|---:|---:|---:|
| 8.0 s | **8.932 ms** | 10000 | 82 | 82 | 0.8% | 14.66 ms |
| 30.0 s | **8.932 ms** | 10000 | 59 | 59 | 0.6% | 14.91 ms |

两条观察：

- 越界代理只有 60–80 个（0.6–0.8%），却吃掉 8.9 ms —— 说明成本在**每个越界代理的环形搜索**，
  不在全量扫描。每个越界代理最多试 1225 个候选体素（环 0..4 的壳），每个候选一次
  `IsWalkable`，而 `IsWalkable` 每次都要 `World.GetBuffer` 两次（occupancy + distance）。
- `PenetratingAgents` 与探针的「实体占据」计数完全相等，说明当前越界代理全部落在实体内，
  不存在「贴墙但未入墙」的中间态。

## 优化后（0.6.0）

改动：候选判定不再调 `NavWorldView.IsWalkable`（每次调用要两次 `World.GetBuffer`），
改为每 tick 取一次 occupancy / distance 指针 + 裸指针判定（`IsWalkableRaw`），
`RequiredLevelFor` 每代理算一次；环形搜索逻辑与顺序未变。

| 时刻 | 投影耗时 | 峰值 | 扫描 | 越界 | 穿墙率 | sim 总计 |
|---|---:|---:|---:|---:|---:|---:|
| 9.6 s | **2.143 ms** | 2.272 ms | 10000 | 19 | 0.19% | 8.16 ms |
| 24.6 s | **2.185 ms** | 2.339 ms | 10000 | 46 | 0.46% | 8.21 ms |

对比基线：8.932 ms → 2.14–2.19 ms（**4.2×**）；峰值 2.34 ms ≤ 3 ms 验收线。
穿墙率从 0.6–0.8% 降到 0.19–0.46%，仿真总计 14.7–14.9 → 8.2 ms。

行为一致性由 `tests/Ember.Navigation.Tests/NavProjectionRawTests.cs` 锁住（位集边界、
8/16 位距离场、环形扫描顺序、全堵时返回 false、跨环命中）。

## 反例基线（关投影）

同配置关掉投影（`enableProjection = false`），穿墙率随时间单调累积：

| 时刻 | 穿墙率 |
|---|---:|
| 6.5 s | 4.2% |
| 21.6 s | 30.9% |
| 37.5 s | 38.3% |

这就是「不投影 = 允许永久穿墙」的量化版本，`NavProjectionSystem` 的类注释与 README 都要写明。
