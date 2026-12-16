# Ember Navigation Manual

Navigation for the Ember ECS framework: navmesh baking, hierarchical pathfinding and two-tier ORCA avoidance.

- Built on Ember's job scheduling and Burst; zero allocation on hot paths
- Distance-field representation — one bake serves any agent radius (`distanceField[v] >= r` means walkable)
- Unified 2D / 3D: ground agents solve in the navigation plane, flying agents solve in true 3D

## Installation

Add the dependency to your `manifest.json`:

```json
"com.ember.navigation": "https://github.com/NormanYUE/ECS-Navigation.git"
```

Depends on `com.ember.ecs` 1.17.0, `com.ember.core` 2.3.2 and `com.ember.collision` 1.2.2.

> **Dependency and build note (0.8.2)**: this release aligns `com.ember.core` 2.3.2 and `com.ember.collision` 1.2.2 and moves `.NET` test build outputs to the Unity-ignored `dotnet~/tests/` directory; Navigation runtime behavior is unchanged. For the upstream performance updates, consume lifetime events read-only after their ticker runs (do not cache across ticks or dispose them), and hold the contact index as a single caller-owned instance: `Rebuild` as needed, `Dispose` when done, and dispose query output containers.

> **Unity 2022 cannot pull this on Apple Silicon with CLT 27.0**: the UPM helper process is x86_64 while
> the new CLT ships an arm64-only `libxcrun`. Install a forwarding shim or move to Unity 6.

## Wiring up

A navigation agent needs a fixed component set, **all added at creation time** (navigation systems never
add or remove components mid-flight):

```csharp
var entity = world.CreateEntity();
world.AddComponent(entity, new LocalTransform(position, quaternion.identity, 1f));
world.AddComponent(entity, new LinearVelocity(float3.zero));   // Ember.Core
world.AddComponent(entity, new NavAgent(radius: 0.5f, maxSpeed: 3.5f, mode: NavAgentMode.Ground));
world.AddComponent(entity, new NavRequest { Target = target, Status = NavRequestStatus.None });
world.AddComponent(entity, new NavPathState());
world.AddComponent(entity, new NavDesiredVelocity());
```

Register the system groups on two tickers:

```csharp
manager.GetTicker(updateIdx).Register<NavSystemGroup>();          // pathfinding: variable step
manager.GetTicker(fixedIdx).Register<NavAvoidanceSystemGroup>();  // avoidance: fixed step
manager.GetTicker(fixedIdx).Register<MotionSystemGroup>();        // integration, after avoidance
```

ORCA's time-horizon prediction needs a stable step, so the avoidance chain runs on the fixed ticker.
Integration uses `Ember.Core`'s `MotionSystemGroup`; skip it if your project already has its own.

When all three packages (Ember.Core / Ember.Collision / Ember.Navigation) are used together, the recommended
cross-package pipeline order outside the Navigation groups is
`MotionSystemGroup` → `TransformSystemGroup` → `CollisionSystemGroup` (its gather job generates `BoundingVolume`) →
`SpatialSystemGroup` → `PresentationSystemGroup`; the Navigation system groups still wire onto their tickers
as described above.

Since 0.7.3, neighbor-grid construction runs as a single order-preserving Burst job, avoidance solving
runs in parallel after it, and projection detects and corrects agents in parallel per chunk. The ticker
wiring above is unchanged — projection must still be registered after integration.

Since 0.7.4, when the previous grid build is valid and the grid layout and agent count are unchanged,
the neighbor grid verifies cell assignments row by row. If all assignments match, count rebuilding,
prefix sums and scatter are skipped. If any cell changes, counts are adjusted by delta and prefix sums
and scatter are rebuilt in order-preserving fashion. Any layout or agent-count change falls back to a
full rebuild. During avoidance, stationary agents still take part in neighbor queries and obstacle checks
every frame. Only when actual and preferred velocities are both zero, there is no static constraint, and
selected neighbors are stationary and safely separated, the redundant ORCA solve for that tick is skipped
and zero velocity is written back. When any condition changes, the original solver path resumes in the
same tick. This is an internal optimization with no public API change, unchanged wiring order and
default behavior, and no migration needed.

Since 0.7.5, when the grid comes from the production counting sort, neighbor queries scan a whole row at
once: consecutive cells in a row occupy a contiguous range, scanned from the first cell's start to the
last cell's end. Traversal order and equal-distance neighbor ordering match the legacy per-cell contract.
The public query signature is unchanged, and externally hand-built grids still take the per-cell
compatible path. Snapshot gathering now calls stateless Burst copy functions synchronously per chunk on
the main thread, folding the bounding box and max radius into the same pass; velocities are written back
in batches per chunk. This is an internal optimization; ORCA math, wiring order, and thresholds are
unchanged, and no migration is needed.

The last system in `NavAvoidanceSystemGroup` is `NavWallConstraintSystem`: before integration it
predicts `p + v·dt` and, when the destination is unwalkable, clears the velocity's normal component and
keeps only the tangent, so positions are never written into a wall. The clipped tangent and axis-fallback
candidates are revalidated with the same segment test (at most 4 segments per candidate path): at a
corner, a tangent that runs into the other wall is replaced by an axis that can actually be travelled,
instead of being released into the wall. If you register systems individually, place it **after every
velocity writer and before integration**; otherwise it is not wired in — positions still enter walls and
only post-hoc projection pulls them back (jitter).

### Projection (anti-wall-clipping) — fallback, **still register it**

Register the projection group after integration:

```csharp
manager.GetTicker(fixedIdx).Register<NavProjectionGroup>();   // must come after integration
```

**It is now the fallback, not the primary defence**: `NavWallConstraintSystem` keeps positions out of
walls before integration; projection covers what it cannot — a missing velocity constraint, teleports,
spawns inside a wall, bake changes.

**Corrections never cross a wall**: the agent is extrapolated voxel by voxel along the same side given by
the distance-field gradient (≤3 steps), and every candidate voxel must be unoccupied. If it cannot get
out, it **stays in place** and counts in `ProjectionTickStats.UnresolvedAgents` — never snapped to the
far side. A successful correction also clears the velocity's normal and writes `LocalToWorld` in the same
tick, so rendering does not lag a frame. `CrossedWallPrevented` counts extrapolations refused because an
occupied voxel blocked the way — an immunity counter, not a problem counter.

**Ordering matters**: projection reads post-integration positions. Folding it into
`NavAvoidanceSystemGroup` would run it before integration, so the correction is immediately undone.

**Cost**: in steady state penetration should be 0 and projection is just the full scan of one voxel test
per agent (the earlier 10k-unit baseline was 2.1 ms, 2.4 ms peak, including the old correction path;
historical data only). Without projection there is no fallback for cases the velocity constraint cannot
cover; if you disable it, document that decision.

## Smooth arrival and desired-velocity smoothing (0.8.0, off by default)

Both configs are opt-in; when disabled the previous behaviour is unchanged. Enable them on the `NavConfig` singleton:

```csharp
Entity configOwner = world.GetOrCreateSingleton<NavConfig>();
NavConfig config = world.GetComponent<NavConfig>(configOwner);

config.Arrival = NavArrivalConfig.Default;
config.Arrival.Enabled = true;
config.VelocitySmoothing = NavVelocityConfig.Default;
config.VelocitySmoothing.Enabled = true;

world.SetComponent(configOwner, config);
```

### Smooth arrival (`NavArrivalConfig`)

When enabled, the slowdown band and stop hysteresis apply only to the path's **final waypoint**;
intermediate waypoints still advance using `NavConfig.ArriveRadius`, while the final arrival test uses
`StopRadius`. All distance fields are in metres:

| Field | Default | Meaning |
| --- | --- | --- |
| `StopRadius` | 0.35 | At or within this distance from the goal, desired velocity becomes zero and the agent is marked stopped |
| `ResumeRadius` | 0.7 | Once stopped, movement resumes only after distance exceeds this value (hysteresis with `StopRadius`) |
| `SlowdownRadius` | 2.0 | At or beyond this distance speed is full; between `StopRadius` and `SlowdownRadius` speed scales linearly |
| `TeleportDistance` | 2.0 | A per-tick displacement above `max(TeleportDistance, 4 × MaxSpeed × dt + 0.001)` counts as a teleport |

After resuming, speed uses the same `StopRadius`–`SlowdownRadius` scaling. Radii are sanitized to finite
non-negative values with `StopRadius <= ResumeRadius <= SlowdownRadius` enforced before use. With the
config disabled, the original goal-arrival logic runs unchanged.

### Desired-velocity smoothing (`NavVelocityConfig`)

When enabled, `NavAgentSystem` smooths each agent's desired velocity while gathering snapshots, **before**
neighbor-grid construction and the ORCA avoidance solve:

`alpha = 1 - exp(-dt / SmoothingTime)` (`SmoothingTime` in seconds, default `0.1`; `<= 0` or non-finite falls back to passthrough)

- The first sample (uninitialized history) adopts the target immediately; output is clamped to the agent's
  `MaxSpeed`, so it never exceeds the speed limit.
- A near-zero target or `MaxSpeed <= 0` outputs zero and clears the history immediately, preventing residual
  creep after stopping.
- Smoothing only changes the desired velocity fed to ORCA; the actual `LinearVelocity` is still decided by
  avoidance, wall constraints and integration.

### State resets and limits

- Per-entity state lives in `NavPathState.Arrival` and `NavDesiredVelocity.VelocityState`; there is no static state.
- `NavSteeringSystem` resets arrival hysteresis (`Stopped = false`) and desired-velocity smoothing history
  on first path acquisition, when the target signature (final waypoint position + waypoint count) changes,
  or when a teleport is detected; `Stopped` is also cleared when not on the final waypoint. With
  `VelocitySmoothing` disabled, path-agent write-back clears smoothing history. For manual resets use
  `NavArrivalMath.Reset` / `NavVelocityMath.Reset`.
- Automatic resets and goal slowdown only cover agents with a non-empty path followed by
  `NavSteeringSystem`; agents writing `NavDesiredVelocity` directly still pass through `NavAgentSystem`
  smoothing, but do not get target/teleport auto-resets and must manage state themselves.
- Arrival stop zeros the desired velocity rather than skipping downstream systems; ORCA and wall constraints
  still run, so the pre-integration actual velocity may still be changed by avoidance or constraints.
- The target signature includes only the final waypoint position and waypoint count: replanning to the same
  goal with the same waypoint count may not trigger an automatic reset (unless detected as a teleport). Call
  `Reset` explicitly when precise control is needed.

## Baking

**Offline**: the editor window `Ember/Navigation/烘焙窗口`. Baking runs in Play mode — the colliders live
in the ECS world, which does not exist in edit mode. The result is saved as a `NavBakedAsset`.

**Runtime**:

```csharp
using var workspace = new NavRuntimeBakeWorkspace();
var colliders = new NativeArray<NavBakeCollider>(capacity, Allocator.Temp);

int count = NavRuntimeBake.GatherColliders(world, staticOnly: true,
    (NavBakeCollider*)colliders.GetUnsafePtr(), colliders.Length);

NavRuntimeBake.BakeAndLoad(world, input, (NavBakeCollider*)colliders.GetUnsafePtr(), count,
    vertexPool, vertexPoolLength, workspace);
```

**Static colliders only**: baking dynamic obstacles would freeze moving geometry into the distance field.
They are handled by `NavDynamicObstacleSystem` through local invalidation instead.

Keep the bake parameters aligned with `NavConfig` — if the two disagree, the runtime solvers will expand
neighbours with the wrong connectivity.

## Annotations

Attach a `NavAnnotationVolume` in the scene to mark an axis-aligned world AABB:

| Mode | Effect |
| --- | --- |
| `ForceWalkable` | Overrides the distance field's blocked verdict |
| `ForceBlocked` | Forces blocked |
| `None` | Cost multiplier only (0.5 fast, 3 slow) |

Only the position participates; rotation does not. `Aabb` is axis-aligned by definition — stack several
axis-aligned blocks when you need a slanted region.

## Runtime queries

Flow-field gradients can be queried directly, without waiting for pathfinding:

```csharp
if (world.TryGetNavWorld(out var nav) && nav.IsReady)
{
    bool walkable = nav.IsWalkable(voxel, agentRadius);
    int region = nav.RegionAt(voxel);
    bool blocked = nav.IsOccupied(voxel);

    // Flow-field gradients: seed / step / query must all get the same clearance radius
    nav.SeedFlowSlot(ref slot, targetVoxel, nav.Generation, agentRadius);
    nav.StepFlowSlot(ref slot, popBudget, agentRadius);
    if (nav.TryGetFlowNext(ref slot, worldPosition, out var next, agentRadius))
    {
        // next = the next waypoint (voxel centre)
    }

    // Only needed when you write your own Burst sampling job: same level, do not recompute it
    var state = nav.StateSnapshot;
    int requiredLevel = NavWorldView.RequiredLevelFor(
        agentRadius, state.DistanceBits, state.MaxBakeRadius);
}
```

## Tuning (the `NavConfig` singleton)

| Field | Meaning |
| --- | --- |
| `Dimension` | XY / XZ for 2D, XYZ for 3D |
| `VoxelSize` | Voxel edge in metres; start at 0.25–0.5 and calibrate on device |
| `MaxBakeRadius` | Largest supported agent radius; full scale of the distance field |
| `RequestBudgetPerFrame` / `RequestBudgetMs` | Dual budget: count and time, whichever comes first |
| `TimeHorizon` / `TimeHorizonObst` | ORCA time horizons (agent-agent / static obstacle) |
| `MaxNeighbors` | Maximum neighbours per agent in ORCA |
| `FlowFieldCacheSize` / `FlowFieldPopBudget` | Flow-field cache slots and per-frame pop budget |
| `FlowClearanceRadius` | Clearance radius (m) for building / querying flow fields. 0 = occupancy only (default); set the agent radius to match `IsWalkable` |
| `ArriveRadius` / `LookAheadDistance` | Path-following arrival radius and look-ahead distance (m) |
| `Arrival` | Smooth-arrival config (`NavArrivalConfig`, off by default); see “Smooth arrival and desired-velocity smoothing” |
| `VelocitySmoothing` | Desired-velocity smoothing config (`NavVelocityConfig`, off by default); see the same section |

## Known limits

- **The systems and jobs are not verified under the CLI** — they need the Unity runtime and must be run in
  the Unity Test Runner. The algorithm cores do have pure-logic test coverage.
- The distance-field solvers currently interpret 8-bit levels only; 16-bit needs the level width
  parameterised in the solvers first.
- `NavHpaPathfinder`'s `LastStatus` / `DebugLastSegment*` are static state and will overwrite each other
  across multiple Worlds; move them into `Context` before parallelising.
- Editor tooling (bake window, annotation editing, navmesh visualisation) ships with the package as
  `Editor/Ember.Navigation.Editor.dll`; no source copying required.

## Notes

- Versions use plain `a.b.c`.
- The repository root is the package root (`package.json`, `Runtime/`, `Editor/`, `tests/`), shipped as
  source; `dotnet~/`, `docs~/` and `Libs~/` are development-only folders that Unity skips by the `~` convention.
