# Changelog

All notable changes to Ember Navigation.

[中文](CHANGELOG.md)

## [0.8.2] — 2026-12-16 — Move test build output out of Unity-visible package directories

### Fixed

- **Missing `.meta` warnings in immutable Unity packages**: added `tests/Directory.Build.props` to redirect `.NET` test project `bin` / `obj` outputs to the Unity-ignored `dotnet~/tests/Ember.Navigation.Tests/` directory, and excluded `tests/**` from the runtime project so generated test sources are not compiled into the runtime assembly by default globbing; after removing old artifacts, Unity no longer warns about files without `.meta` under `tests/Ember.Navigation.Tests/bin` and `obj`.

### Changed

- **Dependency update**: align exact dependencies to `com.ember.core` 2.3.2 and `com.ember.collision` 1.2.2; `com.ember.ecs` stays at 1.17.0. Navigation runtime, public API and default behavior are unchanged in this release.

## [0.8.1] — 2026-12-16 — Dependency version alignment

### Changed

- Align exact dependencies to `com.ember.core` 2.3.1 and `com.ember.collision` 1.2.1; `com.ember.ecs` remains 1.17.0. This release only synchronizes dependencies; Navigation runtime, public API and default behavior are unchanged.

### Notes

- Upstream performance notes: consume lifetime events read-only per tick without disposing or caching across ticks (Core); hold the contact index as a single instance, `Rebuild` as needed, `Dispose` when done, and dispose query outputs from the caller (Collision).

## [0.8.0] — 2026-12-16 — Smooth arrival and desired-velocity smoothing

### Added

- **Smooth arrival** (`NavArrivalConfig` / `NavArrivalMath`): off by default (`Enabled = false`). When enabled it applies only to the final waypoint: entering `StopRadius` (default 0.35 m) zeros desired velocity and marks the agent stopped; after stopping, motion resumes only beyond `ResumeRadius` (default 0.7 m); between `StopRadius` and `SlowdownRadius` (default 2.0 m) speed scales linearly. `TeleportDistance` (default 2 m) is combined with `4 × MaxSpeed × dt + 0.001` to detect teleports and reset state. Intermediate waypoints still use `NavConfig.ArriveRadius`.
- **Desired-velocity smoothing** (`NavVelocityConfig` / `NavVelocityMath`): off by default (`Enabled = false`). When enabled, `NavAgentSystem` smooths desired velocity while gathering snapshots, before ORCA avoidance, using `1 - exp(-dt / SmoothingTime)` (`SmoothingTime` in seconds, default `0.1`); output is clamped to the agent's `MaxSpeed`, and a zero target clears history immediately. Smoothing applies to desired velocity and does not change the semantics of post-avoidance actual velocity.
- **Per-entity state and resets** (`NavPathState.Arrival` / `NavDesiredVelocity.VelocityState`): arrival hysteresis and smoothing history reset on first path acquisition, target-signature (final waypoint position + waypoint count) change, or detected teleport; with smoothing disabled, path-agent write-back clears smoothing history. `NavArrivalMath.Reset` / `NavVelocityMath.Reset` are available for explicit resets in custom code.
- **`NavPathFollower.Step` overload**: adds a separate final-waypoint arrival radius; intermediate waypoint behaviour is unchanged.

### Changed

- Update dependencies to `com.ember.core` 2.3.0 and `com.ember.collision` 1.2.0; `com.ember.ecs` remains 1.17.0.

### Notes

- Both new configs are opt-in and preserve previous behaviour when disabled; they apply only to agents in the `NavSteeringSystem` / `NavAgentSystem` pipeline. No performance benchmarks were run for this version, and no performance or sample-validation data is claimed.

## [0.7.7] — Dependency updates

### Changed

- Update dependencies to `com.ember.core` 2.2.0 and `com.ember.collision` 1.1.0; `com.ember.ecs` remains 1.17.0. **No changes to this package's source code** — the bump only keeps exact versions consistent across the dependency chain: UPM resolves by exact version, so this package must follow when upstream moves.

### Notes

- No API changes, no behavioural changes (zero changes to Navigation's own runtime code); existing integrations need no migration.
- No performance benchmarks were run for this version; no estimated numbers are claimed.

## [0.7.6] — Dependency updates

### Changed

- Update dependencies to `com.ember.core` 2.1.12 and `com.ember.collision` 1.0.21. **No changes to this package's source code** — Core 2.1.12 fixes four defects (dual-velocity chunk overwrite race in movement integration, presentation-layer slot leak, spatial-tree inserts without stamp, sync-system query mask) and adds two internal optimizations (batched spatial-index maintenance, per-slot change sync in the presentation layer). The bump only keeps exact versions consistent across the dependency chain — UPM resolves by exact version, so this package must follow when upstream moves.

### Notes

- No API changes, no behavioural changes (zero changes to Navigation's own runtime code); existing integrations need no migration.
- No performance benchmarks were run for this version; no estimated numbers are claimed.

## [0.7.5] — Row-compact neighbor scanning and snapshot gather/write-back

### Changed

- **Row-compact neighbor-grid scanning** (`NavNeighborGrid`): when the grid comes from the production `Build`/`Refresh` counting sort, consecutive cells in a row occupy a contiguous range in `SortedAgents`, so a whole row is scanned once from the first cell's start to the last cell's end instead of reading ranges cell by cell. Traversal order, candidate criteria, and equal-distance neighbor insertion order stay identical to the legacy per-cell contract. The public query signature is unchanged; externally hand-built grids still take the per-cell compatible path (`NavAgentJob.CompactGrid` defaults to 0). Scan-radius rounding and clamping now compare before casting, so very large neighbor distances no longer overflow the integer conversion.
- **Snapshot gather and velocity write-back** (`NavAgentSnapshot`, `NavAgentSystem`): the main thread synchronously calls stateless Burst copy functions per chunk to gather positions, velocities, preferred velocities, radii, and other columns, folding the bounding box and max radius into the same pass; velocities are written back in batches per chunk. Results are bit-identical to the old row-by-row implementation.

### Notes

- Internal optimization with no new public API. ORCA math, wiring order, thresholds, and dependencies are unchanged; existing wiring needs no migration.

## [0.7.4] — Incremental neighbor-grid refresh and redundant ORCA solve skipping

### Changed

- **Incremental neighbor-grid refresh** (`NavNeighborGrid.Refresh` / `NavNeighborGridBuildJob`): when the previous grid build is valid and the grid layout and agent count are unchanged, cell assignments are recomputed from current positions and compared row by row. If all match, count clearing, prefix sums and scatter are skipped. If any changed, counts are adjusted by deltas for exited and entered cells, then prefix sums and scatter are stably rebuilt with the same order-preserving semantics. Any layout or agent-count change, workspace reallocation, empty world or missing config falls back to a full `Build`. Rebuild results are bit-identical to a full build of the same input.
- **Stationary agents skip redundant ORCA solving** (`NavAgentSleepMath`): stationary agents remain in the neighbor grid and still take part in neighbor queries and obstacle checks every frame. Only when actual and preferred velocities are both exactly zero, no static constraint line was generated, and every selected neighbor is exactly stationary and safely separated, the tick's constraint construction and linear program are skipped and zero velocity is written back. Neighbor counts are still recorded. When any condition changes, the original solver path runs in the same tick.

### Notes

- Internal performance optimization with no new public API, no changes to default behavior, system ordering or parameters, no new dependencies, and no migration needed for existing wiring.

## [0.7.3] — Order-preserving grid build and parallel projection

### Changed

- **`NavAgentSystem`**: neighbor-grid construction now runs as a single order-preserving Burst `IJob`
  (`NavNeighborGridBuildJob`); the dependent `NavAgentJob` still solves agents in parallel, and both
  jobs complete within the same `OnTick` along the dependency chain. Grid construction keeps its
  order-preserving semantics (agents within a cell stay sorted by index; counts and scatter match the
  previous implementation). Snapshot gathering reads per-chunk column pointers directly and folds the
  bounding box and max radius into the same pass.
- **Capacity safety for dynamic agent growth**: `m_CellIndices` now grows with agent capacity
  (decoupled from grid allocation), preventing out-of-bounds access when agents are added without the
  grid growing. The grid workspace grows geometrically to avoid reallocating on small bounding-box
  increases.
- **`NavProjectionSystem`**: detection and correction run chunk-parallel in Burst
  (`NavProjectionJob`, one task per chunk); the main thread aggregates the per-chunk stats after
  `Complete` in the same tick. Behavior is unchanged: optional `LinearVelocity` / `LocalToWorld`
  columns are written only when present, corrections stay on the same side and never cross walls,
  projection remains the fallback after integration, and system ordering and default parameters are
  unchanged.

### Notes

- No API or default-parameter changes and no new public API or dependencies; existing wiring remains
  valid, with no migration required. Projects registering systems individually must still register
  `NavProjectionGroup` after integration.

## [0.7.2] — Revalidate clipping at corners

### Fixed

- **`NavWallMath.ClipVelocity` revalidates the clipped path**: after clearing the primary normal, the
  tangent can still run into another wall (L-shaped or block corners). The primary path and candidate
  revalidation now share one segmented test; when the tangent is blocked, candidates fall back axis by
  axis from the original limited velocity, and a 3D double-axis corner keeps the only walkable single
  axis. At most 4 segments per candidate path. This fixes agents being written into an unwalkable voxel
  at a corner and then pulled back 0.3–0.8 m by projection.
- `NavWallConstraintSystem` / `NavWallMath` cost and prediction-range comments now say “at most four
  segments per candidate path”.

## [0.7.1] — Framework dependencies

- Update dependencies to `com.ember.ecs` 1.17.0, `com.ember.core` 2.1.11, `com.ember.collision` 1.0.20. No changes to Navigation runtime code.

## [0.7.0] — Wall constraint: blocked before integration, corrected without crossing walls

### Added

- **`NavWallConstraintSystem`** (registered automatically, last in `NavAvoidanceSystemGroup`): predicts
  `p + v·dt` before integration and clears the velocity's normal component — leaving only the tangent —
  when the predicted position is unwalkable. Positions are **never written into a wall**; agents slide
  along it. At most 4 predicted-voxel segments per candidate path; stationary agents are skipped with
  no query.
- **`NavWallMath`**: `ClipVelocity` / `ExitDirection` / `TryStepToWalkable` / `RemoveNormal` /
  `QuantizeDirection` — pure, allocation-free functions pinned directly by CLI tests (`NavWallMathTests`).
- **`ProjectionTickStats.CorrectedAgents` / `UnresolvedAgents` / `CrossedWallPrevented`**: separates
  "corrected", "still penetrating but kept in place rather than crossing", and "extrapolation refused
  because an occupied voxel blocks the way". `ProjectedAgents` is kept as an alias of `CorrectedAgents`.

### Changed

- **`NavProjectionSystem` now extrapolates same-side, voxel by voxel**: the old "nearest walkable ring
  search" returned the first free voxel, and both sides of a 1.5 m wall lie inside the search range, so
  agents could be snapped to the far side. It now walks ≤ `MaxExitSteps` (3) voxels along the distance-
  field gradient, requires every candidate voxel to be unoccupied, and stays in place when blocked;
  the written position is re-verified.
- A successful correction also **clears the velocity's normal component** (keeping the tangent) and
  **writes `LocalToWorld.c3` in the same tick**, removing the per-frame "push into wall → snapped back →
  push again" step and the one-frame render lag.
- `ProjectionTickStats` gains an 8-argument constructor; the old 5-argument one is kept (new fields take
  0 / mirror `projectedAgents`), so existing diagnostics scripts do not break.
- Projection cost structure changes accordingly: the main path is ≤3 voxel tests per agent; the ring
  search only supplies a direction when the distance-field gradient is zero. In steady state
  `PenetratingAgents` should be 0 and projection is just the full scan.

### Notes

- Projects registering systems individually must place `NavWallConstraintSystem` after all
  velocity writers and before integration; otherwise positions still enter walls and only post-hoc
  projection pulls them back — the jitter case.
- Behaviour is pinned by `NavWallMathTests` (velocity clipping / same-side extrapolation / no wall
  crossing) and `NavProjectionRawTests` (bitset edges, distance field, scan order).

## [0.6.1] — Framework dependencies

### Changed

- Use `com.ember.ecs` 1.16.1, `com.ember.core` 2.1.10, `com.ember.collision` 1.0.19 for the entity and component CRUD improvements in Ember 1.16.1.

## [0.6.0] — Projection: on by default, 4.2× faster

### Added

- **`NavProjectionGroup`**: a system group that contains only `NavProjectionSystem`, turning the
  "must run after integration" ordering rule into something you register. Putting it in the avoidance
  group would run it before integration, so the correction is pushed straight back out.
- **`ProjectionTickStats` / `NavProjectionSystem.LastTick` / `ResetPeak()`**: projection cost is now
  attributable — milliseconds, peak, scanned, penetrating and projected counts — instead of being
  inferred from the on/off delta of the whole simulation.

### Changed

- **Projection is on by default.** The sample registers `NavProjectionGroup` and `enableProjection`
  now defaults to `true`; both READMEs state that not registering it means "permanent wall clipping is
  allowed", with the measured 10k-unit accumulation (4.2% → 30.9% → 38.3%).
- Removed the stale sample rationale ("flow field uses radius × 1.5 while projection uses radius, so
  the two tear a gap and projection stays off") — `Sample14FlowFieldSystem.ClearanceFactor` is 1 now,
  so both use the same threshold.
- Fixed `.gitignore`: the global `*~` rule also matches the `docs~/` directory name, so new files under
  it were silently ignored.

### Performance

- **10k units: projection 8.93 ms → 2.14 ms (4.2×)**, peak 2.34 ms. Cause: every candidate check called
  `NavWorldView.IsWalkable`, which performs two `World.GetBuffer` lookups; a penetrating agent's ring
  search probes up to 1225 candidates, so 60–80 agents cost 9 ms. Now the occupancy/distance pointers
  are fetched once per tick and candidates are checked with raw pointers, with `RequiredLevelFor`
  computed once per agent. Ring order is unchanged, so output is bit-identical.
- Penetration in the same scene: 0.6–0.8% → 0.19–0.46%; total simulation 14.7–14.9 → 8.2 ms.

### Notes

- Measurement method, reproduction steps and before/after data live in
  `docs~/measurements/nav-projection-baseline.md`; behaviour is pinned by `NavProjectionRawTests`
  (bit-set boundaries, 8/16-bit fields, ring order, false when everything is blocked).
- Projection is still a serial per-agent pass — it reads managed-side World buffers (not job-safe).
  No parallelisation this round: after removing the per-candidate lookups, 60–80 penetrating agents
  are well below the 0.1 ms scale.

## [0.5.0] — P9: incremental pathfinding, compact cluster graph, parallel baking

### Added

- **`NavIndexedHeap`**: an indexed binary heap with decrease-key, replacing the lazy-deletion heap used
  by A* and the cluster search. Each node sits in the heap at most once, so the heap capacity drops from
  `voxels × 8` to `max(voxels, 1024)` — the 8× was headroom for duplicate pushes. Memory is O(V) with a
  small constant instead of 8×.
- **`NavBlobCodec`**: compact encode/decode primitives for the blob cluster segments (hand-written
  little-endian; the 10-byte stride is not 4-byte aligned).

### Changed

- **Blob format v3 → v4**: cluster indices (`OtherCluster` / `ClusterA` / `ClusterB`) are stored as
  16-bit when the cluster count is ≤ 65535 and fall back to 32-bit per segment otherwise; the width is
  recorded in the header as `ClusterIndexBits`. Portals go from 12 to 10 bytes and edges from 20 to 16,
  shrinking the cluster segments by 16.7% and the whole blob by 2.2%–8.4%. **v3 files remain readable**:
  the 32-bit path is byte-identical to the v3 native layout, and the width is derived from the version
  rather than trusted from old files. Runtime structs and API are unchanged; expansion happens on load.
- Dependencies raised: `com.ember.core` 2.1.8 → 2.1.9 and `com.ember.collision` 1.0.17 → 1.0.18
  (both are metadata/dependency-only releases with no API changes).

### Performance

- **Cluster edge deduplication: O(portals × edges) → O(portals).** Portals are emitted in pairs, so the
  first occurrence of a key `(a,b)` is always inside cluster a's own portal segment; a single pass with a
  generation-tagged table indexed by cluster id therefore deduplicates without sorting or hashing, and
  its edge order is still first-occurrence order — output stays bit-identical. Worst measured case
  (1.19M portals / 11.5k edges): 1600 ms → 73.3 ms (21.8×).
- **Generation-based pathfinding buffers**: a search no longer clears all of `G` / `Parent`, only the
  nodes it touches. The epoch lives in `NavPathWorkspace` — putting it in the per-tick `Context` would
  restart the counter and collide with stale tags.
- **Slab-parallel distance-field baking**: the grid is split along one axis into slabs aligned to
  8-voxel linear indices, so each slab writes disjoint `distance` / `occupancy` ranges — no atomics,
  deterministic. Measured on a 128×32×128 grid with 100 colliders: 752.6 ms → 64.1 ms (M5 Pro, 18 cores,
  CoreCLR; bit-identical to the serial path). Small grids fall back to serial.
- Distance field / occupancy initialization now writes 64-bit words: 0.14 ms → 0.06 ms.
- Waypoint sweeping no longer allocates `Allocator.Temp` and scans the whole map every frame; it runs
  every 30 ticks with a reused container, and liveness now uses the version-aware `IsAlive(Entity)`.

### Notes

- `ShapeQuery.ClosestPoint` accounts for ~95% of bake time; optimizing the inner loop caps out at ~5%.
  The "x incremental float advance" and "float4 four voxels at a time" variants tried this round were
  **not** kept: the former is only bit-exact for particular voxel sizes, the latter is slower and not
  bit-exact.
- `Parallel.For` does not depend on the Unity runtime, so CLI tests and Unity run the same parallel path.

## [0.4.2] — Package layout: development files hidden from Unity

### Changed

- **The dotnet projects moved into `dotnet~/`, and `docs/` became `docs~/`.** `Ember.Navigation.csproj`
  / `.sln` and `Editor/Ember.Navigation.Editor.csproj` (now `dotnet~/Editor/`) are IDE / command-line
  projects only and are not part of a UPM package; a trailing `~` makes Unity ignore them (they stay
  in git).

- Dependencies raised: `com.ember.core` 2.1.7 → 2.1.8 and `com.ember.collision` 1.0.16 → 1.0.17.

Two supporting project changes:

1. Explicit `<Compile Include="../Runtime/**/*.cs" />` — with the project outside the repository
   root, MSBuild's default glob only sees `dotnet~/` itself, which would otherwise compile zero source
   files while still reporting zero errors.
2. The nested Editor project directory is excluded wholesale
   (`<DefaultItemExcludes>…;Editor/**</DefaultItemExcludes>`) — the AssemblyInfo it generates under
   `dotnet~/Editor/obj/` would otherwise be swept into the main project and trigger CS0579 (duplicate
   attribute).

**No API changes** — Unity-side compilation is unaffected (asmdefs and sources untouched).

## [0.4.1] — the .meta that 0.4.0 missed

### Fixed

- **`tests/Ember.Navigation.Tests/NavWorldViewClearanceTests.cs` had no `.meta`**. Unity **silently
  ignores** every asset without one inside an immutable package folder (`Library/PackageCache`) and only
  logs a warning. A sibling package (`Ember.Collision` 0.3.1) once lost an entire assembly to this.
  Written by the framework-side `tools/stamp-package-metas.py`: the GUID is derived from
  "package name + in-package relative path", so it is idempotent and identical across machines, and
  existing `.meta` files keep their GUID.

### Notes

- No other asset in the package is missing one (`--check` is green). Worth running as a gate before a release.

## [0.4.0] — Flow-field walkability honours the agent radius

### Added

- **`NavWorldView.RequiredLevelFor(agentRadius, distanceBits, maxBakeRadius)`** — converts an agent radius
  into a distance-field quantisation level and is now the single source of truth for the package. The formula
  previously lived inline in `NavWorldView.IsWalkable`, was copied again in `NavPathSystem`, and had to be
  copied a third time by consumers building their own `NavFlowFieldSolver.Context` — three copies drifting
  apart means "one side says walkable, the other says blocked".
- **Radius overloads on the flow-field API**: `SeedFlowSlot` / `StepFlowSlot` / `TryGetFlowNext` /
  `TryExtractFlowPath` each take an extra `agentRadius`. The old signatures remain and are equivalent to
  passing 0 (occupancy only), so existing callers behave exactly as before.
- **`NavConfig.FlowClearanceRadius`** (default `0`) — the clearance radius used by the package's own
  `NavFlowFieldSystem`. Set it to the agent radius (usually `DefaultRadius`) to match `IsWalkable` and the
  projection system.

### Fixed

- **`NavPathSystem` dropped the clearance level on the flow-field fast path**: the A* search used the
  radius-derived `level`, but the follow-up `TryExtractFlowPath` used 0 — the gradient could break on voxels
  that A* considered blocked but the field considered walkable, silently falling back to HPA*. Both now
  share the same `level`.

### Notes

- Seeding, stepping and querying **must use the same radius**: otherwise the field keeps voxels that were
  walkable when seeded but are not when queried, leaving holes the gradient points into. When several agents
  share one field, use the largest radius among them.
- `NavFlowFieldSystem`'s defaults are unchanged (0 = previous behaviour). The package will not silently
  shrink your walkable area: a larger clearance can cut corners into islands (the sample measured a
  1.5x-radius net clearance killing the critical corner voxels).

## [0.3.0] — Debug layers default to paths and targets only

### Changed

- **The scene view now enables only the path layer by default** (waypoint polyline plus the current
  path target); the voxel mesh, region and agent layers default to off.

  The mesh layer used to fill the whole view with sampling steps derived from the target count, and
  the agent layer drew three items per unit (radius circle, current velocity, preferred velocity) —
  a few hundred units meant over a thousand lines burying the information that actually matters:
  where the agent is heading and along which line. Open them individually in the debug window when
  diagnosing road-network topology or avoidance behaviour.

  The switches live in `EditorPrefs`, and `GetBool(key, default)` only reads — changing a default had
  no effect for anyone who had ever touched the settings. A `LayoutVersion` was added: on mismatch the
  four layer switches are cleared (keeping tuned parameters such as `MeshBudget` / `AgentRadius` /
  `DrawPlaneZ`) so the new defaults take effect. **Changing any of those four defaults requires
  incrementing `LayoutVersion`.**

- Dependencies raised: `com.ember.ecs` 1.13.2, `com.ember.core` 2.1.7, `com.ember.collision` 1.0.16.
  No source changes in this package — the bump only keeps the exact versions along the dependency
  chain consistent (UPM resolves exact versions).

## [0.2.24] — Path gizmo no longer draws a phantom line through blocked cells

### Fixed

- **The gizmo connected the agent position straight to `waypoints[CurrentIndex]`.**

  `CurrentIndex` is the waypoint being travelled to, which after smoothing is often twenty-odd
  metres away — so a straight line appeared, cutting across large blocked regions.
  **That is not the path**: the agent follows the polyline, with the look-ahead taken one metre
  along it, and never travels that line. The phantom was highly misleading: it looked exactly
  like "the planner routed through blocked cells".

  It now starts from the **projection onto the polyline** (same convention as
  `NavPathFollower.LookAhead`), and draws the agent's lateral offset as a short separate
  segment in the velocity colour. What is drawn is what the agent actually follows.

### Changed

- Considered adding a "return to path first when laterally off" rule to `NavPathFollower` and
  **dropped it**: the criterion cannot be distinguished from ordinary pure pursuit — the
  measured failure was only 0.39 m off path, while two existing cases deliberately construct
  1 m and 2 m offsets and assert that look-ahead still governs. The real constraint is
  "moving along this axis is blocked", which belongs to the **movement layer** (the consumer
  cancels the blocked axis against the voxel boundary); the follower has no walkability data.

## [0.2.23] — Line of sight now uses a supercover walk; diagonal steps may not cut corners

### Fixed

- **Smoothed paths grazed unwalkable voxels, so agents following them stepped inside.**

  `HasLineOfSight` tested visibility by point-sampling at half a voxel edge. If a segment
  clips an unwalkable voxel over a stretch shorter than the sampling step, every sample
  skips over it and the line is reported clear.

  This is systematic, not occasional: an 8-connected diagonal step is `0.5×√2` long and its
  **midpoint lands exactly on the corner shared by four voxels** — precisely where a blocked
  corner gets clipped. Sampling at half a voxel puts samples at 1/3 and 2/3, straddling it.

  Measured in the consumer project: of 23 path edges, **7 were impassable at the agent's
  radius — and all 7 were reported clear** by the old criterion. An agent following such a
  line steps into an unwalkable voxel, gets stopped by its own wall-slide layer, and never
  recovers.

  Replaced with a **supercover walk**: every voxel the segment passes through is visited;
  where the segment crosses a grid corner, all non-empty combinations of the tied axes are
  checked (at most 7 cells). On grid-aligned geometry this is the common case, not a rarity.

- **Diagonal steps in A* and the flow field were allowed to cut corners.**

  A diagonal move only validated its destination, so the search could hand out paths that
  slip between two walls at their shared corner: both ends walkable, the intermediate cell
  blocked, and any agent with a non-zero radius unable to pass.

  A diagonal move now also validates every **intermediate cell** it grazes (the non-empty
  proper subsets of its components: two in 2D, six in 3D). Applied to `NavAStar.Relax`,
  `NavFlowFieldSolver.Relax` and `NavFlowFieldSolver.TryGetNext`, with the decomposition
  shared in `NavCorner`.

  The same invariant has a second consumer: the fallback pass of `PullString` down to the
  minimum clearance level assumes "adjacent waypoints are always connected in an A* of that
  level". Once A* cuts corners, that assumption breaks — the fallback also fails and the
  whole request is reported as Failed.

### Tests

- Added `NavPathSmootherTests`: corner squeezing, a single blocked neighbor, orthogonal
  steps unaffected, and an end-to-end "adjacent waypoints of an A* path are always visible".

## [0.2.22] — Look-ahead projects onto the incoming segment, no longer cutting corners sideways

### Fixed

- **While still short of the current waypoint, the desired velocity left the path sideways.**

  0.2.20 made the look-ahead project the agent onto the polyline first. But the projection only
  scanned the current waypoint **and later** segments, while `currentIndex` is the waypoint being
  *approached* — the agent is usually still a little short of it. The projection was therefore
  forced onto that waypoint itself, and the look-ahead walked the **next** segment from there,
  sending the direction off to the side:

  ```
  right-angle path (0,0)→(0,10)→(10,10); agent at (0,5) on the straight leg, current waypoint (0,10)
    → desired (0.37, 0.93)   ← cuts toward the far side of the corner
  should be (0, 1)           ← walk straight to the corner first
  ```

  On the field the path itself was fine (measured minimum clearance 0.75 m along its whole length),
  yet the desired velocity pushed the agent into the low-clearance band beside the path — in,
  projected back out, in again: the oscillation seen at corners.

  Fix: the projection now scans from the segment **before** the current waypoint
  (`clamp(currentIndex - 1, 0, lastSegment)`). `currentIndex` is the target waypoint, and the
  segment leading into it is the one under the agent's feet.

## [0.2.21] — The search keeps a clearance margin too, so paths stop cutting wall corners

### Fixed

- **At a right-angle corner the shortest path cut the corner, and the agent oscillated in and out of the forbidden band.**

  Since 0.2.16 smoothing has preferred the "radius × 1.6" level, but the **search still used the
  plain radius**. So in some cases the shortest path found was itself hugging the corner — measured
  on one right-angle corner: the segment's minimum clearance was 0.36 m against an agent radius of
  0.30 m, leaving just **6 cm**. Smoothing cannot open that up (string pulling drops points, it does
  not reroute), so the two-pass scan added in 0.2.17 fell back to the radius level and the path went
  through hugging the corner.

  Sitting that close to the forbidden band makes the agent cross back and forth between a walkable
  and a non-walkable voxel — the observed oscillation at corners, compounded by the wall-avoidance
  steering force pushing in exactly the opposite direction.

  Fix: **the search uses the preference level first and falls back to the radius level** when it
  finds nothing (completeness preserved). Paths keep a margin wherever the map allows, and only
  settle for hugging when nothing wider exists.

  Not covered: the shared flow field is built at level 0 (any non-obstacle voxel is walkable), so
  flow-field paths still hug walls. One field serves agents of several radii, and picking its level
  is a design question left for later.

## [0.2.20] — Path following projects the agent onto the polyline before looking ahead

### Fixed

- **An agent off the path aimed its look-ahead across the corner — grinding against the wall corner and jittering.**

  `NavPathFollower.LookAhead` walked the polyline starting from the **agent's actual position**.
  But the agent is not always on the polyline: avoidance and separation forces push it off.
  The starting point was therefore an off-path point, while the next waypoint could be a dozen
  metres away — walking straight from the off-path point toward it yields a direction unrelated to
  the path, driving the agent into a wall in between.

  Fix: **project the agent's position onto the polyline first (nearest segment), then advance
  along the path from that projection.** The nearest segment is used rather than the first one
  because the polyline may self-intersect, and taking the first would put the projection behind
  the agent.

  One deliberate semantic change: the "agent → path start" leg no longer counts toward the
  look-ahead distance. That leg is not part of the path, and counting it is what made the agent
  charge at an off-path point in the first place. The existing
  `LookAhead_CrossesWaypointBoundary` expectation has been updated to the new semantics.

## [0.2.19] — Scene gizmo anti-corruption fix

### Fixed

- **Intermittent full-screen garbling in the Scene view (same root cause as Collision 1.0.6).**

  The navigation gizmo drawer had the same two pollution sources: GL emitted on non-Repaint
  events and unguarded coordinates. Agent positions / velocities, path request targets and
  waypoint buffers are now finite-checked per entry, with a Repaint gate at the entry point.
  `DrawArrow`'s original `lengthsq < 1e-6` guard compares false against NaN and could not
  stop bad velocities — fixed as well.

## [0.2.18] — The 2D ORCA constraint axis was off by 90°

### Fixed

- **A wall at your side would block forward motion, pinning agents at zero velocity while their preferred velocity was non-zero.**

  A `NavOrcaLine` half-plane is `dot(v, Normal) >= Offset` with `Normal = cross(planeNormal, direction)`.
  The `direction` handed to `FromDirectionPoint` is the **boundary direction**, which sits one in-plane
  90° away from the "away from the obstacle" normal — RVO2 writes exactly `line.direction = (unitW.y, -unitW.x)`.

  The 2D solver passed `unitW` straight through as `direction` in two branches (relative velocity outside
  the cut cone, and the already-overlapping case), rotating the half-plane by 90° so it constrained the
  axis **perpendicular** to the obstacle. Worse, in that branch `Offset` is exactly 0 (the boundary runs
  through the origin), so the linear program's projection of the preferred velocity landed precisely on
  the origin — velocity zero.

  The symptom was thoroughly misleading: the distance field reported the obstacle to the **side**
  (0.00 m along the heading, 2.24 m lateral), so geometry appeared not to block anything, yet the agent
  stayed pinned; setting `TimeHorizonObst` to 0 (no static obstacle constraints at all) released it
  instantly — the problem was never *whether* the constraint was generated, but that it was generated on
  the wrong axis.

  The 3D solver (`NavOrcaMath3D`) uses `normal = unitW` and was already correct. The existing
  `CoincidentAgents_CollisionBranchEscapesAlongRelativeVelocity` test had locked in the rotated axis;
  it now asserts the RVO2 separation axis instead.

## [0.2.17] — Smoothing clearance is a preference, not a gate

### Fixed

- **A\* found a path, yet the request came back `Failed` — a regression introduced in 0.2.16.**

  `PullString` calls two points mutually visible only when **every sampled voxel along the
  segment** has clearance ≥ `requiredLevel`. 0.2.16 raised the smoothing `requiredLevel` from the
  **plain radius** to **radius × 1.6** while the search kept the plain radius. Once the two levels
  differ, a single voxel on the A\* path whose clearance falls between them
  (0.30–0.48 m at radius 0.3 — any slightly narrowed corridor will do) makes visibility fail
  everywhere → `furthest < 0` → `-1` → the request is marked `Failed`. Before 0.2.16 both levels
  were identical, so every path voxel passed by construction and this failure was unreachable.

  Symptoms: the leader stalls in place, every new target cell fails the same way, and no amount of
  retrying helps — while both endpoints pass every immediate-failure check in the package
  (out of bounds / occupied voxel / differing regions), leaving nothing suspicious in the log.

  Fix: **smoothing now scans twice.** The first pass looks for the furthest point reachable at the
  preference level (radius × 1.6); when it finds none it retries at the path-validity level
  (= the A\* level). The preference level therefore only affects *how far a shortcut may jump*,
  never whether the path exists: a narrowed corridor degrades smoothing into keeping more
  waypoints instead of failing the whole request.

## [0.2.16] — String pulling keeps a clearance margin

### Fixed

- **Paths hugged the "barely walkable" boundary, making agents jitter forward and back along walls.**

  `PullString`'s clearance test used a quantized level **exactly equal to the agent radius**, so a
  smoothed path could run one radius away from a wall — precisely the walkability boundary. The
  slightest deviation pushed the agent outside, and because the distance field is quantized
  (8 bits over a MaxBakeRadius of 4 m ≈ 0.016 m per step) its gradient flips between adjacent
  voxels. ORCA's static-obstacle constraint flips with it, showing up as forward/backward jitter,
  most visible on right-angle corners.

  Fix: **smoothing uses the level for radius × 1.6 while the A* search keeps the plain radius.**
  The search is not tightened — a genuinely narrow passage would otherwise become unroutable —
  and tightening smoothing only keeps paths a bit further from walls, falling back to more
  waypoints when it cannot pull.

## [0.2.15] — Planar agents get waypoints on their own motion plane

### Fixed

- **Ground agents received waypoints written on the grid's constant plane; when that plane differs from
  the agent's, path following returns a zero desired velocity outright.**

  The third component of `grid.VoxelToWorld` is **the layer chosen at bake time** (here the grid origin
  is z = -4, so z ≈ -3.75), which sits metres away from the plane the agents actually live on (z = 0).
  `NavPathFollower` assumes the agent is on the path and returns a zero velocity otherwise — so requests
  read `Ready` with waypoints present, yet the agent never moves.

  The defect was masked by another one: before 0.2.13 projected ground agents' velocity back onto the
  motion plane, agents sank all the way to the grid's layer, which happened to be the waypoints' plane,
  so path following worked by accident.

  Fix: waypoints are projected onto the plane **through the agent's current position**
  (`point − n·dot(point − origin, n)`) using the motion-plane normal. 3D bakes are unaffected
  (the normal is zero so `planar` is false). The dimension is inferred from the grid shape, matching
  `NavDynamicObstacleSystem`.

## [0.2.14] — Added the navigation position projection system

### Added

- **`NavProjectionSystem`: pulls agents that left the walkable area back to the nearest walkable voxel.**

  ORCA is a soft constraint — it produces the least-colliding velocity, not a guarantee that the
  result stays inside the walkable area. In a crowd, agents on the outer ring of a formation get
  squeezed into the clearance band along walls, or into the wall itself, and then stay stuck: an
  unwalkable start makes `NavAStar.Begin`'s walkability check fail the request outright, and a
  failure is never retried.

  Measured with a 50-unit formation advancing through its final stretch: of 51 agents, 45 were
  walkable, **5 sat in the clearance band and 1 was inside a wall**, all on the formation's outer
  ring (formation half-width ±3.925 m vs the road's usable half-width of ±3.25 m).

  The search walks outward ring by ring for the nearest walkable voxel (4 rings max), so the
  displacement is minimal and an agent is never thrown through a wall. Only the two axes the grid
  spans are rewritten; the third keeps its value (otherwise the agent is moved onto the grid's
  constant plane).

  **Where to register it**: after your integration system, within the same tick. The package does not
  place it in any system group — integration differs per consumer, so register it yourself:
  `<c>ticker.Register&lt;NavProjectionSystem&gt;();</c>`

## [0.2.13] — Project ground agents' velocity back onto the motion plane

### Fixed

- **Ground agents sank all the way to the navigation bake plane, ending up metres away from the
  gameplay plane in z.**

  The desired velocity comes from path following (`NavPathFollower`), whose waypoints are produced by
  `NavGrid.VoxelToWorld` and therefore carry the **bake plane's** z. `NavLinearProgram2D` returns the
  preferred velocity verbatim when no constraint is active (the plane normal is only used to build
  constraint lines), so that out-of-plane component fed straight into integration.

  Measured on a 2D level (grid origin z = -4): of 51 agents, **30 sat at z = -3.75**, 20 were still
  drifting, and only 1 was still at 0. The consequence is not just a drifted position — the agents'
  colliders and all debug visualization moved with them, which reads as "these don't line up with the
  road".

  Fix: `NavAgentJob` flattens the solved velocity onto the motion plane (`NavPlane.Flatten`).
  Flying agents and 3D bakes are unaffected (the plane normal is zero, so `planar` is false).

## [0.2.12] — Draw 2D grids on a configurable plane

### Fixed

- **The navigation visualization drew on the bake plane rather than the gameplay plane, so it
  appeared offset in perspective views.**

  Here the grid origin is z = -4 (bake plane z ≈ -3.75) while the road sits at z = 0; in a
  perspective scene view the two separate by a wide margin, reading as "same shape as the road,
  but shifted far away".

  For 2D grids (`Grid.Dimensions.z == 1`) the mesh, agents, waypoints and targets are now all drawn
  on a new `DrawPlaneZ` setting (default 0). The debug window exposes it and also reports the bake
  plane's Z so a mismatch is visible.

## [0.2.11] — Fall back to a full-grid A* when HPA* fails

### Fixed

- **When HPA* had no solution but a full-grid search did, the request was marked `Failed`
  (never retried) and agents froze en masse at some cell.**

  The cluster graph and its portals are built at bake time from a **radius-free** walkability test,
  while request searches filter voxels by `Context.RequiredLevel` (derived from `NavAgent.Radius`).
  That leaves a gap: a full-grid A* has a solution — connectivity and clearance are both
  sufficient — but HPA* must cross a portal whose clearance is too tight, so the in-cluster search
  exhausts and returns `SegmentSearchFailed`.

  Measured: a 50-unit formation advancing to cell 10 had all 50 requests `Failed`; after re-arming
  them to `Pending`, 11 succeeded and **39 failed again** — while a union-find over the same
  clearance rule proved a route with 0.753 m of clearance exists between those endpoints
  (0.5 required).

  HPA* exists to be fast, so on failure the search now falls back to a full-grid A*
  (`FindPathExhaustive`, `RestrictNode = -1`), restoring completeness. That is smaller and less
  error-prone than coupling the agent radius into the bake-time portal structures. Only failed
  requests pay for the extra search. `PathStatus.FallbackSuccess` distinguishes a fallback hit from
  a direct HPA* hit.

## [0.2.10] — Binary walkable/blocked coloring for the voxel grid

### Changed

- **The voxel grid switched from four-state wireframe cubes to "green outline = walkable /
  red solid = not walkable".**

  All four states (occupied / insufficient clearance / isolated / walkable) used to be low-alpha
  wireframes and blurred into one mass with no readable boundary. The test is now the binary
  `IsWalkable` (the same function pathfinding uses): walkable cells get a green outline, everything
  else is filled red — so the clearance ring around walls, which agents genuinely cannot enter,
  reads as blocked too.

  Cells are drawn as flat rectangles (`DrawSolidRectangleWithOutline`) rather than cubes, because a
  2D grid has a single voxel layer and only a face shows. The four corners come from a reused
  buffer, not a per-cell allocation.

## [0.2.9] — Navigation debug window and scene visualization

### Added

- **`Ember/Navigation/调试窗口` (Debug Window): per-layer toggles plus voxel / region / request stats.**

  The stats panel reports a request-status histogram (none / pending / in-progress / ready / failed)
  and four-way voxel counts (occupied / isolated / insufficient clearance / walkable). Those two
  numbers answer "why is this agent not moving": a large `Failed` count usually means the target
  landed inside a wall or the request was issued before navigation data was ready, while a
  collapsed walkable count means the navigable area has been fragmented.

  Failures are called out explicitly: `NavRequestStatus.Failed` is never retried by any system.

- **Scene view visualization extended to three layers** (previously walkable voxels only):

  | Layer | Content |
  | --- | --- |
  | Voxel grid | occupied / insufficient clearance / isolated / walkable, optionally colored by region |
  | Agents | agent radius disc + current velocity + ORCA desired velocity (divergence means avoidance) |
  | Paths | waypoint polyline (from the current index) + the current pathfinding target |

### Changed

- Manager resolution is now `NavBakeContext.Manager ?? ECSManager.Active`, so consumers need no
  registration line.
- `NavGizmoDrawer` toggles and budgets moved to `NavDebugSettings` (persisted in EditorPrefs),
  shared by the window and the scene drawer; default mesh budget raised from 4000 to 16000.

## [0.2.8] — Two Editor-side reference fixes for the source package

### Fixed

- **`Ember.Navigation.Editor.asmdef` now references `Ember.Collision.Runtime`.**

  Both `NavBakeWindow` and `NavAnnotationVolumeEditor` in the editor assembly use `Ember.Collision`,
  but the asmdef's references list did not include it. In the DLL era the editor assembly was a
  precompiled binary with Collision's symbols baked in, so this never surfaced; once the repository
  root became the UPM package root and Unity compiled the sources, the missing reference became a
  hard `CS0234`.

- **The bake window now follows Collision 1.0.0's raw-pointer snapshot API.**

  Collision 1.0.0 changed public snapshots from `NativeArray` to raw pointers (an array built by
  `ConvertExistingDataToNativeArray` has a `default` `m_Safety`, so indexing one taken by value
  fails), splitting `VertexPool` into `VertexPoolPtr` (`long`) and `VertexCount` (`int`). That
  change updated `NavRuntimeBake` but missed `NavBakeWindow`; the source-package layout surfaced it
  as `CS1061` at compile time.

## [0.2.7] — Package repository moved to ECS-Navigation.git

### Changed

- **The package repository moved from `Ember-Navigation.git` to `ECS-Navigation.git`, and the repository
  root is now the UPM package root.**

  The source repository and the package repository merged into one: the source repository went
  public and is now itself the UPM package, while the separate package repository was deleted.
  One codebase, one history — no sync step, no chance of the copy drifting.

  The layout follows Unity's package conventions:

  | Before | After | Why |
  | --- | --- | --- |
  | `src/` | `Runtime/` | pairs with `Ember.Navigation.Runtime.asmdef` |
  | `libs/` | `Libs~/` | the `~` suffix makes Unity ignore it; otherwise `Unity.Burst.dll` is imported as a package plugin and collides with `com.unity.burst` |
  | `tests/` | `tests/` (now with an asmdef) | `defineConstraints = UNITY_INCLUDE_TESTS`, otherwise the tests get compiled into the package |
  | the package repo's `package.json` / README / CHANGELOG / LICENSE | repository root | — |

  Every asset now has a `.meta`. Unity **silently ignores** assets without one inside an immutable
  package folder, emitting only a console warning — a source package has hundreds of assets, and
  each missing `.meta` is a missing file.

  **Consumers must update their manifest URL**:

  ```
  - https://github.com/NormanYUE/Ember-Navigation.git
  + https://github.com/NormanYUE/ECS-Navigation.git
  ```

  Delete `Library/PackageCache` afterwards, or UPM will not re-resolve.

- Dependencies raised: com.ember.ecs 1.13.0, com.ember.core 2.1.4, com.ember.collision 1.0.4

## [0.2.6] — Ships as a source package (no more precompiled DLL)

### Changed

- **The package now carries `Runtime/**/*.cs` instead of `Runtime/*.dll`.**

  **Why**: `[BurstCompile]` inside a precompiled DLL is never processed by Unity's Burst ILPP —
  that pipeline only runs over assemblies Unity itself compiles. In practice 22 jobs (Collision 19,
  Navigation 1, Core 2) reported `not a known Burst entry point` at runtime and fell back to the
  managed path. As a source package Unity compiles them, and the pipeline applies.

  **Also fixed by this**:
  - Unity-side symbols such as `#if ENABLE_UNITY_COLLECTIONS_CHECKS` are **actually defined** when
    compiling source, so a block inside such a guard can no longer be dead code (that is exactly how
    `Ember.Collision` shipped a broken pipeline)
  - No more hand-maintained `.meta` files in the package repo (the root cause of the 0.3.1 / 0.3.2
    incidents)
  - Consumers get readable, debuggable, steppable source

  **No consumer change required**: the package URL is unchanged and so is the public API.

- `Runtime/Ember.navigation.Runtime.asmdef` now points `precompiledReferences` at **`Ember.dll`**
  (the framework still ships precompiled) instead of its own DLL. `references` explicitly lists the
  Unity-side dependencies (`Unity.Collections` / `Unity.Mathematics` / `Unity.Burst`) and the
  upstream Ember assemblies.
- Added the missing `com.unity.collections` dependency — a DLL package compiled against dotnet-side
  `libs/Unity.Collections.dll` never had to declare it; a source package must.
- Dependencies raised: com.ember.ecs 1.13.0, com.ember.core 2.1.3, com.ember.collision 1.0.3

### Notes

- Sync tool: `Ember.Framework/tools/deploy-package-sources.py` (source repo → package repo, with
  deterministic `.meta` generation). See the root `CLAUDE.md` for the release flow.
- Not verified: Unity runtime. The cross-package precompiled reference (`Ember.dll`) in the asmdef
  still needs to resolve inside Unity.

## [0.2.5] — Fix: five buffers never had their length set

### Fixed

- **`FlowSlots`, `Distances`, `HeapCosts`, `HeapVoxels` and the waypoint buffer were all created
  with a capacity but never given a length.**

  `World.CreateBuffer<T>(initialCapacity)` sets only the **capacity**; the logical length is **0**.
  None of those five sites called `ResizeBuffer`, yet every consumer takes `UnsafePtr` and indexes
  by count — the memory is allocated to capacity, so **nothing ever threw**. Each was one step away
  from silently reading an empty span. Collision's equivalent (`DiagnosticFlags`) did throw; see
  Collision 1.0.2.

  All five now use `World.CreateSizedBuffer<T>(n)` (new in Ember 1.13.0), which sets the length as
  it creates.

- **`NavWorldView.FlowSlots()` now checks the length**: it returns `null` when the span from
  `GetBuffer` is shorter than `FlowSlotCount`, instead of handing out a pointer derived from an
  empty span.

### Changed

- Dependencies raised to `com.ember.ecs` 1.13.0, `com.ember.core` 2.1.2 and
  `com.ember.collision` 1.0.2.

### Notes

- Not verified: Unity runtime. Compilation and all 89 tests pass on the CLI.

## [0.2.4] — Fix: ORCA cross-element reads need [NativeDisableParallelForRestriction]

### Fixed

- **`NavAgentJob` no longer throws `IndexOutOfRangeException: Index N is out of restricted
  IJobParallelFor range`.**

  `IJobParallelFor` restricts every `NativeArray` field to `[index, index]` by default. This job
  reads across elements by neighbour index, so four fields gained
  `[NativeDisableParallelForRestriction]`:

  | Field | Access site |
  | --- | --- |
  | `NeighborIndices` | `NeighborIndices[neighborOffset + i]` |
  | `Positions` / `Velocities` / `Radii` | `Positions[other]` / `Velocities[other]` / `Radii[other]` |

  The remaining fields are only accessed at `index` (`Modes` / `MaxSpeeds` / `Preferred` /
  `NewVelocities` / `NeighborCounts`), or only through raw pointers (`NeighborDists` /
  `NeighborDistances` / `Lines` / `Scratch` — raw pointers get no range check), and need no
  attribute.

  After the previous round changed `GetUnsafePtr` to `GetUnsafeReadOnlyPtr` at the top of the
  method, the failure point moved down to the indexer — which is why this only surfaced now: it is
  the next restriction in the same method.

### Changed

- Dependency `com.ember.collision` raised from 1.0.0 to **1.0.1** (which turns the silent null
  pointer on a capacity shortfall into a throw naming the accessor).

### Notes

- Not verified: Unity runtime. The CLI verifies compilation and all 89 tests.

## [0.2.3] — Fix: write pointer on ORCA read-only arrays; follow Collision 1.0.0

### Fixed

- **`NavAgentJob` no longer throws `declared as [ReadOnly] in the job, but you are writing to it`.**

  The job called `GetUnsafePtr()` on six `[ReadOnly]` fields
  (`CellStarts` / `CellCounts` / `SortedAgents` / `Positions` / `Radii` / `NeighborDists`).
  `GetUnsafePtr` goes through `AtomicSafetyHandle.CheckWriteAndThrow`, and the job system has
  already made those fields' handles read-only, so the throw is unconditional. Switched to
  `GetUnsafeReadOnlyPtr()` — available since Collections 2.x, confirmed present in both the 2.4.3
  and 6.6.0 assemblies.

  This is purely a coding mistake, unrelated to the Unity or Collections version.

### Changed

- Dependency `com.ember.collision` raised from 0.3.2 to **1.0.0**. That release turned the body
  snapshot and both query entry points from `NativeArray` into raw pointers (see the Collision
  changelog: a `NativeArray` built over foreign memory always has a `default` handle). Both
  consumers here were updated:
  - `NavRuntimeBake.GatherColliders` now takes raw pointers
  - `NavDynamicObstacleSystem` now takes raw pointers; the snapshot copy uses
    `UnsafeUtility.MemCpy` instead of `NativeArray.Copy`
- **This package's own public API is unchanged** (`NavRuntimeBake.GatherColliders` keeps its
  signature).

### Notes

- Not verified: Unity runtime. The CLI verifies compilation and all 89 tests.

## [0.2.2] — Fix: unregistered component type when systems are constructed before the World

### Fixed
- **Registering `NavSystemGroup` / `NavAvoidanceSystemGroup` in the documented assembly order no longer
  throws `unregistered component type`.**

  `SystemTicker.Register` **constructs systems immediately**, and in the documented example that happens
  before `ECSManager.Start()` — and therefore before the `World` exists. Component type registration,
  however, only happened inside the `World` constructor. Any system whose field initializer builds an
  `EntityQuery` (`ComponentMask.With<T>()` reads `ComponentTypeRegistry` on the spot) therefore threw on
  the first run in a fresh AppDomain.

  Affected: `NavFlowFieldSystem`, `NavRequestSystem`, `NavSteeringSystem`, `NavAgentSystem`,
  `NavPathSystem`. Their query fields lost the initializer and `readonly` and are now built in
  `OnCreate()`, which `SystemTicker.Init` calls after the `World` is constructed; `BuildAccess` runs
  right after, and `DeclareAccess` does not depend on those fields.

### Changed
- Dependencies raised to `com.ember.ecs` 1.12.0, `com.ember.core` 2.1.1 and `com.ember.collision` 0.3.2
  — all three fix the same defect, and UPM resolves exact versions, so not following the bump means not
  getting the fix.

## [0.2.1] — Depends on Ember.Collision 0.3.1

### Fixed

- Raised the `com.ember.collision` dependency from 0.3.0 to 0.3.1. UPM resolves dependencies to
  **exact versions**, and 0.3.0 shipped without `.meta` files — Unity then ignores its
  `Ember.Collision.dll`, so `Ember.Navigation.dll` fails with
  `Unable to resolve reference 'Ember.Collision'` and the whole assembly stays unloaded.

## [0.2.0] — Editor tooling ships with the package

### Added

- **`Editor/Ember.Navigation.Editor.dll`**: the bake window, `NavAnnotationVolume` scene editing and
  navmesh visualisation now ship with the package. 0.1.0 carried the runtime DLL only, so it could not
  bake navigation data at all.

  Unity treats a folder named `Editor` specially — DLLs under it go into the editor-only assembly set
  automatically, so no asmdef is needed. The layout mirrors `Ember.Package/Editor/`.
  The DLL's `platformData` explicitly disables `Any` and enables only `Editor`, so the runtime never
  loads it by accident.

### Notes

- The editor DLL is compiled against Unity 2022.3's `UnityEditor`. Every API it uses
  (`EditorWindow` / `Handles` / `MenuItem` / `EditorPrefs` / `AssetDatabase` / `SerializedProperty`)
  exists in both 2022 and 6, so the older target is the safe build choice.

## [0.1.0] — First release: baking, hierarchical pathfinding and two-tier ORCA

### Added

**Baking (one pipeline shared by offline and runtime)**
- `NavVoxelizer`: per-voxel minimum signed distance to every collider (via `ShapeQuery.ClosestPoint`).
  Distance-field precision drives walkability, wall-hugging normals and path-smoothing clearance.
- `NavRegionLabeler` labels globally connected regions; `NavTileLocalLabeler` labels locally connected
  components inside each tile — **the HPA\* node granularity is a tile-local connected component, not a
  (tile, global region) pair**: the latter is not guaranteed to be connected inside a tile, so the
  intra-cluster A\* could never reach a portal on the far side.
- `NavClusterGraphBuilder` builds the cluster graph and bidirectional portals.
- `NavBaker` bakes in two phases (Plan sizes everything, Bake fills it); `NavBlobWriter` / `NavBlobReader`
  handle the 8-byte-aligned segmented blob (magic `NAVB`, version-checked).
- The distance field is stored quantized to levels (8-bit 0–255 / 16-bit 0–65535) with full scale at
  `MaxBakeRadius`.

**Pathfinding**
- `NavFlowFieldSolver`: multi-source Dijkstra flow field, advanced across frames, lazy-deletion heap,
  ties broken by ascending voxel index for determinism.
- `NavAStar` for intra-cluster voxel search; `NavHpaPathfinder` for hierarchical search (cluster-level
  plus intra-cluster connections).
- `NavPathSmoother`: string pulling by sampling the distance field at half-voxel steps instead of
  casting rays per segment.
- `NavDistanceField`: sampling and central-difference gradient — the geometry source for static-obstacle
  constraints, needing neither shape queries nor rays against obstacles.

**Avoidance**
- `NavOrcaMath` / `NavOrcaMath3D` build constraints with RVO2 / RVO2-3D semantics: 2D uses the cut-off
  circle and the two tangent lines, 3D uses the cone's tangent plane. Static obstacles take full
  responsibility, agents split it evenly.
- `NavLinearProgram2D` ports RVO2's `linearProgram1/2/3` (incremental half-plane intersection plus a
  projection-line fallback that always preserves static-obstacle constraints).
- `NavLinearProgram3D` uses exact vertex enumeration: the boundary of the convex feasible region consists
  of plane patches, sphere patches and their intersections, so the optimum is always in the enumerated
  set — deterministic and provably optimal.
- `NavNeighborGrid`: uniform-grid neighbour query (counting-sort table build, reusing `BlockScan`).
  The scan radius is derived from the actual query radius, and 2D mode pins the inactive axis at build time.

**Systems**
- Fixed ticker (`NavAvoidanceSystemGroup`): `NavSteeringSystem` (path following → desired velocity) and
  `NavAgentSystem` (neighbour query + ORCA → `LinearVelocity`).
- Variable ticker (`NavSystemGroup`): `NavDynamicObstacleSystem`, `NavRequestSystem`, `NavFlowFieldSystem`,
  `NavPathSystem`.
- The dual budget is split in two: a count cap at request scheduling and a time cap during path solving,
  whichever is reached first.
- The flow-field cache is keyed by target voxel, evicted LRU, advanced across frames, and invalidated
  automatically when the distance-field epoch changes.

**Runtime**
- `NavRuntimeBake` bakes static colliders from the collision world's current-frame snapshot rather than
  rescanning the scene.
- `NavDynamicObstacleSystem` performs local invalidation for dynamic obstacles: only the affected voxel
  block's distance field and occupancy bits are recomputed.
- `NavBakedAsset` / `NavBakedAssetLoader` store the blob as a ScriptableObject and load it at runtime.

**Editor** (source is included in the package; pull it into your Unity project yourself)
- Bake window (bakes from the running collision world in Play mode and saves the artifact).
- `NavAnnotationVolume`: an axis-aligned AABB that overrides walkability or scales path cost, draggable
  in the scene view.
- Navmesh visualisation: the sampling stride is derived from a target draw budget so million-voxel grids
  do not stall the editor.

### Notes

- Depends on `com.ember.ecs` 1.11.0, `com.ember.core` 2.1.0, `com.ember.collision` 0.3.0.
- **The systems and jobs are not verified under the CLI** — they need the Unity runtime and must be
  exercised in the Unity Test Runner. The algorithm cores (geometry, ORCA, both linear programs, the
  neighbour grid, path following, the distance field) do have pure-logic test coverage.
- The distance-field solvers currently interpret 8-bit levels only; 16-bit needs the level width
  parameterised in the solvers first.
- Annotation volumes are axis-aligned world AABBs; rotation does not participate in the test. Stack
  several axis-aligned blocks when you need a slanted region.
