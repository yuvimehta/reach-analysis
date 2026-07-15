# Phase-wise Plan

Build order for the pipeline in `final_architecture.md`. Each architecture stage maps to a
phase; phases are ordered by dependency so every phase only relies on earlier ones. A phase is
"done" when its check passes.

```mermaid
flowchart LR
    P0["Phase 0\nFoundations"] --> P1["Phase 1\nCollision subroutine"]
    P0 --> P2["Phase 2\nPose generation"]
    P1 --> P3["Phase 3\nrun() reachability"]
    P2 --> P3
    P3 --> P4["Phase 4\noptimize() neighbor pass"]
    P3 --> P5["Phase 5\nOutputs"]
    P4 --> P5
    P5 --> P6["Phase 6\nInteractive viz (Display modes)"]
    P3 --> P6
```

---

## Phase 0 - Foundations (Inputs + data model)
*Prerequisite for everything; not a standalone architecture stage but every stage needs it.*

- Config loader (YAML): `seed_state`, `radius`, thresholds, `touch_links`.
- Core data types: target pose, per-pose record (`reached`, `score`, best solution).
- `ReachDatabase`: serialize / deserialize, resumable (skip already-solved poses).

**Note:** URDF loading is *not* a Phase 0 foundation. Mirroring REACH, the core library never
loads a URDF; it is parsed where consumed - the collision subroutine (Phase 1) and IK solver
(Phase 3).

**Depends on:** nothing.
**Check:** write a record, reload the DB from disk, assert the record round-trips and a
half-finished run resumes without re-solving completed poses.

---

## Phase 1 - Collision subroutine (kept explicit)
*Architecture: "Collision subroutine".*

- Load collision params from URDF.
- Take joint angle -> update collision matrix (allowed-collision / `touch_links`).
- Build self-collision geometry -> sample to points.
- Check whether points share space with another mesh.

**Depends on:** Phase 0 (`touch_links` config). Loads the URDF itself (URDF is consumed here, not in Phase 0).
**Check:** a known colliding pose returns collision; a `touch_links` pair is ignored.

---

## Phase 2 - Pose generation (Stage 1: `TargetPoseGenerator` plugin)
*Architecture: "Stage 1 - Pose Generation". Parallel to Phase 1.*

- Load mesh with **scale/units validation guard**.
- Sample to 3D points -> cluster by face -> normal at cluster center.
- Reverse normal z-axis (oppose tool z) -> per-cluster target pose.
- Frame behind a swappable `TargetPoseGenerator` seam (so a `.pcd` with normals can bypass it).

**Depends on:** Phase 0 (data types).
**Check:** a flat unit mesh yields poses whose z-axis opposes the face normal; the units guard
rejects a mis-scaled mesh.

---

## Phase 3 - `run()` reachability per pose (Stage 2)
*Architecture: "Stage 2 - run()". The core solve loop.*

1. Seed IK from `seed_state`.
2. Solve IK (multiple candidate solutions).
3. Feasibility filter: soft joint limits + collision (calls Phase 1).
4. None feasible -> `reached = false, score = 0`.
5. Evaluator scores each feasible solution (manipulability; near-singular = soft penalty).
6. Keep best-scoring solution; store record in the DB.
7. Run `parallel-for` across poses.

**Depends on:** Phase 0, 1, 2.
**Check:** a reachable pose stores `reached=true` with a positive score; an out-of-reach pose
stores `reached=false, score=0`; parallel and serial runs produce the same DB.

---

## Phase 4 - `optimize()` neighbor improvement (Stage 3)
*Architecture: "Stage 3 - optimize()".*

- For each reached pose, find neighbors within `radius` (KD-tree).
- Re-solve IK seeded from the neighbor's solution.
- Keep the new solution only if its score is higher.
- Repeat while total-score improvement > threshold (bounded by `max_steps`).

**Depends on:** Phase 3 (a populated DB of reached poses).
**Check:** total score is non-decreasing across passes and the loop terminates at the threshold /
`max_steps`.

---

## Phase 5 - Outputs (Stage 4)
*Architecture: "Stage 4 - Outputs".*

- Summary metrics: reach %, total and normalized pose score.
- Heat map: continuous color, `blue = low score` -> `red = high score`.
- Expose results in a **display-agnostic scores/colors form** (per-point normalized score + color) so
  the Phase 6 `Display` can consume them without depending on any renderer.

**Depends on:** Phase 3 (and Phase 4 if optimizing first).
**Check:** summary reach % matches the count of `reached=true` records; heat map colors sort
monotonically with score.

---

## Phase 6 - Interactive visualization (Display modes)
*Capstone: the interactive window + runner, layered on the whole pipeline. Not an architecture stage.*

Robot fixed at world, target object draggable; as the object moves, the reach heat map re-updates.
Uses **three.js in a standalone window**, driven by an **embedded C++ web server** (vendored
single-header `cpp-httplib`, HTTP-only - the browser drives updates, so `POST /reach` request/response
suffices, no WebSocket).

- **Runner CLI inputs** (`reach_study` app): `--urdf <path>`, `--meshes-dir <dir>` (root for resolving
  URDF mesh filenames; falls back to the URDF dir), `--target-mesh <path>` (workpiece fed to the Phase 2
  generator), `--config <yaml>` (optional Phase 0 params + `touch_links`).
- **Pluggable `Display` seam** (mirrors REACH's swappable `Display`): a minimal, mode-agnostic interface
  (`showScene` / `updateScores`). "Standalone three.js" is the **first mode**; kept open-ended so further
  modes (headless export, embedded, RViz, notebook) implement the same interface.
- **Flow:** backend computes robot FK once (robot is fixed) and sends each link mesh + world transform;
  the browser renders the robot statically and the target as a draggable, heat-map-colored point cloud.
  On drag (debounced), the browser `POST`s the object 4x4; the backend transforms every target pose by it,
  re-runs `run()`, and returns per-point scores that recolor the cloud. `optimize()` (Phase 4) is a button,
  not per-drag.

**Depends on:** Phase 3 (`run()` to recompute on move), Phase 2 (target points), Phase 5 (heat-map
convention + display-agnostic scores).
**Check (headless, no browser):** start the web display on an ephemeral port with a stub reach callback;
in-process HTTP client asserts `GET /scene` returns N target points + N scores and `POST /reach` with the
identity transform returns scores equal to a direct `run()` on the un-moved object.

<!-- ponytail: per-move full run() is O(poses x IK); fine for demo clouds, cache/downsample if it stalls. -->
<!-- ponytail: three.js vendored (no build step) via an importmap; a bundler can replace it later. -->
