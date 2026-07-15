# Update Log

Living status of the reach-analysis pipeline (see `phase_plan.md` for the full roadmap and
`final_architecture.md` for the design). Update this file after each phase is implemented.

## Status at a glance

| Phase | Name | Status |
| --- | --- | --- |
| 0 | Foundations (inputs + data model) | Done |
| 1 | Collision subroutine | Done |
| 2 | Pose generation | Done |
| 3 | `run()` reachability | Done |
| 4 | `optimize()` neighbor pass | Done |
| 5 | Outputs (summary + heat map) | Not started |
| 6 | Interactive visualization (Display modes) | Planned (roadmap only) |

## Shared tech stack

- Language/build: C++17, CMake (3.16+), g++ 11.4.
- Math: Eigen3.
- Geometry/robotics: urdfdom (URDF), assimp (meshes), PCL 1.12 (point cloud / normals / segmentation).
- Config: yaml-cpp.
- Tests: assert-based executables wired into `ctest` (no framework). Run with
  `cmake -S . -B build && cmake --build build && ctest --test-dir build`.

## Completed phases

### Phase 0 - Foundations
- What: core data model + config + resumable database, mirroring ROS-Industrial REACH.
- Tech: Boost.Serialization (XML archive -> `reach.db.xml`), Eigen, yaml-cpp.
- Files: `include/reach_analysis/types.h`, `src/types.cpp` (`ReachRecord`, `ReachResult`,
  `ReachDatabase`, `save`/`load`, `calculateResults`), `include/reach_analysis/config.h`,
  `src/reach_study_config.cpp` (`get<T>`, `Parameters`, `parseParameters`, `zip`),
  `test/reach_study.yaml`.
- Check: `test/db_roundtrip.cpp` - DB save/load round-trip + `operator==`, summary metrics,
  config parse, resume signal.

### Phase 1 - Collision subroutine
- What: explicit, inspectable collision check - parse URDF, sample link geometry to points, run FK,
  flag collision when non-allowed link point sets share space.
- Tech: urdfdom (URDF parse), assimp (STL meshes), Eigen (hand-rolled FK), voxel-hash overlap.
- Files: `include/reach_analysis/collision.h`, `src/collision.cpp` (`loadCollisionModel`,
  `forwardKinematics`, `AllowedCollisionMatrix`, `adjacencyACM`, `inCollision`); `parseTouchLinks`
  added to config; `test/two_link.urdf`.
- Check: `test/collision_check.cpp` - clear pose vs folded colliding pose, `touch_links` suppression,
  `parseTouchLinks`, FK sanity. Mesh loading verified on a real robot URDF (`ec63.urdf`).
- Ceilings (ponytail): voxel-resolution-limited overlap; mesh sampled at vertices only; adjacency-only
  default ACM (real robots need a fuller allowed-collision matrix).

### Phase 2 - Pose generation (`TargetPoseGenerator`)
- What: Stage 1 - produce Cartesian target poses (z opposing the tool) behind a swappable generator seam.
- Tech: assimp (mesh load), PCL (area-weighted sampling -> `NormalEstimation` -> `RegionGrowing` clusters),
  Eigen (`createFrame`).
- Files: `include/reach_analysis/target_pose_generator.h`, `src/target_pose_generator.cpp`
  (`createFrame`, `MeshTargetPoseGenerator`, `PointCloudTargetPoseGenerator` .pcd bypass mirroring REACH,
  `createTargetPoseGenerator` YAML factory); `test/unit_square.stl`.
- Check: `test/pose_gen_check.cpp` - flat mesh poses' z opposes the face normal, scale/units guard throws
  at a tight `max_extent`, `.pcd` bypass round-trip + normals-less `.pcd` rejected.
- Ceilings (ponytail): uniform barycentric sampling (not blue-noise); region-growing thresholds are config
  defaults; scale guard is a single bbox-extent bound.

### Phase 3 - `run()` reachability (Stage 2)
- What: per-pose solve loop - seed IK, solve, feasibility filter (soft joint limits + collision),
  score feasible solutions by manipulability, keep the best; unreachable -> reached=false, score=0.
  Runs parallel-for across poses.
- Tech: hand-rolled damped-least-squares IK on the existing FK (finite-difference Jacobian, no new
  dep - KDL/trac-ik avoided), Eigen SVD for manipulability, `std::thread` slice partitioning.
- Files: `include/reach_analysis/run.h`, `src/run.cpp` (`jointChain`, `manipulability`, `solveIK`,
  `run()`; internal `detectTip`, `jacobian`, `solveOne`, `parallelFor`); joint limits
  (`lower`/`upper`/`has_limits`) added to `Joint` in `collision.h` and populated in
  `loadCollisionModel`.
- Check: `test/run_check.cpp` - FK-generated reachable pose stores reached=true + positive score with
  the solution hitting the target; a 2 m out-of-reach pose stores reached=false, score=0; parallel
  (4 threads) and serial (1 thread) runs produce an identical DB (per-pose RNG seeded by pose index).
- Ceilings (ponytail): finite-difference Jacobian recomputes full-tree FK per column; fixed restart
  count for multi-solution; hard-clamped joint limits (upgrade: soft-limit slack via limit_tolerance).

### Phase 4 - `optimize()` neighbor pass (Stage 3)
- What: neighbor-seeded IK improvement - for each reached pose, re-solve seeded from each spatial
  neighbor's solution (within `radius`) and keep only strictly-higher-scoring results; repeat while
  total-score gain exceeds `step_improvement_threshold`, bounded by `max_steps`.
- Tech: reuses Phase 3 `solveIK`/`manipulability`; `pcl::search::KdTree` radius search (PCL already
  linked, no new dep); double-buffered passes (read snapshot, write fresh) for order-independent,
  parallel==serial results.
- Files: `src/run.cpp` (`optimize()`, internal `neighbors()`), `include/reach_analysis/run.h`.
- Check: `test/optimize_check.cpp` - total score non-decreasing across chained single passes, no
  per-record regression, reached flags preserved, loop terminates, and parallel==serial.
- Ceilings (ponytail): KD-tree built once (target positions static); neighbor re-solve is single-seed
  (upgrade: also retry from `seed_state`).

## Pending phases

- Phase 5: not started (see `phase_plan.md`).
- Phase 6: roadmap + full spec written (`phase_plan.md`, plan file); implementation deferred until
  Phases 2, 3, 5 land. Planned tech: vendored single-header `cpp-httplib` (embedded server) + standalone
  three.js (STLLoader / OrbitControls / TransformControls), pluggable `Display` seam.
