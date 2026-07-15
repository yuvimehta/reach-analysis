# Reference Architecture - ROS-Industrial REACH

**R**obotic **E**valuation **A**nd **C**omparison **H**euristic. A ROS-independent framework
(`ros-industrial/reach`) to visualize and quantitatively evaluate a robot's reach capability
for a given workpiece. Source: `/home/testbench/reach`.

## Overview

```mermaid
flowchart TD
    subgraph inputs [Inputs]
        URDF["URDF"]
        Cfg["Reach Study YAML config"]
        PCD["Work object mesh / .pcd with normals"]
    end
    inputs --> Loader["Plugin Loader (boost_plugin_loader)"]
    Loader --> TPG["TargetPoseGenerator"]
    Loader --> IKS["IKSolver"]
    Loader --> Eval["Evaluator"]
    Loader --> Disp["Display"]
    Loader --> Log["Logger"]
    TPG --> Gen["generate() target poses (z opposes tool z)"]
    Gen --> Run["run(): for each target pose"]
    Run --> SolveIK["Solve IK (may return many solutions)"]
    SolveIK -->|solution exists| ScoreNode["Evaluator.calculateScore() -> fitness"]
    SolveIK -->|no solution| Zero["reached=false, score=0"]
    ScoreNode --> DB["ReachDatabase (serialized reach.db.xml)"]
    Zero --> DB
    DB --> Opt["optimize(): while improvement > threshold"]
    Opt --> Neigh["For each pose: re-solve IK on neighbors within radius, seed from neighbor, keep higher score"]
    Neigh --> DB
    DB --> Summary["Summary: reach %, total score, normalized score"]
    DB --> Heat["Heat-map colors: blue=low score ... red=high score"]
```

## Inputs

- **URDF** - robot description (kinematics + collision geometry).
- **Reach Study config (YAML)** - selects and parameterizes every plugin plus optimization params.
  See `test/reach_study.yaml`.
- **Work object** - a `.pcd` point cloud that **already contains normals** (pose pre-processing is
  assumed done upstream).

## The 5 plugin interfaces

All swappable, discovered by `boost_plugin_loader` (README + `include/reach/interfaces/`):

| Interface | Responsibility | Key method |
| --- | --- | --- |
| `TargetPoseGenerator` | Produce Cartesian target poses (z-axis opposes robot tool z) | `generate() -> VectorIsometry3d` |
| `IKSolver` | Solve IK at a 6-DOF target | `solveIK(target, seed) -> vector<vector<double>>` |
| `Evaluator` | Score the "fitness" of an IK solution (higher = better) | `calculateScore(pose) -> double` |
| `Display` | Visualize environment, poses, solutions, results | `showEnvironment()`, `showResults()` |
| `Logger` | Report status and progress | `print()`, `printProgress()` |

Default target generator `PointCloudTargetPoseGenerator` loads the `.pcd` and builds one frame per
point via `createFrame(point, normal)` - it does **not** do mesh sampling/clustering/normal
estimation itself.

## Core flow (`src/reach_study.cpp`)

### run() - initial pass

- Clears DB, adds an empty `ReachResult` sized to the target poses.
- `#pragma omp parallel for` over all target poses:
  - Flip target by `AngleAxisd(M_PI, UnitX)` (align pose z against tool z).
  - `evaluateIK()` -> solution + score.
  - On success store `ReachRecord(reached=true, goal, seed, goal_state, score)`; on exception store
    `reached=false, score=0`.
- Joint-limit and collision feasibility are handled **inside** the IK solver plugin: an infeasible
  pose throws and is recorded as not-reached.

### optimize() - neighbor improvement

- `while pct_improve > step_improvement_threshold && n_opt < max_steps`:
  - For each reached pose, find spatial neighbors within `radius` (PCL KD-tree).
  - Re-solve IK for each neighbor **seeded from the source pose's solution**
    (`reachNeighborsDirect`).
  - Keep a neighbor's new record only if its score beats the stored one.
- Proxy for motion-planning consistency ("recursive reachability", see
  `getAverageNeighborsCount`).

## Data model (`include/reach/types.h`)

- `ReachRecord` - per target: `reached`, `goal` (Isometry3d), `seed_state`, `goal_state`, `score`.
- `ReachResult` = vector of records (one reach-study iteration); `ReachDatabase` = vector of results.
- Serialized to `reach.db.xml` via boost serialization; reloadable to resume/analyze.
- `ReachResultSummary` - `reach_percentage`, `total_pose_score`, `norm_total_pose_score`.
- Heat map: `computeHeatMapColors`, hue `270` (blue, low score) -> `0` (red, high score).

## Config example (`test/reach_study.yaml`)

```yaml
optimization:
  radius: 0.4
  max_steps: 10
  step_improvement_threshold: 0.01
  seed_state:
    - { name: j1, position: 2.66 }
ik_solver: { name: NoOpIKSolver }
evaluator: { name: NoOpEvaluator }
target_pose_generator:
  name: PointCloudTargetPoseGenerator
  pcd_file: package://reach/test/part.pcd
display: { name: NoOpDisplay }
logger: { name: BoostProgressConsoleLogger }
```
