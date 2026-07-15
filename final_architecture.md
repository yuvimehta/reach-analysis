# Final Architecture (Enhanced)

Our handwritten reach-analysis pipeline, enhanced with lessons from ROS-Industrial REACH
(see `worth_noting.md`). Keeps what ours does better (explicit collision subroutine, the mesh
front-end that REACH omits) and adopts REACH's scoring, optimization, persistence and pluggability.

## Overview

```mermaid
flowchart TD
    subgraph inputs [Inputs]
        Mesh["3D Mesh"]
        URDF["URDF"]
        Cfg["Config (YAML): seed_state, radius, thresholds, touch_links"]
    end

    subgraph gen [Stage 1: Pose Generation - TargetPoseGenerator plugin]
        Load["Load mesh + scale/units validation guard"] --> Pts["Sample to 3D points"]
        Pts --> Clust["Cluster points by face"]
        Clust --> Norm["Normal at cluster center (wrt face)"]
        Norm --> Rev["Reverse normal z-axis (oppose tool z)"]
        Rev --> Pose["Per-cluster target pose"]
    end

    Mesh --> Load
    Cfg --> Run
    URDF --> CC

    subgraph run [Stage 2: run() - per pose, parallel]
        Seed["Seed IK from seed_state"] --> IK["Solve IK (multiple solutions)"]
        IK -->|no solution| Unreach["reached=false, score=0"]
        IK -->|solutions| Feas["Feasibility filter: soft joint limits + collision (CC)"]
        Feas -->|none feasible| Unreach
        Feas -->|feasible set| ScoreNode["Evaluator: score each (manipulability => singularity soft-penalty)"]
        ScoreNode --> Best["Keep best-scoring solution"]
    end
    Pose --> Seed
    Best --> DB
    Unreach --> DB

    DB["ReachDatabase (serialized, resumable)"] --> Opt

    subgraph opt [Stage 3: optimize() - neighbor pass]
        Neigh["For each reached pose: find neighbors within radius (KD-tree)"] --> Reseed["Re-solve IK seeded from neighbor solution"]
        Reseed --> Keep["Keep solution only if score higher"]
    end
    Opt["while improvement > threshold"] --> Neigh
    Keep --> DB

    DB --> Out
    subgraph out [Stage 4: Outputs]
        Summary["Summary: reach %, total & normalized score"]
        Heat["Heat map: blue = low score ... red = high score"]
    end

    subgraph CC [Collision subroutine - kept explicit]
        P1["Collision params from URDF"] --> P2["Take joint angle, update collision matrix (allowed-collision / touch_links)"]
        P2 --> P3["Build self-collision geometry"]
        P3 --> P4["Sample geometry to points"]
        P4 --> P5["Check if points share space with another mesh"]
    end
    Feas -.uses.-> CC
```

## Stages

### Stage 1 - Pose generation (unchanged core, hardened)
Mesh -> sample points -> cluster by face -> normal at cluster center -> reverse z (oppose tool z) ->
per-cluster pose. Added a **scale/units validation guard** at mesh load. Framed as a swappable
`TargetPoseGenerator` so the whole front-end can be replaced or bypassed (e.g. feed a `.pcd` with
normals directly).

### Stage 2 - run(): reachability per pose (parallel)
1. **Seed IK** from configured `seed_state`.
2. **Solve IK** - solver may return multiple candidate solutions.
3. **Feasibility filter** - drop solutions that exceed soft joint limits or collide (collision via
   the explicit subroutine, honoring an allowed-collision matrix / `touch_links`).
4. If nothing is feasible -> `reached = false, score = 0`.
5. Otherwise the **Evaluator scores** each feasible solution (e.g. manipulability, distance to
   collision). Near-singular poses get a low score instead of a hard reject.
6. **Keep the best-scoring** solution; store a record in the database.

Runs `parallel-for` across poses.

### Stage 3 - optimize(): neighbor improvement
For each reached pose, find spatial neighbors within `radius` (KD-tree), re-solve IK seeded from the
neighbor's solution, and keep the new solution only if its score is higher. Repeat while total-score
improvement exceeds a threshold (bounded by `max_steps`). Proxy for motion-planning consistency.

### Stage 4 - Outputs
- **Persisted, resumable database** of per-pose records.
- **Summary metrics**: reach percentage, total and normalized pose score (for comparing
  robot/workpiece placements).
- **Heat map**: continuous color, `blue = low score` -> `red = high score`.

### Collision subroutine (kept explicit)
URDF collision params -> take joint angle, update collision matrix (with allowed-collision /
`touch_links`) -> build self-collision geometry -> sample to points -> check space-sharing with
another mesh. Kept explicit and inspectable (this is where ours beats REACH's opaque plugin).

## Change log (vs `handwritten_architecture.md`)

| # | Change | Add / Remove / Change | Source (worth_noting) |
| --- | --- | --- | --- |
| 1 | Binary Red/Blue -> continuous fitness **score** + reachable flag | Change | #2 |
| 2 | Heat map recolor: blue = low, red = high | Change | #1 |
| 3 | Singularity hard-reject -> **soft penalty** via score | Change | #4 |
| 4 | Added **IK seed_state** + multi-solution handling | Add | #6 |
| 5 | Added **optimize() neighbor pass** | Add | #5 |
| 6 | Added **persisted, resumable database** | Add | #9 |
| 7 | Added **summary metrics** (reach %, scores) | Add | #10 |
| 8 | Front-end framed as **TargetPoseGenerator plugin** (pluggable seams) | Add | #7, #8 |
| 9 | Added **allowed-collision matrix / touch_links** to collision step | Add | #12 |
| 10 | Added **scale/units validation guard** at mesh load | Add | #13 |
| 11 | Added **parallel-for** across poses | Add | #11 |
| 12 | Collision subroutine **kept explicit** (not folded into IK) | Keep (deliberate) | "ours better" |
