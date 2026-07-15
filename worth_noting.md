# Worth Noting - Gaps & Differences vs REACH

Points from the ROS-Industrial REACH codebase (`/home/testbench/reach`) worth folding into our
handwritten architecture. Ordered roughly by impact.

## 1. Color convention is inverted
Ours: `RED = bad`, `BLUE = good`. REACH heat map (`types.h::computeHeatMapColors`):
`hue_low_score = 270` (blue) = worst, `hue_high_score = 0` (red) = best. If we ever add scoring,
don't clash with this convention.

## 2. Score, not just pass/fail
REACH's `Evaluator.calculateScore()` returns a continuous "fitness" (manipulability,
distance-to-collision, ...), so reachable points are *ranked*, enabling heat maps and quantitative
comparison. Our tree is purely binary (Red/Blue).

## 3. Limits + collision folded into the IK solver
In REACH, a pose that violates joint limits or is in collision simply makes IK **fail** (throws ->
`reached=false`). We break these into explicit decision nodes. Both valid; REACH's has fewer moving
parts (one plugin owns "is this pose feasible?").

## 4. Singularity: soft vs hard
We hard-reject singular solutions (a Red branch). REACH penalizes near-singular poses via low
manipulability score instead of rejecting them.

## 5. Optimization / neighbor pass (we don't have this)
After the first IK pass, `optimize()` re-solves IK for each pose's spatial neighbors (KD-tree,
`radius`), seeding from the neighbor's solution, keeping higher scores and iterating until
improvement < threshold. Proxy for motion-planning consistency. Ours is single-shot per point.

## 6. IK seed state matters
REACH takes a configurable `seed_state` and seeds IK from neighbors during optimization. Our
"Solve IK" node ignores seeding, which strongly affects gradient-based solver success (called out
in the README).

## 7. Our front-end is REACH's pre-processing
`PointCloudTargetPoseGenerator` loads a `.pcd` that **already has normals** and just calls
`createFrame(point, normal)`. It does not sample/cluster/estimate normals. So our
mesh -> points -> cluster -> normal pipeline is real upstream work REACH omits; the clean way to slot
it in is to implement it as a `TargetPoseGenerator` plugin.

## 8. Pluggable architecture
REACH = 5 swappable interfaces (`TargetPoseGenerator`, `IKSolver`, `Evaluator`, `Display`,
`Logger`) loaded from YAML. Our steps are hardcoded. Even without a full plugin loader, keeping
these seams as interfaces makes the IK solver / collision checker replaceable.

## 9. Persistence + resumability
Results serialize to `reach.db.xml` (boost serialization) and reload; a run can resume straight to
`optimize()`. Our arch has no persisted database.

## 10. Aggregate metrics for comparison
`ReachResultSummary` gives `reach_percentage`, `total_pose_score`, `norm_total_pose_score`. The
tool exists to *compare* robot/workpiece placements, not just visualize one. Ours produces a
colored cloud but no summary number.

## 11. Parallelism
`run()` / `optimize()` use `#pragma omp parallel for` over poses with a mutex on the shared result.
Point clouds get large - plan for concurrency from the start.

## 12. touch_links / allowed collisions
REACH lets specified robot links be allowed to touch the mesh (config `touch_links`). Our collision
check reads as all-or-nothing; real studies need an allowed-collision matrix (our "update collision
matrix" note hints at this - good).

## 13. Scale/units gotcha
README tip #1: mesh vs target scale mismatch (off by 1000, m vs mm). Add a validation guard at the
mesh-loading boundary.

---

## Something ours has that REACH hides
Our arch has an **explicit, inspectable collision subroutine** (URDF params -> joint angle ->
collision matrix -> self-collision geometry -> sample-to-points -> space-sharing test). REACH hides
all of this inside the IK/collision plugin. Keep this explicitness where it aids debugging.
