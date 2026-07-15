#ifndef REACH_ANALYSIS_RUN_H
#define REACH_ANALYSIS_RUN_H

#include <reach_analysis/collision.h>
#include <reach_analysis/config.h>
#include <reach_analysis/types.h>

#include <Eigen/Geometry>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace reach_analysis
{
/** @brief Tunables for run()/optimize() IK, feasibility and scoring (all config-overridable) */
struct RunParams
{
  std::string tip_link;           // IK tip; empty -> auto-detect the deepest leaf link
  double voxel_size = 0.05;       // collision space-sharing voxel edge (m)
  double limit_tolerance = 1e-3;  // slack past joint limits still treated as feasible
  double ik_tolerance = 1e-4;     // converged pose-error norm (3 pos + 3 axis-angle)
  int ik_max_iters = 150;         // DLS iterations per attempt
  double ik_lambda = 1e-2;        // DLS damping factor
  double ik_step_clamp = 0.2;     // max |dq| per joint per iteration (rad or m)
  int n_restarts = 8;             // seed_state + (n-1) random restarts -> "multiple solutions"
};

/** @brief Ordered movable joints from the root to `tip_link` (auto-detected leaf if empty) */
std::vector<Joint> jointChain(const CollisionModel& model, const std::string& tip_link = "");

/**
 * @brief Yoshikawa manipulability at `state`: product of the tip-Jacobian singular values.
 * @details Trends to 0 near singularities, giving a soft penalty rather than a hard reject.
 */
double manipulability(const CollisionModel& model, const std::vector<Joint>& chain, const std::string& tip_link,
                      const std::map<std::string, double>& state);

/**
 * @brief Damped-least-squares IK placing `tip_link` at `target`, seeded from `seed`.
 * @return A joint state reaching the target within ik_tolerance, or nullopt if it did not converge.
 */
std::optional<std::map<std::string, double>> solveIK(const CollisionModel& model, const std::vector<Joint>& chain,
                                                     const std::string& tip_link, const Eigen::Isometry3d& target,
                                                     const std::map<std::string, double>& seed,
                                                     const RunParams& params);

/**
 * @brief Stage 2 - solve reachability for every target pose (parallel across params.max_threads).
 * @details Per pose: multi-restart IK, feasibility filter (joint limits + collision), keep the
 * best-scoring feasible solution. Unreachable poses store reached=false, score=0. Deterministic:
 * each pose seeds its RNG from its index, so parallel and serial runs produce identical results.
 */
ReachResult run(const CollisionModel& model, const AllowedCollisionMatrix& acm, const VectorIsometry3d& targets,
                const Parameters& params, const RunParams& run_params = {});

/**
 * @brief Stage 3 - neighbor-seeded IK improvement pass over a run() result.
 * @details For each reached pose, re-solve its IK seeded from each spatial neighbor's solution
 * (KD-tree within params.radius) and keep it only if the score strictly improves. Repeats while the
 * total-score gain exceeds step_improvement_threshold, bounded by max_steps. Total score is
 * non-decreasing by construction.
 */
ReachResult optimize(const ReachResult& seed, const CollisionModel& model, const AllowedCollisionMatrix& acm,
                     const Parameters& params, const RunParams& run_params = {});

}  // namespace reach_analysis

#endif  // REACH_ANALYSIS_RUN_H
