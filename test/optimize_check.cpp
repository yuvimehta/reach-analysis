// Phase 4 self-check: exercises optimize() - the neighbor-seeded IK improvement pass.
// Verifies score is non-decreasing across passes, records never regress, reached flags are
// preserved, and parallel==serial determinism. No test framework.
#include <reach_analysis/collision.h>
#include <reach_analysis/config.h>
#include <reach_analysis/run.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace reach_analysis;

int main(int argc, char** argv)
{
  if (argc < 3)
    throw std::runtime_error("usage: optimize_check <two_link.urdf> <reach_study.yaml>");

  const double step = 0.05;
  const CollisionModel model = loadCollisionModel(argv[1], step);
  const Parameters params = parseParameters(YAML::LoadFile(argv[2]));
  const AllowedCollisionMatrix acm = adjacencyACM(model);

  RunParams rp;
  rp.voxel_size = step;

  // A grid of FK-generated (hence reachable) planar targets so neighbors fall within radius.
  VectorIsometry3d targets;
  for (double j1 : { 0.2, 0.5, 0.8, 1.1 })
    for (double j2 : { 0.4, 0.7, 1.0 })
      targets.push_back(forwardKinematics(model, { { "j1", j1 }, { "j2", j2 } }).at("link2"));

  Parameters serial = params;
  serial.max_threads = 1;

  const ReachResult seed = run(model, acm, targets, serial, rp);
  for (const ReachRecord& r : seed)
    assert(r.reached);  // every grid target is reachable
  const float seed_total = calculateResults(seed).total_pose_score;

  // Two single passes chained: total score must be non-decreasing pass over pass.
  Parameters one = serial;
  one.max_steps = 1;
  one.step_improvement_threshold = -1.0f;  // never break early; run the full single pass

  const ReachResult pass1 = optimize(seed, model, acm, one, rp);
  const ReachResult pass2 = optimize(pass1, model, acm, one, rp);
  const float t1 = calculateResults(pass1).total_pose_score;
  const float t2 = calculateResults(pass2).total_pose_score;
  assert(t1 >= seed_total - 1e-6f);
  assert(t2 >= t1 - 1e-6f);

  // No record regresses and reached flags are preserved.
  for (std::size_t i = 0; i < seed.size(); ++i)
  {
    assert(pass1[i].reached == seed[i].reached);
    assert(pass1[i].score >= seed[i].score - 1e-9);
    assert(pass1[i].goal.isApprox(seed[i].goal));
  }

  // Full optimize terminates (bounded by max_steps / threshold) and does not lose score.
  const ReachResult full = optimize(seed, model, acm, params, rp);
  assert(calculateResults(full).total_pose_score >= seed_total - 1e-6f);

  // Parallel and serial optimize produce an identical database.
  Parameters parallel = params;
  parallel.max_threads = 4;
  const ReachResult opt_serial = optimize(seed, model, acm, params, rp);
  const ReachResult opt_parallel = optimize(seed, model, acm, parallel, rp);
  assert(opt_serial.size() == opt_parallel.size());
  for (std::size_t i = 0; i < opt_serial.size(); ++i)
    assert(opt_serial[i] == opt_parallel[i]);

  std::printf("optimize_check: all checks passed\n");
  return 0;
}
