// Phase 1 self-check: exercises URDF loading, FK, the voxel-hash space-sharing
// test, and touch_links suppression. No test framework.
#include <reach_analysis/collision.h>
#include <reach_analysis/config.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace reach_analysis;

int main(int argc, char** argv)
{
  if (argc < 3)
    throw std::runtime_error("usage: collision_check <two_link.urdf> <reach_study.yaml>");

  const double step = 0.05;
  const CollisionModel model = loadCollisionModel(argv[1], step);

  // Parsed 3 links (all with sampled points) and 2 joints.
  assert(model.root == "base_link");
  assert(model.links.size() == 3);
  assert(model.joints.size() == 2);
  for (const auto& lg : model.links)
    assert(!lg.points.empty());

  const std::map<std::string, double> extended{ { "j1", 0.0 }, { "j2", 0.0 } };
  const std::map<std::string, double> folded{ { "j1", 0.0 }, { "j2", M_PI } };

  // FK sanity: at the extended pose link2's frame origin sits at the tip of link1 (0.4, 0, 0).
  const auto tf = forwardKinematics(model, extended);
  assert((tf.at("link2").translation() - Eigen::Vector3d(0.4, 0.0, 0.0)).norm() < 1e-9);

  AllowedCollisionMatrix acm = adjacencyACM(model);

  // Extended: link2 points away from the base -> no collision (adjacent pairs are allowed).
  assert(inCollision(model, extended, acm, step) == false);

  // Folded: link2 lies back over base_link (a non-adjacent pair) -> collision.
  assert(inCollision(model, folded, acm, step) == true);

  // Allowing the base_link/link2 pair (a touch_links entry) suppresses that collision.
  AllowedCollisionMatrix acm_touch = acm;
  acm_touch.allow("base_link", "link2");
  assert(inCollision(model, folded, acm_touch, step) == false);

  // touch_links parsing feeds the same pair from config.
  const YAML::Node config = YAML::LoadFile(argv[2]);
  const auto pairs = parseTouchLinks(config);
  assert(pairs.size() == 1);
  assert(pairs.front().first == "base_link" && pairs.front().second == "link2");

  // Build an ACM from parsed touch_links and confirm it also suppresses the folded collision.
  AllowedCollisionMatrix acm_cfg = adjacencyACM(model);
  for (const auto& p : pairs)
    acm_cfg.allow(p.first, p.second);
  assert(inCollision(model, folded, acm_cfg, step) == false);

  std::printf("collision_check: all checks passed\n");
  return 0;
}
