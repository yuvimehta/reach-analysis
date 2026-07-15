// Phase 0 self-check: exercises the ReachDatabase round-trip, operator==,
// summary metrics, config parsing, and the resume signal. No test framework.
#include <reach_analysis/types.h>
#include <reach_analysis/config.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>

using namespace reach_analysis;

static ReachDatabase makeDb()
{
  Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
  goal.translation() = Eigen::Vector3d(0.1, 0.2, 0.3);
  goal.rotate(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));

  std::map<std::string, double> seed{ { "j1", 0.0 }, { "j2", 0.0 } };
  std::map<std::string, double> solved{ { "j1", 1.23 }, { "j2", -0.45 } };

  ReachResult result;
  result.emplace_back(true, goal, seed, solved, 0.75);
  result.emplace_back(false, goal, seed, seed, 0.0);

  ReachDatabase db;
  db.results.push_back(result);
  return db;
}

int main(int argc, char** argv)
{
  if (argc < 2)
    throw std::runtime_error("usage: db_roundtrip <reach_study.yaml>");

  const ReachDatabase db = makeDb();

  // Resume signal: a freshly-run (un-optimized) db has exactly one iteration.
  assert(db.results.size() == 1);

  // Summary metrics: 1 of 2 reached, single score of 0.75.
  const ReachResultSummary summary = db.calculateResults();
  assert(std::abs(summary.reach_percentage - 50.0f) < 1e-4f);
  assert(std::abs(summary.total_pose_score - 0.75f) < 1e-4f);
  assert(std::abs(summary.norm_total_pose_score - 1.5f) < 1e-4f);  // 0.75 / 0.5

  // Round-trip through reach.db.xml and confirm equality survives serialization.
  const std::string file = (std::filesystem::temp_directory_path() / "reach.db.xml").string();
  save(db, file);
  const ReachDatabase loaded = load(file);
  assert(db == loaded);

  // A different score must break equality (guards operator== / score serialization).
  ReachDatabase mutated = makeDb();
  mutated.results.back().front().score = 0.9;
  assert(!(mutated == loaded));

  std::filesystem::remove(file);

  // Config parsing of the optimization block + seed_state list.
  const YAML::Node config = YAML::LoadFile(argv[1]);
  const Parameters params = parseParameters(config);
  assert(std::abs(params.radius - 0.4f) < 1e-4f);
  assert(params.max_steps == 10);
  assert(std::abs(params.step_improvement_threshold - 0.01f) < 1e-4f);
  assert(params.seed_state.size() == 2);
  assert(std::abs(params.seed_state.at("j1") - 2.66) < 1e-9);

  // get<T> must throw on a missing required key.
  bool threw = false;
  try
  {
    get<double>(config["optimization"], "does_not_exist");
  }
  catch (const std::runtime_error&)
  {
    threw = true;
  }
  assert(threw);

  std::printf("db_roundtrip: all checks passed\n");
  return 0;
}
