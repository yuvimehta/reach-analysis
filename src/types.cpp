#include <reach_analysis/types.h>

#include <boost/archive/xml_iarchive.hpp>
#include <boost/archive/xml_oarchive.hpp>
#include <fstream>
#include <limits>

namespace boost
{
namespace serialization
{
template <class Archive>
void save(Archive& ar, const Eigen::Isometry3d& pose, const unsigned int /*version*/)
{
  std::vector<double> matrix(pose.data(), pose.data() + 16);
  ar& BOOST_SERIALIZATION_NVP(matrix);
}

template <class Archive>
inline void load(Archive& ar, Eigen::Isometry3d& pose, const unsigned int /*version*/)
{
  std::vector<double> matrix(16);
  Eigen::Map<Eigen::Matrix4d> pose_map(matrix.data());
  ar& BOOST_SERIALIZATION_NVP(matrix);
  pose.matrix() = pose_map;
}

}  // namespace serialization
}  // namespace boost

BOOST_SERIALIZATION_SPLIT_FREE(Eigen::Isometry3d)

namespace
{
bool isApprox(const std::map<std::string, double>& lhs, const std::map<std::string, double>& rhs)
{
  if (lhs.size() != rhs.size())
    return false;

  for (auto lhs_it = lhs.begin(); lhs_it != lhs.end(); ++lhs_it)
  {
    auto rhs_it = rhs.begin();
    std::advance(rhs_it, std::distance(lhs.begin(), lhs_it));

    if (lhs_it->first != rhs_it->first)
      return false;

    if (std::abs(lhs_it->second - rhs_it->second) > std::numeric_limits<double>::epsilon())
      return false;
  }

  return true;
}
}  // namespace

namespace reach_analysis
{
ReachRecord::ReachRecord(const bool reached_, const Eigen::Isometry3d& goal_,
                         const std::map<std::string, double> seed_state_,
                         const std::map<std::string, double> goal_state_, const double score_)
  : reached(reached_), goal(goal_), seed_state(seed_state_), goal_state(goal_state_), score(score_)
{
}

bool ReachRecord::operator==(const ReachRecord& rhs) const
{
  const bool reach_match = reached == rhs.reached;
  const bool goals_match = goal.isApprox(rhs.goal);
  const bool goal_states_match = isApprox(goal_state, rhs.goal_state);
  const bool seed_states_match = isApprox(seed_state, rhs.seed_state);
  const bool scores_match = std::abs(score - rhs.score) < std::numeric_limits<double>::epsilon();

  return reach_match && goals_match && goal_states_match && seed_states_match && scores_match;
}

ReachResultSummary calculateResults(const ReachResult& db)
{
  unsigned int success = 0, total = 0;
  double score = 0.0;
  for (const ReachRecord& rec : db)
  {
    if (rec.reached)
    {
      success++;
      score += rec.score;
    }

    total++;
  }
  const float pct_success = static_cast<float>(success) / static_cast<float>(total);

  ReachResultSummary results;
  results.reach_percentage = 100.0f * pct_success;
  results.total_pose_score = score;
  results.norm_total_pose_score = score / pct_success;

  return results;
}

void save(const ReachDatabase& db, const std::string& filename)
{
  std::ofstream ofs(filename);
  boost::archive::xml_oarchive oa(ofs);
  oa << BOOST_SERIALIZATION_NVP(db);
}

ReachDatabase load(const std::string& filename)
{
  std::ifstream ifs(filename);
  boost::archive::xml_iarchive ia(ifs);
  ReachDatabase db;
  ia >> BOOST_SERIALIZATION_NVP(db);

  if (db.results.empty())
    throw std::runtime_error("Database has no results");

  return db;
}

bool ReachDatabase::operator==(const ReachDatabase& rhs) const
{
  if (results.size() != rhs.results.size())
    return false;
  return std::equal(results.begin(), results.end(), rhs.results.begin());
}

ReachResultSummary ReachDatabase::calculateResults() const
{
  if (results.empty())
    throw std::runtime_error("Database contains no results");

  return reach_analysis::calculateResults(results.back());
}

}  // namespace reach_analysis
