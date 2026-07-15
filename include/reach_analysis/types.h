#ifndef REACH_ANALYSIS_TYPES_H
#define REACH_ANALYSIS_TYPES_H

#include <boost/serialization/serialization.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/string.hpp>
#include <boost/serialization/vector.hpp>
#include <Eigen/Dense>
#include <sstream>
#include <string>

namespace reach_analysis
{
using VectorIsometry3d = std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>>;

/** @brief Reachability data for a single target Cartesian pose */
class ReachRecord
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  ReachRecord(const bool reached, const Eigen::Isometry3d& goal, const std::map<std::string, double> seed_state,
              const std::map<std::string, double> goal_state, const double score);
  ReachRecord() = default;
  ReachRecord(const ReachRecord&) = default;
  ReachRecord& operator=(const ReachRecord&) = default;
  ReachRecord& operator=(ReachRecord&&) = default;

  bool operator==(const ReachRecord& rhs) const;

  /** @brief Whether the target pose was reachable */
  bool reached;
  /** @brief Cartesian pose of the target */
  Eigen::Isometry3d goal;
  /** @brief Seed state used for the IK solver at this target pose */
  std::map<std::string, double> seed_state;
  /** @brief Robot pose (IK solution) used to reach this target pose */
  std::map<std::string, double> goal_state;
  /** @brief Reachability score associated with this target pose */
  double score;

private:
  friend class boost::serialization::access;

  template <class Archive>
  inline void serialize(Archive& ar, const unsigned int /*version*/)
  {
    ar& BOOST_SERIALIZATION_NVP(reached);
    ar& BOOST_SERIALIZATION_NVP(goal);
    ar& BOOST_SERIALIZATION_NVP(seed_state);
    ar& BOOST_SERIALIZATION_NVP(goal_state);
    ar& BOOST_SERIALIZATION_NVP(score);
  }
};

/** @brief Aggregate metrics for a reach study result */
class ReachResultSummary
{
public:
  float total_pose_score = 0.0f;
  float norm_total_pose_score = 0.0f;
  float reach_percentage = 0.0f;

  inline std::string print() const
  {
    std::stringstream ss;
    ss << "------------------------------------------------\n";
    ss << "Percent Reached = " << reach_percentage << "\n";
    ss << "Total points score = " << total_pose_score << "\n";
    ss << "Normalized total points score = " << norm_total_pose_score << "\n";
    ss << "------------------------------------------------\n";
    return ss.str();
  }
};

using ReachResult = std::vector<ReachRecord, Eigen::aligned_allocator<ReachRecord>>;
using VectorReachResult = std::vector<ReachResult, Eigen::aligned_allocator<ReachResult>>;

ReachResultSummary calculateResults(const ReachResult& db);

class ReachDatabase
{
public:
  /** @brief Results by reach study iteration */
  VectorReachResult results;

  bool operator==(const ReachDatabase& rhs) const;
  ReachResultSummary calculateResults() const;

private:
  friend class boost::serialization::access;

  template <class Archive>
  inline void serialize(Archive& ar, const unsigned int /*version*/)
  {
    ar& BOOST_SERIALIZATION_NVP(results);
  }
};

void save(const ReachDatabase& db, const std::string& filename);

ReachDatabase load(const std::string& filename);

}  // namespace reach_analysis

#endif  // REACH_ANALYSIS_TYPES_H
