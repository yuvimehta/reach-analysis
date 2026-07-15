#ifndef REACH_ANALYSIS_COLLISION_H
#define REACH_ANALYSIS_COLLISION_H

#include <Eigen/Geometry>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace reach_analysis
{
/** @brief Sentinel "link" name for the environment / workpiece mesh in the allowed-collision matrix */
inline const std::string ENVIRONMENT = "<environment>";

/** @brief A link's collision geometry, pre-sampled to points in the link frame */
struct LinkGeom
{
  std::string name;
  std::vector<Eigen::Vector3d> points;
};

/** @brief A single joint of the kinematic tree */
struct Joint
{
  std::string name;
  std::string parent;  // parent link name
  std::string child;   // child link name
  int type;            // mirrors urdf::Joint enum (REVOLUTE=1, CONTINUOUS=2, PRISMATIC=3, FIXED=6, ...)
  Eigen::Isometry3d origin;  // parent-link -> joint-frame transform
  Eigen::Vector3d axis;      // joint axis in the joint frame
  double lower = 0.0;        // lower position limit (rad or m); meaningful when has_limits
  double upper = 0.0;        // upper position limit (rad or m); meaningful when has_limits
  bool has_limits = false;   // false for CONTINUOUS/FIXED joints (unbounded / no motion)
};

/** @brief A robot's collision model: sampled link geometry + kinematic tree */
struct CollisionModel
{
  std::string root;
  std::vector<LinkGeom> links;
  std::vector<Joint> joints;
};

/**
 * @brief Symmetric set of link pairs whose collisions are ignored
 * @details Seeded with parent-child adjacency (links sharing a joint always touch) and extended by
 * touch_links config entries. The environment/workpiece uses the ENVIRONMENT sentinel name.
 */
class AllowedCollisionMatrix
{
public:
  void allow(const std::string& a, const std::string& b);
  bool allowed(const std::string& a, const std::string& b) const;

private:
  static std::pair<std::string, std::string> key(const std::string& a, const std::string& b);
  std::set<std::pair<std::string, std::string>> allowed_;
};

/**
 * @brief Parses a URDF and samples every link's collision geometry to points
 * @param urdf_path Path to the URDF file
 * @param sample_step Grid spacing (m) for sampling primitives to points
 */
CollisionModel loadCollisionModel(const std::string& urdf_path, double sample_step);

/** @brief Builds the allowed-collision matrix from parent-child adjacency */
AllowedCollisionMatrix adjacencyACM(const CollisionModel& model);

/** @brief Computes the world transform of every link for the given joint state (missing joints = 0) */
std::map<std::string, Eigen::Isometry3d> forwardKinematics(const CollisionModel& model,
                                                            const std::map<std::string, double>& joint_state);

/**
 * @brief True if any non-allowed pair of link point sets shares space at the given joint state
 * @param voxel_size Edge length (m) of the occupancy voxel used for the space-sharing test
 * @param environment_points Optional workpiece/environment points (world frame), checked against every link
 */
bool inCollision(const CollisionModel& model, const std::map<std::string, double>& joint_state,
                 const AllowedCollisionMatrix& acm, double voxel_size,
                 const std::vector<Eigen::Vector3d>& environment_points = {});

}  // namespace reach_analysis

#endif  // REACH_ANALYSIS_COLLISION_H
