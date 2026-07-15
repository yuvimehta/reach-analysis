#ifndef REACH_ANALYSIS_TARGET_POSE_GENERATOR_H
#define REACH_ANALYSIS_TARGET_POSE_GENERATOR_H

#include <reach_analysis/types.h>

#include <yaml-cpp/yaml.h>
#include <Eigen/Geometry>
#include <memory>
#include <string>

namespace reach_analysis
{
/**
 * @brief Interface for generating Cartesian target poses for the reach study
 * @details Poses are in the robot base frame; each pose z-axis opposes the robot tool z-axis.
 */
struct TargetPoseGenerator
{
  using ConstPtr = std::shared_ptr<const TargetPoseGenerator>;
  virtual ~TargetPoseGenerator() = default;
  virtual VectorIsometry3d generate() const = 0;
};

/**
 * @brief Builds a 6-DOF frame at `pt` with the given z-axis, aligning x as closely as possible with
 * the global x-axis (falls back to the global y-axis when z is near-parallel to x).
 */
Eigen::Isometry3d createFrame(const Eigen::Vector3d& pt, const Eigen::Vector3d& z_axis);

/** @brief Tunables for the mesh pose-generation pipeline (all config-overridable) */
struct GenParams
{
  double sample_density = 2000.0;      // points per m^2 of surface
  double max_extent = 10.0;            // scale/units guard: reject bbox diagonal above this (m)
  double normal_radius = 0.05;         // PCL normal-estimation search radius (m)
  double smoothness_deg = 5.0;         // region-growing smoothness threshold (deg)
  double curvature = 1.0;              // region-growing curvature threshold
  int min_cluster_size = 5;            // region-growing minimum cluster size
  int neighbors = 30;                  // region-growing neighbor count
};

/** @brief Generates target poses from a mesh: sample -> estimate normals -> cluster -> per-cluster pose */
class MeshTargetPoseGenerator : public TargetPoseGenerator
{
public:
  MeshTargetPoseGenerator(std::string mesh_file, GenParams params = {});
  VectorIsometry3d generate() const override;

private:
  std::string mesh_file_;
  GenParams params_;
};

/** @brief Bypass generator: loads a .pcd that already contains normals (mirrors REACH) */
class PointCloudTargetPoseGenerator : public TargetPoseGenerator
{
public:
  explicit PointCloudTargetPoseGenerator(std::string pcd_file);
  VectorIsometry3d generate() const override;

private:
  std::string pcd_file_;
};

/**
 * @brief Constructs a generator from a `target_pose_generator` config node
 * @details `name: mesh` -> MeshTargetPoseGenerator (key `mesh_file`); `name: pcd` ->
 * PointCloudTargetPoseGenerator (key `pcd_file`).
 */
TargetPoseGenerator::ConstPtr createTargetPoseGenerator(const YAML::Node& config);

}  // namespace reach_analysis

#endif  // REACH_ANALYSIS_TARGET_POSE_GENERATOR_H
