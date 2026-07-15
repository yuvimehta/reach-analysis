// Phase 2 self-check: mesh pose generation (z opposes face normal), the scale/units guard,
// and the .pcd bypass generator. No test framework.
#include <reach_analysis/target_pose_generator.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>

using namespace reach_analysis;

template <typename Gen>
static bool throws(const Gen& gen)
{
  try
  {
    gen.generate();
    return false;
  }
  catch (const std::exception&)
  {
    return true;
  }
}

int main(int argc, char** argv)
{
  if (argc < 2)
    throw std::runtime_error("usage: pose_gen_check <unit_square.stl>");
  const std::string mesh = argv[1];

  // Mesh generator: flat square in z=0, face normal +Z -> every pose z-axis must oppose it (0,0,-1).
  MeshTargetPoseGenerator mesh_gen(mesh, GenParams{});
  const VectorIsometry3d poses = mesh_gen.generate();
  assert(!poses.empty());
  for (const Eigen::Isometry3d& p : poses)
  {
    const Eigen::Vector3d z = p.linear().col(2);
    assert((z - Eigen::Vector3d(0, 0, -1)).norm() < 1e-3);
    assert(std::abs(p.translation().z()) < 1e-6);       // lies in the mesh plane
    assert(p.translation().x() > -0.01 && p.translation().x() < 1.01);
  }

  // Scale/units guard: a tight max_extent (below the ~1.41 diagonal) must reject the mesh.
  GenParams tight;
  tight.max_extent = 0.5;
  assert(throws(MeshTargetPoseGenerator(mesh, tight)));

  // .pcd bypass: round-trip a cloud that carries normals.
  const std::string pcd = (std::filesystem::temp_directory_path() / "reach_targets.pcd").string();
  {
    pcl::PointCloud<pcl::PointNormal> cloud;
    for (int i = 0; i < 4; ++i)
    {
      pcl::PointNormal pt;
      pt.x = 0.1f * i;
      pt.y = 0.0f;
      pt.z = 0.0f;
      pt.normal_x = 0.0f;
      pt.normal_y = 0.0f;
      pt.normal_z = 1.0f;
      cloud.push_back(pt);
    }
    pcl::io::savePCDFileBinary(pcd, cloud);
  }
  const VectorIsometry3d pcd_poses = PointCloudTargetPoseGenerator(pcd).generate();
  assert(pcd_poses.size() == 4);
  for (const Eigen::Isometry3d& p : pcd_poses)
    assert((p.linear().col(2) - Eigen::Vector3d(0, 0, -1)).norm() < 1e-6);

  // A normals-less .pcd must be rejected.
  const std::string pcd_no_normals = (std::filesystem::temp_directory_path() / "reach_no_normals.pcd").string();
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.push_back(pcl::PointXYZ(0, 0, 0));
    pcl::io::savePCDFileBinary(pcd_no_normals, cloud);
  }
  assert(throws(PointCloudTargetPoseGenerator(pcd_no_normals)));

  std::filesystem::remove(pcd);
  std::filesystem::remove(pcd_no_normals);

  std::printf("pose_gen_check: all checks passed (%zu mesh poses)\n", poses.size());
  return 0;
}
