#include <reach_analysis/target_pose_generator.h>
#include <reach_analysis/config.h>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <pcl/PCLPointField.h>
#include <pcl/features/normal_3d.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/region_growing.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <random>
#include <stdexcept>

namespace reach_analysis
{
Eigen::Isometry3d createFrame(const Eigen::Vector3d& pt, const Eigen::Vector3d& z_axis)
{
  const Eigen::Vector3d z = z_axis.normalized();
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  p.translation() = pt;

  // Project a global axis onto the plane whose normal is z: proj(v) = v - (v.z) z.
  if (std::abs(z.dot(Eigen::Vector3d::UnitX())) < 0.90)
  {
    const Eigen::Vector3d x = (Eigen::Vector3d::UnitX() - z.dot(Eigen::Vector3d::UnitX()) * z).normalized();
    p.linear().col(0) = x;
    p.linear().col(1) = z.cross(x);
    p.linear().col(2) = z;
  }
  else
  {
    const Eigen::Vector3d y = (Eigen::Vector3d::UnitY() - z.dot(Eigen::Vector3d::UnitY()) * z).normalized();
    p.linear().col(0) = y.cross(z);
    p.linear().col(1) = y;
    p.linear().col(2) = z;
  }
  return p;
}

namespace
{
struct Triangle
{
  Eigen::Vector3d v0, v1, v2;
  Eigen::Vector3d normal() const { return (v1 - v0).cross(v2 - v0).normalized(); }
  double area() const { return 0.5 * (v1 - v0).cross(v2 - v0).norm(); }
};

std::vector<Triangle> loadTriangles(const std::string& mesh_file)
{
  if (!std::filesystem::exists(mesh_file))
    throw std::runtime_error("Mesh file does not exist: " + mesh_file);

  Assimp::Importer importer;
  const aiScene* scene = importer.ReadFile(mesh_file, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices);
  if (scene == nullptr || scene->mNumMeshes == 0)
    throw std::runtime_error("Failed to load mesh: " + mesh_file);

  std::vector<Triangle> tris;
  for (unsigned int m = 0; m < scene->mNumMeshes; ++m)
  {
    const aiMesh* mesh = scene->mMeshes[m];
    auto vert = [&](unsigned int idx) {
      const aiVector3D& v = mesh->mVertices[idx];
      return Eigen::Vector3d(v.x, v.y, v.z);
    };
    for (unsigned int f = 0; f < mesh->mNumFaces; ++f)
    {
      const aiFace& face = mesh->mFaces[f];
      if (face.mNumIndices != 3)
        continue;
      tris.push_back({ vert(face.mIndices[0]), vert(face.mIndices[1]), vert(face.mIndices[2]) });
    }
  }
  if (tris.empty())
    throw std::runtime_error("Mesh has no triangular faces: " + mesh_file);
  return tris;
}

// Rejects a mesh whose bounding-box diagonal exceeds max_extent (catches m-vs-mm scale mistakes).
void scaleGuard(const std::vector<Triangle>& tris, double max_extent)
{
  Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
  Eigen::Vector3d hi = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
  for (const Triangle& t : tris)
    for (const Eigen::Vector3d* v : { &t.v0, &t.v1, &t.v2 })
    {
      lo = lo.cwiseMin(*v);
      hi = hi.cwiseMax(*v);
    }
  const double diag = (hi - lo).norm();
  if (diag > max_extent)
    throw std::runtime_error("Mesh bounding-box diagonal " + std::to_string(diag) + " m exceeds max_extent " +
                             std::to_string(max_extent) + " m (check mesh units, e.g. mm vs m)");
}
}  // namespace

MeshTargetPoseGenerator::MeshTargetPoseGenerator(std::string mesh_file, GenParams params)
  : mesh_file_(std::move(mesh_file)), params_(params)
{
}

VectorIsometry3d MeshTargetPoseGenerator::generate() const
{
  const std::vector<Triangle> tris = loadTriangles(mesh_file_);
  scaleGuard(tris, params_.max_extent);

  // Area-weighted barycentric sampling; carry each sample's geometric face normal for orientation.
  // ponytail: uniform barycentric sampling (not blue-noise); fine for reach targets.
  auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  std::vector<Eigen::Vector3d> face_normals;
  std::mt19937 rng(42);  // fixed seed -> deterministic poses
  std::uniform_real_distribution<double> unif(0.0, 1.0);

  for (const Triangle& t : tris)
  {
    const Eigen::Vector3d n = t.normal();
    const int n_samples = std::max(1, static_cast<int>(std::ceil(t.area() * params_.sample_density)));
    for (int i = 0; i < n_samples; ++i)
    {
      double r1 = unif(rng), r2 = unif(rng);
      if (r1 + r2 > 1.0)
      {
        r1 = 1.0 - r1;
        r2 = 1.0 - r2;
      }
      const Eigen::Vector3d p = t.v0 + r1 * (t.v1 - t.v0) + r2 * (t.v2 - t.v0);
      cloud->emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
      face_normals.push_back(n);
    }
  }

  // Estimate normals + curvature, then orient each to agree with its face normal (estimation is sign-ambiguous).
  auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
  auto normals = pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
  ne.setInputCloud(cloud);
  ne.setSearchMethod(tree);
  ne.setRadiusSearch(params_.normal_radius);
  ne.compute(*normals);

  for (std::size_t i = 0; i < normals->size(); ++i)
  {
    Eigen::Vector3d est((*normals)[i].normal_x, (*normals)[i].normal_y, (*normals)[i].normal_z);
    if (!est.allFinite() || est.norm() < 1e-6)
      est = face_normals[i];  // fall back to the exact face normal
    if (est.dot(face_normals[i]) < 0.0)
      est = -est;
    (*normals)[i].normal_x = static_cast<float>(est.x());
    (*normals)[i].normal_y = static_cast<float>(est.y());
    (*normals)[i].normal_z = static_cast<float>(est.z());
  }

  // Cluster by normal similarity ("cluster by face").
  pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> rg;
  rg.setMinClusterSize(params_.min_cluster_size);
  rg.setMaxClusterSize(std::numeric_limits<int>::max());
  rg.setSearchMethod(tree);
  rg.setNumberOfNeighbours(params_.neighbors);
  rg.setInputCloud(cloud);
  rg.setInputNormals(normals);
  rg.setSmoothnessThreshold(static_cast<float>(params_.smoothness_deg * M_PI / 180.0));
  rg.setCurvatureThreshold(static_cast<float>(params_.curvature));

  std::vector<pcl::PointIndices> clusters;
  rg.extract(clusters);

  // Fallback: if region growing finds nothing (e.g. tiny cloud), treat the whole cloud as one cluster.
  if (clusters.empty() && !cloud->empty())
  {
    pcl::PointIndices all;
    all.indices.resize(cloud->size());
    for (std::size_t i = 0; i < cloud->size(); ++i)
      all.indices[i] = static_cast<int>(i);
    clusters.push_back(std::move(all));
  }

  VectorIsometry3d poses;
  poses.reserve(clusters.size());
  for (const pcl::PointIndices& cluster : clusters)
  {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_normal = Eigen::Vector3d::Zero();
    for (int idx : cluster.indices)
    {
      centroid += Eigen::Vector3d((*cloud)[idx].x, (*cloud)[idx].y, (*cloud)[idx].z);
      mean_normal += Eigen::Vector3d((*normals)[idx].normal_x, (*normals)[idx].normal_y, (*normals)[idx].normal_z);
    }
    centroid /= static_cast<double>(cluster.indices.size());
    mean_normal.normalize();

    // Reverse the outward normal so the pose z-axis opposes the tool z.
    poses.push_back(createFrame(centroid, -mean_normal));
  }

  return poses;
}

PointCloudTargetPoseGenerator::PointCloudTargetPoseGenerator(std::string pcd_file) : pcd_file_(std::move(pcd_file))
{
}

VectorIsometry3d PointCloudTargetPoseGenerator::generate() const
{
  if (!std::filesystem::exists(pcd_file_))
    throw std::runtime_error("Point cloud file does not exist: " + pcd_file_);

  pcl::PCLPointCloud2 cloud_msg;
  if (pcl::io::loadPCDFile(pcd_file_, cloud_msg) < 0)
    throw std::runtime_error("Failed to load point cloud from: " + pcd_file_);

  auto hasField = [&](const std::string& name) {
    return std::any_of(cloud_msg.fields.begin(), cloud_msg.fields.end(),
                       [&](const pcl::PCLPointField& f) { return f.name == name; });
  };
  if (!hasField("normal_x") || !hasField("normal_y") || !hasField("normal_z"))
    throw std::runtime_error("Point cloud '" + pcd_file_ + "' has no normals; regenerate it with normal vectors");

  pcl::PointCloud<pcl::PointNormal> cloud;
  pcl::fromPCLPointCloud2(cloud_msg, cloud);

  VectorIsometry3d poses;
  poses.reserve(cloud.size());
  for (const pcl::PointNormal& pt : cloud)
  {
    const Eigen::Vector3d p(pt.x, pt.y, pt.z);
    const Eigen::Vector3d n(pt.normal_x, pt.normal_y, pt.normal_z);
    poses.push_back(createFrame(p, -n));  // reverse normal so pose z opposes tool z
  }
  return poses;
}

TargetPoseGenerator::ConstPtr createTargetPoseGenerator(const YAML::Node& config)
{
  const std::string name = get<std::string>(config, "name");
  if (name == "mesh")
  {
    GenParams params;
    if (config["sample_density"])
      params.sample_density = config["sample_density"].as<double>();
    if (config["max_extent"])
      params.max_extent = config["max_extent"].as<double>();
    if (config["normal_radius"])
      params.normal_radius = config["normal_radius"].as<double>();
    if (config["smoothness_deg"])
      params.smoothness_deg = config["smoothness_deg"].as<double>();
    if (config["curvature"])
      params.curvature = config["curvature"].as<double>();
    if (config["min_cluster_size"])
      params.min_cluster_size = config["min_cluster_size"].as<int>();
    if (config["neighbors"])
      params.neighbors = config["neighbors"].as<int>();
    return std::make_shared<MeshTargetPoseGenerator>(get<std::string>(config, "mesh_file"), params);
  }
  if (name == "pcd")
    return std::make_shared<PointCloudTargetPoseGenerator>(get<std::string>(config, "pcd_file"));

  throw std::runtime_error("Unknown target_pose_generator name: " + name);
}

}  // namespace reach_analysis
