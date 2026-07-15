#include <reach_analysis/collision.h>

#include <urdf_parser/urdf_parser.h>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace reach_analysis
{
namespace
{
Eigen::Isometry3d toEigen(const urdf::Pose& pose)
{
  double x, y, z, w;
  pose.rotation.getQuaternion(x, y, z, w);
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  t.linear() = Eigen::Quaterniond(w, x, y, z).normalized().toRotationMatrix();
  return t;
}

// Inclusive 1-D grid: always yields lo and hi, with at most `step` spacing.
std::vector<double> axisSamples(double lo, double hi, double step)
{
  const int count = std::max(1, static_cast<int>(std::ceil((hi - lo) / step)));
  std::vector<double> out;
  out.reserve(count + 1);
  for (int i = 0; i <= count; ++i)
    out.push_back(lo + (hi - lo) * i / count);
  return out;
}

std::string resolveMeshPath(const std::string& filename, const std::string& urdf_dir)
{
  // ponytail: package:// is resolved by stripping the scheme and joining onto the URDF dir
  // (no ROS package index available). Upgrade path: a real package path resolver.
  std::string f = filename;
  for (const std::string& scheme : { std::string("package://"), std::string("file://") })
    if (f.rfind(scheme, 0) == 0)
      f = f.substr(scheme.size());

  std::filesystem::path p(f);
  if (p.is_absolute() && std::filesystem::exists(p))
    return p.string();
  return (std::filesystem::path(urdf_dir) / p).string();
}

// Appends sampled points (in the collision frame) for one geometry.
void sampleGeometry(const urdf::Collision& col, double step, const std::string& urdf_dir,
                    std::vector<Eigen::Vector3d>& out)
{
  const Eigen::Isometry3d origin = toEigen(col.origin);
  const urdf::Geometry& geom = *col.geometry;

  auto push = [&](double x, double y, double z) { out.push_back(origin * Eigen::Vector3d(x, y, z)); };

  switch (geom.type)
  {
    case urdf::Geometry::BOX:
    {
      const auto& dim = static_cast<const urdf::Box&>(geom).dim;
      for (double x : axisSamples(-dim.x / 2, dim.x / 2, step))
        for (double y : axisSamples(-dim.y / 2, dim.y / 2, step))
          for (double z : axisSamples(-dim.z / 2, dim.z / 2, step))
            push(x, y, z);
      break;
    }
    case urdf::Geometry::SPHERE:
    {
      const double r = static_cast<const urdf::Sphere&>(geom).radius;
      for (double x : axisSamples(-r, r, step))
        for (double y : axisSamples(-r, r, step))
          for (double z : axisSamples(-r, r, step))
            if (x * x + y * y + z * z <= r * r)
              push(x, y, z);
      break;
    }
    case urdf::Geometry::CYLINDER:
    {
      const auto& cyl = static_cast<const urdf::Cylinder&>(geom);
      for (double x : axisSamples(-cyl.radius, cyl.radius, step))
        for (double y : axisSamples(-cyl.radius, cyl.radius, step))
          if (x * x + y * y <= cyl.radius * cyl.radius)
            for (double z : axisSamples(-cyl.length / 2, cyl.length / 2, step))
              push(x, y, z);
      break;
    }
    case urdf::Geometry::MESH:
    {
      // ponytail: mesh sampled at its vertices only (interiors unfilled, large triangles sparse).
      // Upgrade path: triangle-area surface sampling.
      const auto& mesh = static_cast<const urdf::Mesh&>(geom);
      const std::string path = resolveMeshPath(mesh.filename, urdf_dir);
      Assimp::Importer importer;
      const aiScene* scene = importer.ReadFile(path, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices);
      if (scene == nullptr || scene->mNumMeshes == 0)
        throw std::runtime_error("Failed to load collision mesh: " + path);
      for (unsigned int m = 0; m < scene->mNumMeshes; ++m)
      {
        const aiMesh* am = scene->mMeshes[m];
        for (unsigned int v = 0; v < am->mNumVertices; ++v)
          push(mesh.scale.x * am->mVertices[v].x, mesh.scale.y * am->mVertices[v].y,
               mesh.scale.z * am->mVertices[v].z);
      }
      break;
    }
  }
}

using Voxel = std::array<long, 3>;
struct VoxelHash
{
  std::size_t operator()(const Voxel& v) const
  {
    std::size_t h = 1469598103934665603ULL;
    for (long c : v)
      h = (h ^ static_cast<std::size_t>(c)) * 1099511628211ULL;
    return h;
  }
};

Voxel quantize(const Eigen::Vector3d& p, double voxel_size)
{
  return { static_cast<long>(std::floor(p.x() / voxel_size)), static_cast<long>(std::floor(p.y() / voxel_size)),
           static_cast<long>(std::floor(p.z() / voxel_size)) };
}

bool sharesSpace(const std::vector<Eigen::Vector3d>& a, const std::vector<Eigen::Vector3d>& b, double voxel_size)
{
  std::unordered_set<Voxel, VoxelHash> occ;
  occ.reserve(a.size());
  for (const auto& p : a)
    occ.insert(quantize(p, voxel_size));
  for (const auto& p : b)
    if (occ.count(quantize(p, voxel_size)))
      return true;
  return false;
}
}  // namespace

void AllowedCollisionMatrix::allow(const std::string& a, const std::string& b)
{
  allowed_.insert(key(a, b));
}

bool AllowedCollisionMatrix::allowed(const std::string& a, const std::string& b) const
{
  return allowed_.count(key(a, b)) > 0;
}

std::pair<std::string, std::string> AllowedCollisionMatrix::key(const std::string& a, const std::string& b)
{
  return a < b ? std::make_pair(a, b) : std::make_pair(b, a);
}

CollisionModel loadCollisionModel(const std::string& urdf_path, double sample_step)
{
  urdf::ModelInterfaceSharedPtr model = urdf::parseURDFFile(urdf_path);
  if (!model)
    throw std::runtime_error("Failed to parse URDF: " + urdf_path);

  const std::string urdf_dir = std::filesystem::path(urdf_path).parent_path().string();

  CollisionModel out;
  out.root = model->getRoot()->name;

  for (const auto& kv : model->links_)
  {
    const urdf::Link& link = *kv.second;
    LinkGeom lg;
    lg.name = link.name;

    // Single-collision URDFs populate `collision`; multi-collision links use `collision_array`.
    std::vector<urdf::CollisionSharedPtr> collisions = link.collision_array;
    if (collisions.empty() && link.collision)
      collisions.push_back(link.collision);

    for (const auto& col : collisions)
      if (col && col->geometry)
        sampleGeometry(*col, sample_step, urdf_dir, lg.points);

    out.links.push_back(std::move(lg));
  }

  for (const auto& kv : model->joints_)
  {
    const urdf::Joint& j = *kv.second;
    Joint joint;
    joint.name = j.name;
    joint.parent = j.parent_link_name;
    joint.child = j.child_link_name;
    joint.type = j.type;
    joint.origin = toEigen(j.parent_to_joint_origin_transform);
    joint.axis = Eigen::Vector3d(j.axis.x, j.axis.y, j.axis.z);
    if (j.limits)
    {
      joint.lower = j.limits->lower;
      joint.upper = j.limits->upper;
      joint.has_limits = true;
    }
    out.joints.push_back(std::move(joint));
  }

  return out;
}

AllowedCollisionMatrix adjacencyACM(const CollisionModel& model)
{
  AllowedCollisionMatrix acm;
  for (const Joint& j : model.joints)
    acm.allow(j.parent, j.child);
  return acm;
}

std::map<std::string, Eigen::Isometry3d> forwardKinematics(const CollisionModel& model,
                                                           const std::map<std::string, double>& joint_state)
{
  std::multimap<std::string, const Joint*> by_parent;
  for (const Joint& j : model.joints)
    by_parent.insert({ j.parent, &j });

  std::map<std::string, Eigen::Isometry3d> tf;
  tf[model.root] = Eigen::Isometry3d::Identity();

  std::vector<std::string> queue{ model.root };
  while (!queue.empty())
  {
    const std::string parent = queue.back();
    queue.pop_back();

    auto range = by_parent.equal_range(parent);
    for (auto it = range.first; it != range.second; ++it)
    {
      const Joint& j = *it->second;
      double q = 0.0;
      auto found = joint_state.find(j.name);
      if (found != joint_state.end())
        q = found->second;

      Eigen::Isometry3d motion = Eigen::Isometry3d::Identity();
      if (j.type == urdf::Joint::REVOLUTE || j.type == urdf::Joint::CONTINUOUS)
        motion.linear() = Eigen::AngleAxisd(q, j.axis.normalized()).toRotationMatrix();
      else if (j.type == urdf::Joint::PRISMATIC)
        motion.translation() = j.axis.normalized() * q;
      // FIXED / others contribute origin only.

      tf[j.child] = tf.at(parent) * j.origin * motion;
      queue.push_back(j.child);
    }
  }

  return tf;
}

bool inCollision(const CollisionModel& model, const std::map<std::string, double>& joint_state,
                 const AllowedCollisionMatrix& acm, double voxel_size,
                 const std::vector<Eigen::Vector3d>& environment_points)
{
  const std::map<std::string, Eigen::Isometry3d> tf = forwardKinematics(model, joint_state);

  struct Body
  {
    std::string name;
    std::vector<Eigen::Vector3d> points;
  };
  std::vector<Body> bodies;
  bodies.reserve(model.links.size() + 1);

  for (const LinkGeom& lg : model.links)
  {
    if (lg.points.empty())
      continue;
    const Eigen::Isometry3d& t = tf.at(lg.name);
    Body body;
    body.name = lg.name;
    body.points.reserve(lg.points.size());
    for (const Eigen::Vector3d& p : lg.points)
      body.points.push_back(t * p);
    bodies.push_back(std::move(body));
  }

  if (!environment_points.empty())
    bodies.push_back({ ENVIRONMENT, environment_points });

  for (std::size_t i = 0; i < bodies.size(); ++i)
    for (std::size_t k = i + 1; k < bodies.size(); ++k)
    {
      if (acm.allowed(bodies[i].name, bodies[k].name))
        continue;
      if (sharesSpace(bodies[i].points, bodies[k].points, voxel_size))
        return true;
    }

  return false;
}

}  // namespace reach_analysis
