#include <reach_analysis/run.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>

namespace reach_analysis
{
namespace
{
// urdf::Joint enum values (Joint::type mirrors them; see collision.h).
bool movable(const Joint& j)
{
  return j.type == 1 /*REVOLUTE*/ || j.type == 2 /*CONTINUOUS*/ || j.type == 3 /*PRISMATIC*/;
}

Eigen::Isometry3d tipPose(const CollisionModel& model, const std::string& tip, const std::map<std::string, double>& s)
{
  return forwardKinematics(model, s).at(tip);
}

// 6-vector pose error: translation delta + orientation delta as an axis-angle rotation vector.
Eigen::Matrix<double, 6, 1> poseError(const Eigen::Isometry3d& current, const Eigen::Isometry3d& target)
{
  Eigen::Matrix<double, 6, 1> e;
  e.head<3>() = target.translation() - current.translation();
  const Eigen::AngleAxisd aa(target.linear() * current.linear().transpose());
  e.tail<3>() = aa.angle() * aa.axis();
  return e;
}

// ponytail: finite-difference tip Jacobian recomputes full-tree FK per column (O(links) each).
// Fine for the small chains here; upgrade path is a chain-local FK that skips untouched subtrees.
Eigen::MatrixXd jacobian(const CollisionModel& model, const std::vector<Joint>& chain, const std::string& tip,
                         const std::map<std::string, double>& state)
{
  constexpr double eps = 1e-6;
  const Eigen::Isometry3d t0 = tipPose(model, tip, state);
  std::map<std::string, double> s = state;
  Eigen::MatrixXd j(6, chain.size());
  for (std::size_t i = 0; i < chain.size(); ++i)
  {
    const double q0 = s[chain[i].name];
    s[chain[i].name] = q0 + eps;
    const Eigen::Isometry3d t1 = tipPose(model, tip, s);
    s[chain[i].name] = q0;
    j.col(i) = poseError(t0, t1) / eps;  // twist from t0 to t1, per unit joint motion
  }
  return j;
}

std::string detectTip(const CollisionModel& model)
{
  std::set<std::string> parents, children;
  for (const Joint& j : model.joints)
  {
    parents.insert(j.parent);
    children.insert(j.child);
  }
  // Leaves are links that are some joint's child but never a joint's parent.
  std::string best;
  std::size_t best_depth = 0;
  for (const std::string& c : children)
  {
    if (parents.count(c))
      continue;
    const std::size_t depth = jointChain(model, c).size();
    if (depth > best_depth || (depth == best_depth && (best.empty() || c < best)))
    {
      best_depth = depth;
      best = c;
    }
  }
  if (best.empty())
    throw std::runtime_error("Could not auto-detect a tip link; set RunParams::tip_link");
  return best;
}

void parallelFor(std::size_t n, std::size_t max_threads, const std::function<void(std::size_t)>& fn)
{
  const std::size_t nthreads = std::max<std::size_t>(1, std::min(max_threads, n));
  if (nthreads <= 1 || n <= 1)
  {
    for (std::size_t i = 0; i < n; ++i)
      fn(i);
    return;
  }
  const std::size_t chunk = (n + nthreads - 1) / nthreads;
  std::vector<std::thread> pool;
  for (std::size_t b = 0; b < n; b += chunk)
  {
    const std::size_t end = std::min(n, b + chunk);
    pool.emplace_back([&fn, b, end] {
      for (std::size_t i = b; i < end; ++i)
        fn(i);
    });
  }
  for (std::thread& t : pool)
    t.join();
}

// Multi-restart IK + feasibility + scoring for a single target pose.
// seed_index makes the random restarts deterministic so parallel == serial.
ReachRecord solveOne(const CollisionModel& model, const AllowedCollisionMatrix& acm, const std::vector<Joint>& chain,
                     const std::string& tip, const Eigen::Isometry3d& target, const Parameters& params,
                     const RunParams& rp, std::size_t seed_index)
{
  std::mt19937 rng(static_cast<std::mt19937::result_type>(seed_index));
  double best_score = -1.0;
  std::map<std::string, double> best_state;

  for (int attempt = 0; attempt < std::max(1, rp.n_restarts); ++attempt)
  {
    std::map<std::string, double> seed;
    if (attempt == 0)
    {
      seed = params.seed_state;  // solveIK reads only the chain joints it needs
    }
    else
    {
      for (const Joint& j : chain)
      {
        const double lo = j.has_limits ? j.lower : -M_PI;
        const double hi = j.has_limits ? j.upper : M_PI;
        seed[j.name] = std::uniform_real_distribution<double>(lo, hi)(rng);
      }
    }

    const auto sol = solveIK(model, chain, tip, target, seed, rp);
    if (!sol)
      continue;
    if (inCollision(model, *sol, acm, rp.voxel_size))
      continue;

    const double score = manipulability(model, chain, tip, *sol);
    if (score > best_score)
    {
      best_score = score;
      best_state = *sol;
    }
  }

  if (best_score < 0.0)
    return ReachRecord(false, target, params.seed_state, {}, 0.0);
  return ReachRecord(true, target, params.seed_state, best_state, best_score);
}

// KD-tree neighbor indices (within `radius`) for every record's goal position.
std::vector<std::vector<int>> neighbors(const ReachResult& db, double radius)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  cloud->reserve(db.size());
  for (const ReachRecord& r : db)
  {
    const Eigen::Vector3d p = r.goal.translation();
    cloud->push_back(pcl::PointXYZ(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
  }

  pcl::search::KdTree<pcl::PointXYZ> tree;
  tree.setInputCloud(cloud);

  std::vector<std::vector<int>> out(db.size());
  std::vector<float> dist;
  for (std::size_t i = 0; i < db.size(); ++i)
    tree.radiusSearch(cloud->at(i), radius, out[i], dist);
  return out;
}
}  // namespace

std::vector<Joint> jointChain(const CollisionModel& model, const std::string& tip_link)
{
  const std::string tip = tip_link.empty() ? detectTip(model) : tip_link;

  std::map<std::string, const Joint*> by_child;
  for (const Joint& j : model.joints)
    by_child[j.child] = &j;

  std::vector<Joint> chain;
  std::string link = tip;
  std::set<std::string> visited;  // guard against a malformed cyclic tree
  while (by_child.count(link) && visited.insert(link).second)
  {
    const Joint& j = *by_child.at(link);
    if (movable(j))
      chain.push_back(j);
    link = j.parent;
  }
  std::reverse(chain.begin(), chain.end());
  return chain;
}

double manipulability(const CollisionModel& model, const std::vector<Joint>& chain, const std::string& tip_link,
                      const std::map<std::string, double>& state)
{
  if (chain.empty())
    return 0.0;
  const Eigen::MatrixXd j = jacobian(model, chain, tip_link, state);
  // Product of singular values = sqrt(det(J J^T)) for full-rank tall/square J, but stays
  // well-defined (and correctly ->0 at singularities) when there are fewer joints than task DOFs.
  const Eigen::VectorXd sv = j.jacobiSvd().singularValues();
  double w = 1.0;
  for (int i = 0; i < sv.size(); ++i)
    w *= sv(i);
  return w;
}

std::optional<std::map<std::string, double>> solveIK(const CollisionModel& model, const std::vector<Joint>& chain,
                                                     const std::string& tip_link, const Eigen::Isometry3d& target,
                                                     const std::map<std::string, double>& seed, const RunParams& params)
{
  if (chain.empty())
    return std::nullopt;

  std::map<std::string, double> state;
  for (const Joint& j : chain)
  {
    const auto it = seed.find(j.name);
    state[j.name] = it != seed.end() ? it->second : 0.0;
  }

  const Eigen::Matrix<double, 6, 6> damping =
      params.ik_lambda * params.ik_lambda * Eigen::Matrix<double, 6, 6>::Identity();

  for (int iter = 0; iter < params.ik_max_iters; ++iter)
  {
    const Eigen::Matrix<double, 6, 1> e = poseError(tipPose(model, tip_link, state), target);
    if (e.norm() < params.ik_tolerance)
      break;

    const Eigen::MatrixXd j = jacobian(model, chain, tip_link, state);
    // Damped least squares: dq = J^T (J J^T + lambda^2 I)^-1 e.
    Eigen::VectorXd dq = j.transpose() * (j * j.transpose() + damping).ldlt().solve(e);

    for (std::size_t i = 0; i < chain.size(); ++i)
    {
      const double step = std::clamp(dq(i), -params.ik_step_clamp, params.ik_step_clamp);
      double q = state[chain[i].name] + step;
      if (chain[i].has_limits)  // hard-clamp keeps the solver inside the feasible box
        q = std::clamp(q, chain[i].lower, chain[i].upper);
      state[chain[i].name] = q;
    }
  }

  if (poseError(tipPose(model, tip_link, state), target).norm() > params.ik_tolerance)
    return std::nullopt;

  for (const Joint& j : chain)
    if (j.has_limits &&
        (state[j.name] < j.lower - params.limit_tolerance || state[j.name] > j.upper + params.limit_tolerance))
      return std::nullopt;

  return state;
}

ReachResult run(const CollisionModel& model, const AllowedCollisionMatrix& acm, const VectorIsometry3d& targets,
                const Parameters& params, const RunParams& run_params)
{
  const std::string tip = run_params.tip_link.empty() ? detectTip(model) : run_params.tip_link;
  const std::vector<Joint> chain = jointChain(model, tip);

  ReachResult out(targets.size());
  parallelFor(targets.size(), params.max_threads,
              [&](std::size_t i) { out[i] = solveOne(model, acm, chain, tip, targets[i], params, run_params, i); });
  return out;
}

ReachResult optimize(const ReachResult& seed, const CollisionModel& model, const AllowedCollisionMatrix& acm,
                     const Parameters& params, const RunParams& run_params)
{
  const std::string tip = run_params.tip_link.empty() ? detectTip(model) : run_params.tip_link;
  const std::vector<Joint> chain = jointChain(model, tip);
  // ponytail: KD-tree built once - target positions are fixed across passes. If poses ever move,
  // rebuild per pass.
  const std::vector<std::vector<int>> nbrs = neighbors(seed, params.radius);

  ReachResult current = seed;
  double prev_total = calculateResults(current).total_pose_score;

  for (int step = 0; step < params.max_steps; ++step)
  {
    const ReachResult snapshot = current;  // double-buffer: read old, write new (order-independent)
    parallelFor(snapshot.size(), params.max_threads, [&](std::size_t i) {
      if (!snapshot[i].reached)
        return;
      double best_score = snapshot[i].score;
      std::map<std::string, double> best_state = snapshot[i].goal_state;
      bool improved = false;

      for (int n : nbrs[i])
      {
        if (n == static_cast<int>(i) || !snapshot[n].reached)
          continue;
        const auto sol = solveIK(model, chain, tip, snapshot[i].goal, snapshot[n].goal_state, run_params);
        if (!sol || inCollision(model, *sol, acm, run_params.voxel_size))
          continue;
        const double score = manipulability(model, chain, tip, *sol);
        if (score > best_score)
        {
          best_score = score;
          best_state = *sol;
          improved = true;
        }
      }

      if (improved)
        current[i] = ReachRecord(true, snapshot[i].goal, snapshot[i].seed_state, best_state, best_score);
    });

    const double total = calculateResults(current).total_pose_score;
    if (total - prev_total < params.step_improvement_threshold)
      break;
    prev_total = total;
  }

  return current;
}

}  // namespace reach_analysis
