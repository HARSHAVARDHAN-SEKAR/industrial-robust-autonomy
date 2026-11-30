// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// 2D pose-graph SLAM back end.
//
// This is the reference implementation and the fallback path: a sparse
// Gauss-Newton optimiser over SE(2) with between-factors, prior factors and
// loop closures. When GTSAM is available the ira_slam node uses iSAM2 instead
// (incremental, better variable ordering, robust kernels); this implementation
// exists so that
//
//   a) the maths is unit-testable with no external dependency, and
//   b) `colcon build` still produces a working system on a machine without
//      GTSAM installed.
//
// Error formulation follows Grisetti et al., "A Tutorial on Graph-Based SLAM".

#ifndef IRA_CORE__POSE_GRAPH_HPP_
#define IRA_CORE__POSE_GRAPH_HPP_

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"

namespace ira_core
{

/// Relative-pose constraint between two graph nodes.
struct BetweenFactor2D
{
  size_t from{0};
  size_t to{0};
  Pose2D measured;                 ///< pose of `to` expressed in the frame of `from`
  Eigen::Matrix3d information{Eigen::Matrix3d::Identity()};
  bool loop_closure{false};        ///< true for non-sequential constraints

  BetweenFactor2D() = default;
  BetweenFactor2D(
    size_t f, size_t t, const Pose2D & z, const Eigen::Matrix3d & info,
    bool loop = false)
  : from(f), to(t), measured(z), information(info), loop_closure(loop) {}
};

/// Absolute constraint on a single node (graph anchor, or a GNSS fix).
struct PriorFactor2D
{
  size_t node{0};
  Pose2D measured;
  Eigen::Matrix3d information{Eigen::Matrix3d::Identity()};
  bool position_only{false};       ///< GNSS constrains x,y but not heading

  PriorFactor2D() = default;
  PriorFactor2D(
    size_t n, const Pose2D & z, const Eigen::Matrix3d & info, bool pos_only = false)
  : node(n), measured(z), information(info), position_only(pos_only) {}
};

struct OptimizerResult
{
  bool converged{false};
  int iterations{0};
  double initial_error{0.0};
  double final_error{0.0};
  double delta_norm{0.0};
};

struct PoseGraphConfig
{
  int max_iterations{30};
  double convergence_delta{1e-5};   ///< stop when the update norm falls below this
  double lambda{1e-6};              ///< Levenberg damping on the normal equations
  double huber_delta{2.5};          ///< robust kernel threshold, in sigmas
  bool use_robust_kernel{true};     ///< downweight suspect loop closures
};

/// Build an information matrix from independent standard deviations.
inline Eigen::Matrix3d informationFromSigmas(double sigma_xy, double sigma_theta)
{
  Eigen::Matrix3d m = Eigen::Matrix3d::Zero();
  m(0, 0) = 1.0 / (sigma_xy * sigma_xy);
  m(1, 1) = 1.0 / (sigma_xy * sigma_xy);
  m(2, 2) = 1.0 / (sigma_theta * sigma_theta);
  return m;
}

/// Compose two poses: returns a * b.
inline Pose2D composePose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.theta), s = std::sin(a.theta);
  return Pose2D(
    a.x + c * b.x - s * b.y,
    a.y + s * b.x + c * b.y,
    normalizeAngle(a.theta + b.theta));
}

/// Relative transform from `a` to `b`, i.e. a^-1 * b.
inline Pose2D relativePose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.theta), s = std::sin(a.theta);
  const double dx = b.x - a.x, dy = b.y - a.y;
  return Pose2D(
    c * dx + s * dy,
    -s * dx + c * dy,
    angleDiff(b.theta, a.theta));
}

/// Inverse of a pose, so that composePose(a, invertPose(a)) is the identity.
inline Pose2D invertPose(const Pose2D & a)
{
  const double c = std::cos(a.theta), s = std::sin(a.theta);
  return Pose2D(-(c * a.x + s * a.y), s * a.x - c * a.y, normalizeAngle(-a.theta));
}

/// Sparse Gauss-Newton pose-graph optimiser.
class PoseGraph2D
{
public:
  PoseGraph2D() = default;
  explicit PoseGraph2D(const PoseGraphConfig & cfg)
  : cfg_(cfg) {}

  void setConfig(const PoseGraphConfig & cfg) {cfg_ = cfg;}
  const PoseGraphConfig & config() const {return cfg_;}

  /// Add a node with its initial estimate; returns the node index.
  size_t addNode(const Pose2D & initial)
  {
    nodes_.push_back(initial);
    return nodes_.size() - 1;
  }

  void addBetween(const BetweenFactor2D & f)
  {
    if (f.from < nodes_.size() && f.to < nodes_.size()) {between_.push_back(f);}
  }

  void addPrior(const PriorFactor2D & f)
  {
    if (f.node < nodes_.size()) {priors_.push_back(f);}
  }

  size_t nodeCount() const {return nodes_.size();}
  size_t factorCount() const {return between_.size() + priors_.size();}

  size_t loopClosureCount() const
  {
    size_t n = 0;
    for (const auto & f : between_) {
      if (f.loop_closure) {++n;}
    }
    return n;
  }

  const std::vector<Pose2D> & nodes() const {return nodes_;}
  const Pose2D & node(size_t i) const {return nodes_[i];}
  const std::vector<BetweenFactor2D> & betweenFactors() const {return between_;}

  void setNode(size_t i, const Pose2D & p)
  {
    if (i < nodes_.size()) {nodes_[i] = p;}
  }

  void clear()
  {
    nodes_.clear();
    between_.clear();
    priors_.clear();
  }

  /// Total weighted squared error of the current configuration.
  double totalError() const
  {
    double e = 0.0;
    for (const auto & f : between_) {
      const Eigen::Vector3d r = betweenResidual(f);
      const double q = r.transpose() * f.information * r;
      e += q;
    }
    for (const auto & f : priors_) {
      const Eigen::Vector3d r = priorResidual(f);
      const double q = r.transpose() * f.information * r;
      e += q;
    }
    return e;
  }

  /// Run Gauss-Newton to convergence. Node 0 is gauge-fixed so the system is
  /// never rank deficient, even with no prior supplied.
  OptimizerResult optimize()
  {
    OptimizerResult result;
    const size_t n = nodes_.size();
    if (n < 2 || factorCount() == 0) {
      result.converged = true;
      result.initial_error = result.final_error = totalError();
      return result;
    }

    result.initial_error = totalError();
    const size_t dim = 3 * n;

    for (int iter = 0; iter < cfg_.max_iterations; ++iter) {
      std::vector<Eigen::Triplet<double>> triplets;
      triplets.reserve(between_.size() * 36 + priors_.size() * 9 + dim + 9);
      Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);

      for (const auto & f : between_) {
        Eigen::Matrix3d A, B;
        const Eigen::Vector3d r = betweenJacobians(f, A, B);
        Eigen::Matrix3d omega = f.information;
        if (cfg_.use_robust_kernel && f.loop_closure) {
          omega *= huberWeight(r, f.information);
        }
        accumulate(triplets, b, f.from, f.to, A, B, r, omega);
      }

      for (const auto & f : priors_) {
        Eigen::Matrix3d J = Eigen::Matrix3d::Identity();
        Eigen::Vector3d r = priorResidual(f);
        Eigen::Matrix3d omega = f.information;
        if (f.position_only) {
          // A GNSS fix says nothing about heading: zero that row entirely.
          r(2) = 0.0;
          omega(2, 2) = 0.0;
          J(2, 2) = 0.0;
        }
        const Eigen::Matrix3d JtO = J.transpose() * omega;
        addBlock(triplets, f.node, f.node, JtO * J);
        b.segment<3>(3 * f.node) -= JtO * r;
      }

      // Gauge fix on node 0.
      addBlock(triplets, 0, 0, Eigen::Matrix3d::Identity() * 1e6);

      // Levenberg damping for numerical safety.
      for (size_t i = 0; i < dim; ++i) {
        triplets.emplace_back(static_cast<int>(i), static_cast<int>(i), cfg_.lambda);
      }

      Eigen::SparseMatrix<double> H(static_cast<int>(dim), static_cast<int>(dim));
      H.setFromTriplets(triplets.begin(), triplets.end());
      H.makeCompressed();

      Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
      solver.compute(H);
      if (solver.info() != Eigen::Success) {
        result.iterations = iter;
        result.final_error = totalError();
        return result;
      }
      const Eigen::VectorXd dx = solver.solve(b);
      if (solver.info() != Eigen::Success) {
        result.iterations = iter;
        result.final_error = totalError();
        return result;
      }

      for (size_t i = 0; i < n; ++i) {
        nodes_[i].x += dx(3 * i + 0);
        nodes_[i].y += dx(3 * i + 1);
        nodes_[i].theta = normalizeAngle(nodes_[i].theta + dx(3 * i + 2));
      }

      result.iterations = iter + 1;
      result.delta_norm = dx.norm();
      if (result.delta_norm < cfg_.convergence_delta) {
        result.converged = true;
        break;
      }
    }

    result.final_error = totalError();
    return result;
  }

private:
  static void addBlock(
    std::vector<Eigen::Triplet<double>> & triplets,
    size_t bi, size_t bj, const Eigen::Matrix3d & block)
  {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        if (block(r, c) != 0.0) {
          triplets.emplace_back(
            static_cast<int>(3 * bi + r), static_cast<int>(3 * bj + c), block(r, c));
        }
      }
    }
  }

  static void accumulate(
    std::vector<Eigen::Triplet<double>> & triplets, Eigen::VectorXd & b,
    size_t i, size_t j, const Eigen::Matrix3d & A, const Eigen::Matrix3d & B,
    const Eigen::Vector3d & r, const Eigen::Matrix3d & omega)
  {
    const Eigen::Matrix3d AtO = A.transpose() * omega;
    const Eigen::Matrix3d BtO = B.transpose() * omega;
    addBlock(triplets, i, i, AtO * A);
    addBlock(triplets, i, j, AtO * B);
    addBlock(triplets, j, i, BtO * A);
    addBlock(triplets, j, j, BtO * B);
    b.segment<3>(3 * i) -= AtO * r;
    b.segment<3>(3 * j) -= BtO * r;
  }

  /// Residual of a between-factor, expressed in the measurement frame.
  Eigen::Vector3d betweenResidual(const BetweenFactor2D & f) const
  {
    const Pose2D predicted = relativePose(nodes_[f.from], nodes_[f.to]);
    const double cz = std::cos(f.measured.theta), sz = std::sin(f.measured.theta);
    const double dx = predicted.x - f.measured.x;
    const double dy = predicted.y - f.measured.y;
    Eigen::Vector3d r;
    r(0) = cz * dx + sz * dy;
    r(1) = -sz * dx + cz * dy;
    r(2) = angleDiff(predicted.theta, f.measured.theta);
    return r;
  }

  Eigen::Vector3d priorResidual(const PriorFactor2D & f) const
  {
    const Pose2D & p = nodes_[f.node];
    Eigen::Vector3d r;
    r(0) = p.x - f.measured.x;
    r(1) = p.y - f.measured.y;
    r(2) = angleDiff(p.theta, f.measured.theta);
    return r;
  }

  /// Residual plus the analytic Jacobians with respect to both nodes.
  Eigen::Vector3d betweenJacobians(
    const BetweenFactor2D & f, Eigen::Matrix3d & A, Eigen::Matrix3d & B) const
  {
    const Pose2D & xi = nodes_[f.from];
    const Pose2D & xj = nodes_[f.to];

    const double ci = std::cos(xi.theta), si = std::sin(xi.theta);
    const double cz = std::cos(f.measured.theta), sz = std::sin(f.measured.theta);

    Eigen::Matrix2d Ri;
    Ri << ci, -si, si, ci;
    Eigen::Matrix2d Rz;
    Rz << cz, -sz, sz, cz;
    Eigen::Matrix2d dRiT;          // d(Ri^T)/d(theta_i)
    dRiT << -si, ci, -ci, -si;

    const Eigen::Vector2d dp(xj.x - xi.x, xj.y - xi.y);
    const Eigen::Matrix2d RzT_RiT = Rz.transpose() * Ri.transpose();

    A.setZero();
    B.setZero();

    A.block<2, 2>(0, 0) = -RzT_RiT;
    A.block<2, 1>(0, 2) = Rz.transpose() * dRiT * dp;
    A(2, 2) = -1.0;

    B.block<2, 2>(0, 0) = RzT_RiT;
    B(2, 2) = 1.0;

    return betweenResidual(f);
  }

  /// Huber weight, so a single wrong loop closure cannot warp the whole graph.
  double huberWeight(const Eigen::Vector3d & r, const Eigen::Matrix3d & omega) const
  {
    const double quad = r.transpose() * omega * r;
    const double chi = std::sqrt(std::max(0.0, quad));
    if (chi <= cfg_.huber_delta) {return 1.0;}
    return cfg_.huber_delta / chi;
  }

  PoseGraphConfig cfg_;
  std::vector<Pose2D> nodes_;
  std::vector<BetweenFactor2D> between_;
  std::vector<PriorFactor2D> priors_;
};

/// A keyframe: a pose plus the scan observed there, used for loop closure.
struct Keyframe
{
  size_t node_id{0};
  Pose2D pose;
  std::vector<Eigen::Vector2d> points;   ///< scan endpoints in the keyframe frame
  double stamp{0.0};
};

/// Decides when a new keyframe is warranted and finds loop-closure candidates.
class KeyframeSelector
{
public:
  struct Config
  {
    double distance_threshold{0.75};    ///< m of travel between keyframes
    double angle_threshold{0.45};       ///< rad of rotation between keyframes
    double loop_search_radius{4.0};     ///< m, candidate search radius
    size_t min_node_gap{12};            ///< never close a loop with a recent node
    size_t max_candidates{5};
  };

  KeyframeSelector() = default;
  explicit KeyframeSelector(const Config & cfg)
  : cfg_(cfg) {}

  void setConfig(const Config & cfg) {cfg_ = cfg;}
  const Config & config() const {return cfg_;}

  bool shouldAddKeyframe(const Pose2D & current, bool first) const
  {
    if (first) {return true;}
    const double d = std::hypot(current.x - last_.x, current.y - last_.y);
    const double a = std::fabs(angleDiff(current.theta, last_.theta));
    return d >= cfg_.distance_threshold || a >= cfg_.angle_threshold;
  }

  void accept(const Pose2D & p) {last_ = p;}

  /// Indices of past keyframes that are spatially near `current` but far away
  /// in graph index, i.e. plausible revisits.
  std::vector<size_t> findCandidates(
    const std::vector<Keyframe> & keyframes, const Pose2D & current) const
  {
    if (keyframes.size() <= cfg_.min_node_gap) {return {};}
    std::vector<std::pair<double, size_t>> scored;
    const size_t limit = keyframes.size() - cfg_.min_node_gap;
    for (size_t i = 0; i < limit; ++i) {
      const double d = std::hypot(
        keyframes[i].pose.x - current.x, keyframes[i].pose.y - current.y);
      if (d <= cfg_.loop_search_radius) {scored.emplace_back(d, i);}
    }
    std::sort(scored.begin(), scored.end());
    std::vector<size_t> out;
    for (size_t k = 0; k < scored.size() && k < cfg_.max_candidates; ++k) {
      out.push_back(scored[k].second);
    }
    return out;
  }

private:
  Config cfg_;
  Pose2D last_;
};

}  // namespace ira_core

#endif  // IRA_CORE__POSE_GRAPH_HPP_
