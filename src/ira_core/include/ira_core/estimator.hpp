// Copyright 2026 Harshavardhan Sekar. Apache-2.0
#ifndef IRA_CORE__ESTIMATOR_HPP_
#define IRA_CORE__ESTIMATOR_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

#include "ira_core/grid_map.hpp"

namespace ira_core
{

/// A laser scan expressed in the sensor frame.
struct LaserScan2D
{
  double angle_min{-M_PI};
  double angle_increment{0.0};
  double range_min{0.05};
  double range_max{20.0};
  std::vector<double> ranges;

  size_t size() const {return ranges.size();}

  double angleAt(size_t i) const
  {
    return angle_min + static_cast<double>(i) * angle_increment;
  }

  bool valid(size_t i) const
  {
    const double r = ranges[i];
    return std::isfinite(r) && r >= range_min && r <= range_max * 0.999;
  }
};

/// Transform scan endpoints into the world frame given a sensor pose.
inline std::vector<Eigen::Vector2d> scanToPoints(
  const LaserScan2D & scan, const Pose2D & pose, size_t stride = 1)
{
  std::vector<Eigen::Vector2d> pts;
  if (stride == 0) {stride = 1;}
  pts.reserve(scan.size() / stride + 1);
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  for (size_t i = 0; i < scan.size(); i += stride) {
    if (!scan.valid(i)) {continue;}
    const double a = scan.angleAt(i);
    const double lx = scan.ranges[i] * std::cos(a);
    const double ly = scan.ranges[i] * std::sin(a);
    pts.emplace_back(pose.x + c * lx - s * ly, pose.y + s * lx + c * ly);
  }
  return pts;
}

/// Score a candidate pose against the likelihood field. Range [0,1].
inline double scoreScan(
  const LaserScan2D & scan, const Pose2D & pose,
  const LikelihoodField & field, size_t stride = 4)
{
  if (!field.valid()) {return 0.0;}
  const auto pts = scanToPoints(scan, pose, stride);
  if (pts.empty()) {return 0.0;}
  double acc = 0.0;
  for (const auto & p : pts) {
    acc += field.likelihoodAt(p.x(), p.y());
  }
  return acc / static_cast<double>(pts.size());
}

/// Multi-resolution correlative scan matcher (Olson-style, brute force but
/// coarse-to-fine so it stays real-time for a 2D service robot).
struct ScanMatchResult
{
  Pose2D pose;
  double score{0.0};
  bool converged{false};
};

inline ScanMatchResult matchScan(
  const LaserScan2D & scan, const Pose2D & initial,
  const LikelihoodField & field,
  double search_xy = 0.30, double search_theta = 0.20)
{
  ScanMatchResult result;
  result.pose = initial;
  result.score = scoreScan(scan, initial, field);
  if (!field.valid() || scan.size() == 0) {return result;}

  Pose2D best = initial;
  double best_score = result.score;

  // Three refinement passes, each halving the search window.
  double dxy = search_xy, dth = search_theta;
  for (int pass = 0; pass < 3; ++pass) {
    const double step_xy = std::max(0.01, dxy / 4.0);
    const double step_th = std::max(0.005, dth / 4.0);
    const size_t stride = (pass == 0) ? 6 : 3;
    Pose2D centre = best;
    for (double dx = -dxy; dx <= dxy + 1e-9; dx += step_xy) {
      for (double dy = -dxy; dy <= dxy + 1e-9; dy += step_xy) {
        for (double dt = -dth; dt <= dth + 1e-9; dt += step_th) {
          const Pose2D cand(centre.x + dx, centre.y + dy, normalizeAngle(centre.theta + dt));
          const double s = scoreScan(scan, cand, field, stride);
          if (s > best_score) {
            best_score = s;
            best = cand;
          }
        }
      }
    }
    dxy *= 0.4;
    dth *= 0.4;
  }

  result.pose = best;
  result.score = scoreScan(scan, best, field, 2);
  result.converged = result.score > 0.35;
  return result;
}

/// Global relocalization: coarse sweep over all free cells of the map.
/// This is what runs after a "kidnapped robot" event.
inline ScanMatchResult globalRelocalize(
  const LaserScan2D & scan, const GridMap & map,
  const LikelihoodField & field,
  double xy_step = 0.6, int theta_bins = 24)
{
  ScanMatchResult best;
  best.score = -1.0;
  const double x0 = map.originX();
  const double y0 = map.originY();
  const double x1 = x0 + map.width() * map.resolution();
  const double y1 = y0 + map.height() * map.resolution();

  for (double x = x0; x <= x1; x += xy_step) {
    for (double y = y0; y <= y1; y += xy_step) {
      if (!map.isFree(x, y)) {continue;}
      for (int t = 0; t < theta_bins; ++t) {
        const double th = -M_PI + 2.0 * M_PI * static_cast<double>(t) /
          static_cast<double>(theta_bins);
        const Pose2D cand(x, y, th);
        const double s = scoreScan(scan, cand, field, 10);
        if (s > best.score) {
          best.score = s;
          best.pose = cand;
        }
      }
    }
  }
  if (best.score < 0.0) {return best;}
  // Local refinement around the coarse winner.
  ScanMatchResult refined = matchScan(scan, best.pose, field, 0.6, 0.35);
  refined.converged = refined.score > 0.45;
  return refined;
}

/// 3-state EKF (x, y, theta) fusing wheel odometry + gyro prediction with
/// scan-match and GNSS corrections. Covariance is exported so the health
/// supervisor can reason about it.
class PoseEkf
{
public:
  PoseEkf()
  {
    x_.setZero();
    P_ = Eigen::Matrix3d::Identity() * 0.01;
  }

  void reset(const Pose2D & pose, double sigma_xy = 0.05, double sigma_theta = 0.02)
  {
    x_ << pose.x, pose.y, pose.theta;
    P_.setZero();
    P_(0, 0) = sigma_xy * sigma_xy;
    P_(1, 1) = sigma_xy * sigma_xy;
    P_(2, 2) = sigma_theta * sigma_theta;
  }

  Pose2D pose() const {return Pose2D(x_(0), x_(1), normalizeAngle(x_(2)));}
  const Eigen::Matrix3d & covariance() const {return P_;}
  double covarianceTrace() const {return P_.trace();}

  /// Motion update from body-frame velocities.
  /// `slip_factor` (>=1) inflates the process noise when the slip detector
  /// says wheel odometry disagrees with the IMU.
  void predict(double v, double omega, double dt, double slip_factor = 1.0)
  {
    if (dt <= 0.0) {return;}
    const double th = x_(2);
    const double c = std::cos(th), s = std::sin(th);

    x_(0) += v * c * dt;
    x_(1) += v * s * dt;
    x_(2) = normalizeAngle(x_(2) + omega * dt);

    Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
    F(0, 2) = -v * s * dt;
    F(1, 2) = v * c * dt;

    const double sv = std::max(0.02, std::fabs(v) * 0.15) * slip_factor;
    const double sw = std::max(0.02, std::fabs(omega) * 0.15) * slip_factor;
    Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
    Q(0, 0) = sv * sv * dt * dt;
    Q(1, 1) = sv * sv * dt * dt;
    Q(2, 2) = sw * sw * dt * dt;

    P_ = F * P_ * F.transpose() + Q;
  }

  /// Full pose correction (scan match result). Returns the Mahalanobis
  /// innovation magnitude so callers can gate outliers.
  double updatePose(const Pose2D & meas, double sigma_xy, double sigma_theta)
  {
    Eigen::Vector3d z(meas.x, meas.y, meas.theta);
    Eigen::Vector3d y;
    y(0) = z(0) - x_(0);
    y(1) = z(1) - x_(1);
    y(2) = angleDiff(z(2), x_(2));

    Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
    R(0, 0) = sigma_xy * sigma_xy;
    R(1, 1) = sigma_xy * sigma_xy;
    R(2, 2) = sigma_theta * sigma_theta;

    const Eigen::Matrix3d S = P_ + R;
    const Eigen::Matrix3d K = P_ * S.inverse();
    x_ += K * y;
    x_(2) = normalizeAngle(x_(2));
    P_ = (Eigen::Matrix3d::Identity() - K) * P_;
    symmetrize();
    return std::sqrt(std::fabs(y.transpose() * S.inverse() * y));
  }

  /// Position-only correction (GNSS / RTK).
  double updatePosition(double mx, double my, double sigma_xy)
  {
    Eigen::Matrix<double, 2, 3> H = Eigen::Matrix<double, 2, 3>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    Eigen::Vector2d y(mx - x_(0), my - x_(1));
    Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * sigma_xy * sigma_xy;
    const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
    const Eigen::Matrix<double, 3, 2> K = P_ * H.transpose() * S.inverse();
    x_ += K * y;
    x_(2) = normalizeAngle(x_(2));
    P_ = (Eigen::Matrix3d::Identity() - K * H) * P_;
    symmetrize();
    return std::sqrt(std::fabs(y.transpose() * S.inverse() * y));
  }

  /// Heading-only correction (magnetometer / gyro-integrated yaw).
  double updateHeading(double meas_theta, double sigma_theta)
  {
    Eigen::Matrix<double, 1, 3> H = Eigen::Matrix<double, 1, 3>::Zero();
    H(0, 2) = 1.0;
    const double y = angleDiff(meas_theta, x_(2));
    const double S = (H * P_ * H.transpose())(0, 0) + sigma_theta * sigma_theta;
    const Eigen::Vector3d K = P_ * H.transpose() / S;
    x_ += K * y;
    x_(2) = normalizeAngle(x_(2));
    P_ = (Eigen::Matrix3d::Identity() - K * H) * P_;
    symmetrize();
    return std::fabs(y) / std::sqrt(S);
  }

private:
  void symmetrize()
  {
    P_ = 0.5 * (P_ + P_.transpose());
    for (int i = 0; i < 3; ++i) {
      if (P_(i, i) < 1e-9) {P_(i, i) = 1e-9;}
    }
  }

  Eigen::Vector3d x_;
  Eigen::Matrix3d P_;
};

/// Compares wheel-odometry angular rate against the gyro to detect slip,
/// and linear acceleration consistency to detect wheel spin in mud.
class SlipDetector
{
public:
  void update(double wheel_omega, double gyro_omega, double wheel_v, double dt)
  {
    if (dt <= 0.0) {return;}
    const double err = std::fabs(wheel_omega - gyro_omega);
    // Normalise against a reasonable rotation scale (0.5 rad/s).
    const double inst = std::min(1.0, err / 0.5);
    // Sustained high commanded speed with no measured rotation *and* no
    // measured translation is a spin-in-place signature.
    const double spin = (std::fabs(wheel_v) > 0.15 && std::fabs(gyro_omega) < 0.02 &&
      std::fabs(wheel_omega) > 0.10) ? 0.5 : 0.0;
    const double target = std::min(1.0, inst + spin);
    const double alpha = std::min(1.0, dt / 0.5);
    slip_ = (1.0 - alpha) * slip_ + alpha * target;
  }

  double slip() const {return slip_;}

  /// Multiplier applied to the EKF process noise.
  double covarianceInflation() const {return 1.0 + 9.0 * slip_ * slip_;}

  void reset() {slip_ = 0.0;}

private:
  double slip_{0.0};
};

}  // namespace ira_core

#endif  // IRA_CORE__ESTIMATOR_HPP_
