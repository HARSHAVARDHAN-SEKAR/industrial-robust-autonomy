// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Agricultural profile: crop-row perception and headland turning.
//
// Row centre is estimated from the laser return histogram in the robot frame,
// which is deliberately simple and robust to missing plants -- the point is
// that row following must survive when GNSS does not.

#ifndef IRA_CORE__ROW_NAVIGATION_HPP_
#define IRA_CORE__ROW_NAVIGATION_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "ira_core/coverage.hpp"
#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"

namespace ira_core
{

struct RowEstimate
{
  bool valid{false};
  double left_offset{0.0};    ///< lateral distance to the left row [m], +left
  double right_offset{0.0};   ///< lateral distance to the right row [m], -right
  double cross_track_error{0.0};  ///< +ve means robot is left of the centreline
  double heading_error{0.0};      ///< +ve means robot points left of the row
  double confidence{0.0};
};

class CropRowDetector
{
public:
  struct Config
  {
    double max_range{6.0};
    double lateral_window{2.0};  ///< only consider returns within +-this [m]
    double forward_window{4.0};  ///< only consider returns ahead by this [m]
    double bin_width{0.10};
    size_t min_bin_count{4};
    double expected_row_spacing{1.2};
  };

  CropRowDetector() = default;
  explicit CropRowDetector(const Config & cfg)
  : cfg_(cfg) {}

  void setConfig(const Config & cfg) {cfg_ = cfg;}

  RowEstimate detect(const LaserScan2D & scan) const
  {
    RowEstimate est;
    // Build a lateral histogram of returns in the robot body frame, and fit a
    // line to each side so we can recover heading as well as offset.
    const int nbins = static_cast<int>(2.0 * cfg_.lateral_window / cfg_.bin_width) + 1;
    if (nbins <= 2) {return est;}
    std::vector<size_t> hist(static_cast<size_t>(nbins), 0);
    std::vector<Eigen::Vector2d> left_pts, right_pts;

    for (size_t i = 0; i < scan.size(); ++i) {
      if (!scan.valid(i)) {continue;}
      const double r = scan.ranges[i];
      if (r > cfg_.max_range) {continue;}
      const double a = scan.angleAt(i);
      const double bx = r * std::cos(a);
      const double by = r * std::sin(a);
      if (bx < 0.05 || bx > cfg_.forward_window) {continue;}
      if (std::fabs(by) > cfg_.lateral_window) {continue;}
      const int bin = static_cast<int>((by + cfg_.lateral_window) / cfg_.bin_width);
      if (bin >= 0 && bin < nbins) {hist[static_cast<size_t>(bin)]++;}
      if (by > 0.15) {left_pts.emplace_back(bx, by);}
      if (by < -0.15) {right_pts.emplace_back(bx, by);}
    }

    // Strongest bin on each side of the robot.
    const int centre_bin = nbins / 2;
    int best_left = -1, best_right = -1;
    size_t cl = 0, cr = 0;
    for (int b = centre_bin + 1; b < nbins; ++b) {
      if (hist[static_cast<size_t>(b)] > cl) {cl = hist[static_cast<size_t>(b)]; best_left = b;}
    }
    for (int b = centre_bin - 1; b >= 0; --b) {
      if (hist[static_cast<size_t>(b)] > cr) {cr = hist[static_cast<size_t>(b)]; best_right = b;}
    }

    const bool have_left = best_left >= 0 && cl >= cfg_.min_bin_count;
    const bool have_right = best_right >= 0 && cr >= cfg_.min_bin_count;
    if (!have_left && !have_right) {return est;}

    auto binToOffset = [&](int b) {
        return (static_cast<double>(b) + 0.5) * cfg_.bin_width - cfg_.lateral_window;
      };

    if (have_left) {est.left_offset = binToOffset(best_left);}
    if (have_right) {est.right_offset = binToOffset(best_right);}

    if (have_left && have_right) {
      const double centre = 0.5 * (est.left_offset + est.right_offset);
      est.cross_track_error = centre;   // robot is at 0; centre>0 => centreline is left
      est.confidence = 1.0;
    } else if (have_left) {
      const double centre = est.left_offset - cfg_.expected_row_spacing * 0.5;
      est.cross_track_error = centre;
      est.confidence = 0.5;
    } else {
      const double centre = est.right_offset + cfg_.expected_row_spacing * 0.5;
      est.cross_track_error = centre;
      est.confidence = 0.5;
    }

    // Heading from a least-squares fit of whichever side has more support.
    const auto & side = (left_pts.size() >= right_pts.size()) ? left_pts : right_pts;
    est.heading_error = fitHeading(side);
    est.valid = true;
    return est;
  }

private:
  /// Fit y = m*x + c over body-frame points; row heading error = atan(m).
  static double fitHeading(const std::vector<Eigen::Vector2d> & pts)
  {
    if (pts.size() < 4) {return 0.0;}
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    const double n = static_cast<double>(pts.size());
    for (const auto & p : pts) {
      sx += p.x();
      sy += p.y();
      sxx += p.x() * p.x();
      sxy += p.x() * p.y();
    }
    const double den = n * sxx - sx * sx;
    if (std::fabs(den) < 1e-9) {return 0.0;}
    const double m = (n * sxy - sx * sy) / den;
    return std::atan(m);
  }

  Config cfg_;
};

/// Generates the U-shaped (or Omega-shaped) manoeuvre that carries the robot
/// from the end of one crop row to the start of the next.
struct HeadlandConfig
{
  double row_spacing{1.2};
  double min_turn_radius{0.9};
  double headland_depth{2.5};   ///< how far past the row end we may drive
  double waypoint_spacing{0.25};
};

/// `exit_pose` is the pose at the end of the current row (heading along it).
/// `next_row_offset` is the lateral distance to the next row centreline
/// (positive = to the robot's left).
inline std::vector<Waypoint> generateHeadlandTurn(
  const Pose2D & exit_pose, double next_row_offset,
  const HeadlandConfig & cfg, int next_lane_id)
{
  std::vector<Waypoint> path;
  const double d = std::fabs(next_row_offset);
  const double sign = (next_row_offset >= 0.0) ? 1.0 : -1.0;
  const double c = std::cos(exit_pose.theta), s = std::sin(exit_pose.theta);

  auto push = [&](double fwd, double lat) {
      Waypoint wp;
      wp.x = exit_pose.x + c * fwd - s * lat;
      wp.y = exit_pose.y + s * fwd + c * lat;
      wp.lane = next_lane_id;
      wp.is_turn = true;
      path.push_back(wp);
    };

  double end_fwd = 0.0;   // body-frame forward coordinate where the turn ends

  if (d >= 2.0 * cfg.min_turn_radius) {
    // ---- Pi turn: a plain half circle of radius d/2 --------------------
    // Starts at (0,0) heading +fwd, ends at (0, sign*d) heading -fwd.
    const double r = d * 0.5;
    const int n = std::max(6, static_cast<int>(M_PI * r / cfg.waypoint_spacing));
    for (int i = 0; i <= n; ++i) {
      const double phi = M_PI * static_cast<double>(i) / static_cast<double>(n);
      push(r * std::sin(phi), sign * r * (1.0 - std::cos(phi)));
    }
    end_fwd = 0.0;
  } else {
    // ---- Bulb / Omega turn --------------------------------------------
    // Rows are closer together than the minimum turning diameter, so the
    // robot first swings *away* from the next row, then loops back through
    // 270 degrees. This is the standard manoeuvre for narrow row spacing.
    const double r = cfg.min_turn_radius;

    // Phase 1: quarter circle away from the next row.
    // Centre at (0, -sign*r); ends at (r, -sign*r) heading across the rows.
    const int n1 = std::max(4, static_cast<int>(0.5 * M_PI * r / cfg.waypoint_spacing));
    for (int i = 0; i <= n1; ++i) {
      const double phi = 0.5 * M_PI * static_cast<double>(i) / static_cast<double>(n1);
      push(r * std::sin(phi), -sign * r * (1.0 - std::cos(phi)));
    }

    // Phase 2: 270 degree loop of radius (r + d) in the opposite sense.
    // Centre C is one bulb-radius ahead of the phase-1 exit point, so the
    // loop closes onto lateral offset sign*d exactly.
    const double rb = r + d;
    const double cx = r + rb;
    const double cy = -sign * r;
    const double alpha0 = M_PI;   // phase-1 exit lies at angle pi around C
    const int n2 = std::max(8, static_cast<int>(1.5 * M_PI * rb / cfg.waypoint_spacing));
    for (int i = 1; i <= n2; ++i) {
      const double psi = 1.5 * M_PI * static_cast<double>(i) / static_cast<double>(n2);
      const double alpha = alpha0 + sign * psi;
      push(cx + rb * std::cos(alpha), cy + rb * std::sin(alpha));
    }
    end_fwd = cx;   // we exit the loop this far forward, heading back down
  }

  // Lead-in: drive back down the field along the next row centreline.
  const int lead = std::max(2, static_cast<int>(cfg.headland_depth / cfg.waypoint_spacing));
  for (int i = 1; i <= lead; ++i) {
    push(end_fwd - cfg.waypoint_spacing * static_cast<double>(i), sign * d);
  }
  return path;
}

/// Field mission: ordered traversal of crop rows with skip-and-retry.
class FieldMission
{
public:
  struct Config
  {
    double row_spacing{1.2};
    double row_length{40.0};
    double field_origin_x{0.0};
    double field_origin_y{0.0};
    int row_count{48};
    double waypoint_spacing{0.5};
  };

  FieldMission() = default;

  explicit FieldMission(const Config & cfg)
  : cfg_(cfg) {}

  void build()
  {
    waypoints_.clear();
    for (int r = 0; r < cfg_.row_count; ++r) {
      const double y = cfg_.field_origin_y + r * cfg_.row_spacing;
      const bool forward = (r % 2 == 0);
      const int n = std::max(1, static_cast<int>(cfg_.row_length / cfg_.waypoint_spacing));
      for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        Waypoint wp;
        wp.x = cfg_.field_origin_x + (forward ? t : 1.0 - t) * cfg_.row_length;
        wp.y = y;
        wp.lane = r;
        wp.is_turn = (i == n);
        waypoints_.push_back(wp);
      }
    }
  }

  const std::vector<Waypoint> & waypoints() const {return waypoints_;}
  int rowCount() const {return cfg_.row_count;}
  const Config & config() const {return cfg_;}

private:
  Config cfg_;
  std::vector<Waypoint> waypoints_;
};

}  // namespace ira_core

#endif  // IRA_CORE__ROW_NAVIGATION_HPP_
