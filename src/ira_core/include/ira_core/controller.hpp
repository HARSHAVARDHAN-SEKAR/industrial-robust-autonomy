// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Local planning: pure-pursuit path tracking wrapped in a sampling-based
// obstacle-avoidance layer, with the commanded speed scaled by the
// localization health supervisor.

#ifndef IRA_CORE__CONTROLLER_HPP_
#define IRA_CORE__CONTROLLER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <utility>
#include <vector>

#include "ira_core/coverage.hpp"
#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"

namespace ira_core
{

struct ControllerConfig
{
  double max_linear{0.6};
  double max_angular{1.2};
  double min_linear{0.05};
  double lookahead{0.55};
  double goal_tolerance{0.22};
  /// Capture radius for advancing past a turn waypoint (see computeCommand).
  /// Wider than goal_tolerance so the robot commits past a lane-end U-turn
  /// point it is pivoting beside, instead of orbiting it forever.
  double turn_capture_radius{0.30};
  double robot_radius{0.30};
  double safety_margin{0.15};
  double sim_horizon{1.2};      ///< forward-simulation time for candidate rollouts [s]
  int sim_steps{12};
  int angular_samples{21};
  int linear_samples{4};
  double obstacle_weight{2.5};
  double heading_weight{1.5};
  double speed_weight{0.6};
  double clearance_stop{0.28};  ///< hard stop distance to the nearest return [m]
  /// When blocked, how many waypoints ahead to search for a reachable one
  /// before giving up and pivoting. Bounds the "skip stranded segment" scan.
  std::size_t max_skip_waypoints{20};
  /// Heading error [rad] above which the robot turns in place at full rate
  /// instead of creeping forward through the turn. ~0.9 rad (50 deg) keeps
  /// ordinary lane-tracking in the smooth DWA path and only snaps the sharp
  /// lane-end U-turns and corner escapes.
  double pivot_heading_error{0.9};
  /// Back-out recovery: once the robot has been blocked with no forward option
  /// for reverse_after_ticks control cycles (a transient person clears much
  /// faster), it is wedged against a wall/obstacle, so reverse at reverse_speed
  /// to free a path instead of spinning in place until the mission times out.
  double reverse_speed{0.18};
  std::size_t reverse_after_ticks{25};
};

struct Twist2D
{
  double v{0.0};
  double omega{0.0};
};

struct ControlDebug
{
  double nearest_obstacle{99.0};
  bool blocked{false};
  bool goal_reached{false};
  double cross_track_error{0.0};
  double heading_error{0.0};
  size_t target_index{0};
  bool skipped_unreachable{false};   ///< this cycle skipped a stranded waypoint
};

/// Obstacle model built each cycle from the live laser scan (so it reacts to
/// people and carts that are deliberately *not* in the static map).
class ObstacleField
{
public:
  void update(const LaserScan2D & scan, const Pose2D & robot_pose)
  {
    points_ = scanToPoints(scan, robot_pose, 2);
  }

  void setPoints(std::vector<Eigen::Vector2d> pts) {points_ = std::move(pts);}

  double distanceTo(double x, double y) const
  {
    double best = std::numeric_limits<double>::max();
    for (const auto & p : points_) {
      const double dx = p.x() - x, dy = p.y() - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best) {best = d2;}
    }
    if (best == std::numeric_limits<double>::max()) {return 99.0;}
    return std::sqrt(best);
  }

  size_t size() const {return points_.size();}
  const std::vector<Eigen::Vector2d> & points() const {return points_;}

private:
  std::vector<Eigen::Vector2d> points_;
};

class PurePursuitController
{
public:
  PurePursuitController() = default;
  explicit PurePursuitController(const ControllerConfig & cfg)
  : cfg_(cfg) {}

  void setConfig(const ControllerConfig & cfg) {cfg_ = cfg;}
  const ControllerConfig & config() const {return cfg_;}

  /// `speed_scale` comes from the localization health supervisor.
  Twist2D computeCommand(
    const Pose2D & pose,
    const std::vector<Waypoint> & path,
    size_t & path_index,
    const ObstacleField & obstacles,
    double speed_scale,
    ControlDebug & dbg) const
  {
    Twist2D cmd;
    dbg = ControlDebug{};

    if (path.empty() || path_index >= path.size()) {
      dbg.goal_reached = true;
      return cmd;
    }

    // --- Advance along the path -------------------------------------------
    // Advance the index past every waypoint the robot is level with or beyond.
    //
    // Proximity alone is not sufficient and was the cause of a hard stall. The
    // robot steers at a lookahead point (0.55 m) that sits one or two
    // waypoints beyond path_index (spacing 0.35 m), so it cuts the corner and
    // passes path[path_index] at a lateral offset that readily exceeds
    // goal_tolerance (0.22 m) -- more so when it is pushed off-line avoiding a
    // person. It then never comes within tolerance of that waypoint, the index
    // sticks, the lookahead search keeps starting from the stale waypoint, and
    // the robot orbits it indefinitely while still reporting valid commands
    // and no blockage. Projecting onto the segment makes progress monotone:
    // once the robot is past a waypoint it stays past it, however wide it went.
    const std::size_t dbg_start_index = path_index;
    while (path_index + 1 < path.size()) {
      // Wider capture at a turn waypoint: it is approached while pivoting in
      // place (v=0), so the robot never translates within the tight
      // goal_tolerance and the segment projection never advances -- it orbits
      // the turn forever. A capture ~lookahead commits the index past the turn
      // as soon as the robot is near it, so the target becomes the next lane.
      const double capture = path[path_index].is_turn
        ? std::max(cfg_.goal_tolerance, cfg_.turn_capture_radius)
        : cfg_.goal_tolerance;
      if (dist(pose.x, pose.y, path[path_index].x, path[path_index].y) <
        capture)
      {
        ++path_index;
        continue;
      }
      const double sx = path[path_index + 1].x - path[path_index].x;
      const double sy = path[path_index + 1].y - path[path_index].y;
      const double seg2 = sx * sx + sy * sy;
      if (seg2 > 1e-9) {
        // Normalised position of the robot along this segment; >= 1 means it
        // is level with or past the far end.
        const double t =
          ((pose.x - path[path_index].x) * sx + (pose.y - path[path_index].y) * sy) / seg2;
        if (t >= 1.0) {
          ++path_index;
          continue;
        }
      }
      break;
    }
    if (path_index > dbg_start_index + 3) {
      std::fprintf(stderr,
        "[cursor-jump] advanced %zu waypoints in ONE tick at "
        "pose(%.2f,%.2f) idx %zu/%zu -- cursor outran the robot\n",
        path_index - dbg_start_index, pose.x, pose.y,
        path_index, path.size());
    }
    {
      static int dbg_tick = 0;
      if (++dbg_tick % 40 == 0) {
        std::fprintf(stderr,
          "[cov-dbg] idx %zu/%zu pose(%.2f,%.2f)\n",
          path_index, path.size(), pose.x, pose.y);
      }
    }
    if (path_index + 1 >= path.size() &&
      dist(pose.x, pose.y, path.back().x, path.back().y) < cfg_.goal_tolerance)
    {
      dbg.goal_reached = true;
      return cmd;
    }

    // --- Pick the lookahead point -----------------------------------------
    size_t target = path_index;
    for (size_t i = path_index; i < path.size(); ++i) {
      target = i;
      // Never let the steering target jump past a turn. With a full lookahead
      // the target lands on the far side of a lane-end U-turn, so pure pursuit
      // aims straight across it, collapses the arc into an in-place pivot, and
      // limit-cycles there forever. Capping the target at the first turn
      // waypoint ahead makes the robot hug the corner and follow the arc round.
      if (i > path_index && path[i].is_turn) {break;}
      if (dist(pose.x, pose.y, path[i].x, path[i].y) >= cfg_.lookahead) {break;}
    }
    dbg.target_index = target;

    const double dx = path[target].x - pose.x;
    const double dy = path[target].y - pose.y;
    const double desired_heading = std::atan2(dy, dx);
    dbg.heading_error = angleDiff(desired_heading, pose.theta);

    // Cross-track error relative to the segment we are tracking.
    dbg.cross_track_error = crossTrack(pose, path, path_index);

    // --- Safety gate --------------------------------------------------------
    dbg.nearest_obstacle = obstacles.distanceTo(pose.x, pose.y);

    const double v_max = std::max(0.0, cfg_.max_linear * clamp01(speed_scale));
    if (v_max <= 1e-6) {
      return cmd;   // health supervisor commanded a stop
    }

    // --- Brisk in-place pivot for large heading changes ---------------------
    // At a lane-end U-turn the target is ~180 deg away. Creeping forward at
    // min_linear while slowly yawing reads as "stuck spinning in the corner"
    // and barely advances. A round differential-drive robot can spin in place
    // for free (its footprint never moves), so when the heading error is large
    // just turn on the spot at full rate, then drive once roughly aligned. This
    // is how a real coverage robot flips between lanes.
    if (std::fabs(dbg.heading_error) > cfg_.pivot_heading_error) {
      cmd.v = 0.0;
      cmd.omega = (dbg.heading_error >= 0.0 ? 1.0 : -1.0) * cfg_.max_angular;
      return cmd;
    }

    // --- Sample candidate (v, omega) pairs and score them -------------------
    double best_cost = std::numeric_limits<double>::max();
    Twist2D best;
    bool found = false;

    for (int li = 0; li < cfg_.linear_samples; ++li) {
      const double v = v_max * static_cast<double>(li + 1) /
        static_cast<double>(cfg_.linear_samples);
      for (int ai = 0; ai < cfg_.angular_samples; ++ai) {
        const double frac = (cfg_.angular_samples == 1) ? 0.0
          : (2.0 * static_cast<double>(ai) / static_cast<double>(cfg_.angular_samples - 1) - 1.0);
        const double w = frac * cfg_.max_angular;

        // Roll the unicycle model forward and take the worst clearance.
        double sx = pose.x, sy = pose.y, sth = pose.theta;
        const double dt = cfg_.sim_horizon / static_cast<double>(cfg_.sim_steps);
        double min_clear = 99.0;
        bool collision = false;
        for (int s = 0; s < cfg_.sim_steps; ++s) {
          sx += v * std::cos(sth) * dt;
          sy += v * std::sin(sth) * dt;
          sth = normalizeAngle(sth + w * dt);
          const double d = obstacles.distanceTo(sx, sy);
          min_clear = std::min(min_clear, d);
          if (d < cfg_.robot_radius + cfg_.safety_margin) {
            collision = true;
            break;
          }
        }
        if (collision) {continue;}

        const double head_err = std::fabs(angleDiff(std::atan2(dy, dx), sth));
        const double cost =
          cfg_.heading_weight * head_err +
          cfg_.obstacle_weight * (1.0 / std::max(0.15, min_clear)) +
          cfg_.speed_weight * (v_max - v) / std::max(1e-3, v_max);

        if (cost < best_cost) {
          best_cost = cost;
          best.v = v;
          best.omega = w;
          found = true;
        }
      }
    }

    if (!found) {
      // The direct path to the current target is obstructed. Before falling
      // back to a pivot, try to skip forward to the next waypoint we can reach
      // in a clear straight line. This is what lets the robot give up on a lane
      // segment stranded on the far side of a shelf -- a boustrophedon lane
      // chopped by an obstacle leaves its pieces on opposite sides of it -- and
      // carry on down a reachable lane, instead of grinding the mission's
      // 6-second block timer at every shelf crossing. The segment the robot is
      // forced over is covered on a later pass or left to the edge margin.
      const double reach = cfg_.robot_radius + cfg_.safety_margin;
      for (size_t k = path_index + 1;
        k < path.size() && k <= path_index + cfg_.max_skip_waypoints; ++k)
      {
        if (lineOfSightClear(pose, path[k], obstacles, reach)) {
          if (!path[k].is_turn) {   // land on real lane work, not mid-arc
            path_index = k;
            dbg.skipped_unreachable = true;
            break;
          }
        }
      }
      // Count consecutive blocked cycles (a successful skip above frees us).
      if (dbg.skipped_unreachable) {blocked_ticks_ = 0;} else {++blocked_ticks_;}

      // --- Back-out recovery -------------------------------------------------
      // Spinning in place never frees a robot wedged against a wall or obstacle;
      // a transient person, by contrast, clears within a second or two. So once
      // we have been blocked for a while and the space behind us is clear,
      // reverse out of the wedge to open a path. While actively backing out we
      // are recovering -- not "blocked" -- so dbg.blocked stays false and the
      // mission keeps running instead of timing the lane out (COVERING->BLOCKED).
      if (!dbg.skipped_unreachable && blocked_ticks_ > cfg_.reverse_after_ticks) {
        const double back = cfg_.robot_radius + 0.30;
        const double rx = pose.x - std::cos(pose.theta) * back;
        const double ry = pose.y - std::sin(pose.theta) * back;
        if (obstacles.distanceTo(rx, ry) > cfg_.robot_radius + 0.10) {
          cmd.v = -cfg_.reverse_speed;
          cmd.omega = (dbg.heading_error >= 0.0 ? 1.0 : -1.0) * 0.6 * cfg_.max_angular;
          // After a short reverse burst, retry forward; if still stuck, back out
          // again. Cap the burst so we never reverse across the room.
          if (blocked_ticks_ > cfg_.reverse_after_ticks + 25) {blocked_ticks_ = 0;}
          return cmd;
        }
      }

      // Truly wedged (rear also blocked) or not yet time to reverse: spin in
      // place to look for a clear heading. A round footprint sweeps no new area
      // while rotating, so this is safe even hard against an obstacle.
      dbg.blocked = true;
      cmd.v = 0.0;
      cmd.omega = (dbg.heading_error >= 0.0 ? 1.0 : -1.0) * cfg_.max_angular;
      return cmd;
    }

    blocked_ticks_ = 0;   // reached here => DWA found a forward command

    // Ease off for sharp turns so the tool tracks the lane, but only gently:
    // a unicycle makes small steering corrections continuously, and a steep
    // penalty here throttles the robot to a crawl on straight lanes (the
    // 2.0 coefficient capped the sweep near 0.2 m/s whatever max_linear was).
    const double turn_penalty = 1.0 / (1.0 + 0.8 * std::fabs(best.omega));
    best.v = std::max(cfg_.min_linear, best.v * turn_penalty);
    if (std::fabs(dbg.heading_error) > 1.0) {
      best.v = std::min(best.v, cfg_.min_linear);   // turn nearly in place
    }
    return best;
  }

private:
  static double clamp01(double v) {return std::max(0.0, std::min(1.0, v));}

  /// True if a straight line from the robot to wp stays at least `clear` from
  /// every obstacle -- i.e. the robot could drive straight to it. Sampled along
  /// the segment at the robot's own radius so it cannot tunnel through a thin
  /// shelf between samples.
  static bool lineOfSightClear(
    const Pose2D & pose, const Waypoint & wp,
    const ObstacleField & obstacles, double clear)
  {
    const double dx = wp.x - pose.x, dy = wp.y - pose.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-3) {return true;}
    const double step = std::max(0.05, clear * 0.5);
    const int n = std::max(1, static_cast<int>(len / step));
    // Ignore the first `clear` metres: when the robot is blocked it is already
    // wedged against an obstacle, so the near field is never clear. The DWA
    // layer handles that first body-length; here we only ask whether the path
    // *leads* to open space the robot could not otherwise reach.
    for (int i = 1; i <= n; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(n);
      if (t * len < clear) {continue;}
      if (obstacles.distanceTo(pose.x + dx * t, pose.y + dy * t) < clear) {
        return false;
      }
    }
    return true;
  }

  static double dist(double ax, double ay, double bx, double by)
  {
    const double dx = ax - bx, dy = ay - by;
    return std::sqrt(dx * dx + dy * dy);
  }

  static double crossTrack(
    const Pose2D & pose, const std::vector<Waypoint> & path, size_t idx)
  {
    if (path.size() < 2) {return 0.0;}
    const size_t i0 = std::min(idx, path.size() - 2);
    const double ax = path[i0].x, ay = path[i0].y;
    const double bx = path[i0 + 1].x, by = path[i0 + 1].y;
    const double vx = bx - ax, vy = by - ay;
    const double len = std::sqrt(vx * vx + vy * vy);
    if (len < 1e-6) {return 0.0;}
    // Signed perpendicular distance (positive to the left of the segment).
    return ((pose.x - ax) * vy - (pose.y - ay) * vx) / len * -1.0;
  }

  mutable std::size_t blocked_ticks_{0};   // consecutive no-forward cycles
  ControllerConfig cfg_;
};

}  // namespace ira_core

#endif  // IRA_CORE__CONTROLLER_HPP_
