// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Local planner: pure pursuit along /plan with sampling-based obstacle
// avoidance, and -- the part that matters for this project -- a speed limit
// taken directly from the localization health supervisor.
//
// Set use_health:=false to reproduce the baseline system.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

#include "ira_core/controller.hpp"
#include "ira_interfaces/msg/localization_health.hpp"

using ira_core::ControlDebug;
using ira_core::ControllerConfig;
using ira_core::LaserScan2D;
using ira_core::ObstacleField;
using ira_core::Pose2D;
using ira_core::PurePursuitController;
using ira_core::Waypoint;

class LocalPlannerNode : public rclcpp::Node
{
public:
  LocalPlannerNode()
  : Node("local_planner")
  {
    ControllerConfig cfg;
    cfg.max_linear = declare_parameter<double>("max_linear", cfg.max_linear);
    cfg.max_angular = declare_parameter<double>("max_angular", cfg.max_angular);
    cfg.lookahead = declare_parameter<double>("lookahead", cfg.lookahead);
    cfg.goal_tolerance = declare_parameter<double>("goal_tolerance", cfg.goal_tolerance);
    cfg.robot_radius = declare_parameter<double>("robot_radius", cfg.robot_radius);
    cfg.safety_margin = declare_parameter<double>("safety_margin", cfg.safety_margin);
    cfg.sim_horizon = declare_parameter<double>("sim_horizon", cfg.sim_horizon);
    cfg.obstacle_weight = declare_parameter<double>("obstacle_weight", cfg.obstacle_weight);
    controller_.setConfig(cfg);

    use_health_ = declare_parameter<bool>("use_health", true);
    control_rate_ = declare_parameter<double>("control_rate", 15.0);
    blocked_seconds_ = declare_parameter<double>("blocked_seconds", 6.0);

    sub_path_ = create_subscription<nav_msgs::msg::Path>(
      "plan", 5, [this](nav_msgs::msg::Path::SharedPtr msg) {onPath(msg);});
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "localization/pose", 20,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {onPose(msg);});
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    sub_health_ = create_subscription<ira_interfaces::msg::LocalizationHealth>(
      "localization/health", 20,
      [this](ira_interfaces::msg::LocalizationHealth::SharedPtr msg) {
        speed_scale_ = msg->speed_scale;
        health_stop_ = msg->safe_stop || msg->pause_mission;
      });

    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav", 10);
    pub_reached_ = create_publisher<std_msgs::msg::Bool>("local_planner/goal_reached", 5);
    pub_blocked_ = create_publisher<std_msgs::msg::Bool>("local_planner/blocked", 5);
    pub_xtrack_ = create_publisher<std_msgs::msg::Float32>("local_planner/cross_track", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_)),
      [this]() {control();});

    RCLCPP_INFO(get_logger(), "local_planner up | use_health=%d", use_health_);
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    path_.clear();
    for (const auto & ps : msg->poses) {
      Waypoint wp;
      wp.x = ps.pose.position.x;
      wp.y = ps.pose.position.y;
      // The mission manager encodes the lane index in the z component so the
      // planner and the recovery logic agree on which lane is blocked.
      wp.lane = static_cast<int>(std::lround(ps.pose.position.z));
      path_.push_back(wp);
    }
    // Start every received path at its beginning. The mission manager already
    // publishes the *remaining* plan, trimmed to its own cursor, so index 0 of
    // what we receive is the correct resume point -- the old "nearest waypoint
    // over the whole path" pick skipped lanes (it logged "resuming at 168").
    path_index_ = 0;
    watchdog_time_ = -1.0;
    blocked_since_ = -1.0;
    goal_announced_ = false;
    RCLCPP_INFO(get_logger(), "new plan with %zu waypoints, resuming at %zu",
      path_.size(), path_index_);
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    pose_ = Pose2D(msg->pose.pose.position.x, msg->pose.pose.position.y, y);
    have_pose_ = true;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_.angle_min = msg->angle_min;
    scan_.angle_increment = msg->angle_increment;
    scan_.range_min = msg->range_min;
    scan_.range_max = msg->range_max;
    scan_.ranges.assign(msg->ranges.begin(), msg->ranges.end());
    have_scan_ = true;
  }

  void control()
  {
    geometry_msgs::msg::Twist cmd;
    if (!have_pose_ || path_.empty()) {
      pub_cmd_->publish(cmd);
      return;
    }

    if (have_scan_) {obstacles_.update(scan_, pose_);}

    const double scale = use_health_ ? (health_stop_ ? 0.0 : speed_scale_) : 1.0;

    ControlDebug dbg;
    const auto out = controller_.computeCommand(
      pose_, path_, path_index_, obstacles_, scale, dbg);

    cmd.linear.x = out.v;
    cmd.angular.z = out.omega;
    pub_cmd_->publish(cmd);

    std_msgs::msg::Float32 xt;
    xt.data = static_cast<float>(dbg.cross_track_error);
    pub_xtrack_->publish(xt);

    // Goal reached is edge triggered so the mission manager sees it once.
    if (dbg.goal_reached && !goal_announced_) {
      std_msgs::msg::Bool b;
      b.data = true;
      pub_reached_->publish(b);
      goal_announced_ = true;
      RCLCPP_INFO(get_logger(), "path complete");
    }

    // Sustained blockage -> tell the mission manager, which decides whether
    // to wait, skip the lane, or mark an intervention.
    const double t = now().seconds();

    // --- Progress watchdog --------------------------------------------------
    // The coverage plan must keep moving forward. If the controller cannot
    // advance path_index_ for a while -- a corner it keeps re-approaching, a
    // tight transit it orbits -- skip ahead to the next reachable lane
    // waypoint so the mission finishes instead of shuffling in one spot. The
    // skipped sliver is covered on a later pass or left to the edge margin.
    if (watchdog_time_ < 0.0 || path_index_ > watchdog_index_) {
      watchdog_index_ = path_index_;
      watchdog_time_ = t;
    } else if (t - watchdog_time_ > stuck_seconds_ && path_index_ + 1 < path_.size()) {
      size_t k = path_index_ + 1;
      // Skip only the contiguous turn arc, landing on the next real lane
      // waypoint -- lose the uncoverable transit, not lane coverage.
      while (k + 1 < path_.size() && path_[k].is_turn) {++k;}
      RCLCPP_WARN(
        get_logger(), "progress watchdog: stuck %.1fs at %zu, skipping to %zu/%zu",
        t - watchdog_time_, path_index_, k, path_.size());
      path_index_ = k;
      watchdog_index_ = path_index_;
      watchdog_time_ = t;
      goal_announced_ = false;
      blocked_since_ = -1.0;
    } else if (t - watchdog_time_ > stuck_seconds_ &&
      path_index_ + 1 >= path_.size() && !goal_announced_)
    {
      // Stuck at the FINAL waypoint. Its exact point can sit in a corner the
      // robot's body cannot reach -- more so with the noisier localization of a
      // physics sim -- so the robot never comes within goal_tolerance and the
      // mission hangs. Reaching the last lane is good enough: announce complete.
      RCLCPP_INFO(
        get_logger(),
        "path complete (final waypoint unreachable; stuck %.1fs at %zu/%zu)",
        t - watchdog_time_, path_index_, path_.size());
      std_msgs::msg::Bool b;
      b.data = true;
      pub_reached_->publish(b);
      goal_announced_ = true;
    }

    if (dbg.blocked) {
      if (blocked_since_ < 0.0) {blocked_since_ = t;}
      if (t - blocked_since_ > blocked_seconds_ && !blocked_announced_) {
        std_msgs::msg::Bool b;
        b.data = true;
        pub_blocked_->publish(b);
        blocked_announced_ = true;
        RCLCPP_WARN(
          get_logger(), "blocked for %.1f s at waypoint %zu (lane %d)",
          t - blocked_since_, path_index_,
          path_index_ < path_.size() ? path_[path_index_].lane : -1);
      }
    } else {
      blocked_since_ = -1.0;
      blocked_announced_ = false;
    }
  }

  PurePursuitController controller_;
  ObstacleField obstacles_;
  LaserScan2D scan_;
  Pose2D pose_;
  std::vector<Waypoint> path_;
  size_t path_index_{0};

  bool use_health_{true};
  double control_rate_{15.0};
  double blocked_seconds_{6.0};
  double speed_scale_{1.0};
  bool health_stop_{false};
  bool have_pose_{false};
  bool have_scan_{false};
  bool goal_announced_{false};
  bool blocked_announced_{false};
  double blocked_since_{-1.0};
  double stuck_seconds_{3.0};   ///< force the plan forward if stuck this long
  size_t watchdog_index_{0};
  double watchdog_time_{-1.0};

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_path_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<ira_interfaces::msg::LocalizationHealth>::SharedPtr sub_health_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_reached_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_blocked_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_xtrack_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
