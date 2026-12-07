// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Last line of defence between the planner and the wheels.
//
// Everything upstream publishes /cmd_vel_nav; only this node publishes
// /cmd_vel. It enforces a hard obstacle stop and honours the LOST state of
// the localization supervisor, independently of whatever the planner thinks.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "ira_interfaces/msg/localization_health.hpp"

class SafetyMonitorNode : public rclcpp::Node
{
public:
  SafetyMonitorNode()
  : Node("safety_monitor")
  {
    stop_distance_ = declare_parameter<double>("stop_distance", 0.40);
    slow_distance_ = declare_parameter<double>("slow_distance", 1.00);
    front_angle_ = declare_parameter<double>("front_half_angle", 0.9);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.6);
    enforce_health_ = declare_parameter<bool>("enforce_health", true);
    max_linear_ = declare_parameter<double>("max_linear", 0.8);

    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_nav", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        cmd_ = *msg;
        last_cmd_ = now();
      });
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    sub_health_ = create_subscription<ira_interfaces::msg::LocalizationHealth>(
      "localization/health", 20,
      [this](ira_interfaces::msg::LocalizationHealth::SharedPtr msg) {
        health_safe_stop_ = msg->safe_stop;
        health_state_ = msg->state;
      });
    sub_estop_ = create_subscription<std_msgs::msg::Bool>(
      "estop", 5,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        estop_ = msg->data;
        RCLCPP_WARN(get_logger(), "E-STOP %s", estop_ ? "ENGAGED" : "released");
      });

    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    pub_reason_ = create_publisher<std_msgs::msg::String>("safety/reason", 5);

    last_cmd_ = now();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() {gate();});

    RCLCPP_INFO(
      get_logger(), "safety_monitor up | stop at %.2f m | enforce_health=%d",
      stop_distance_, enforce_health_);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double nearest = std::numeric_limits<double>::max();
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      if (std::fabs(a) > front_angle_) {continue;}
      const double r = msg->ranges[i];
      if (!std::isfinite(r) || r < msg->range_min) {continue;}
      nearest = std::min(nearest, r);
    }
    nearest_front_ = (nearest == std::numeric_limits<double>::max()) ? 99.0 : nearest;
    have_scan_ = true;
  }

  void gate()
  {
    geometry_msgs::msg::Twist out;
    std::string reason = "clear";
    // The reason string carries the measured distance, which changes every
    // cycle. Logging on a change of `reason` therefore logged at the full
    // 20 Hz. The category is what an operator actually wants to see change.
    std::string category = "clear";

    const bool stale = (now() - last_cmd_).seconds() > cmd_timeout_;

    if (estop_) {
      reason = "estop engaged";
      category = "estop";
    } else if (stale) {
      reason = "command timeout";
      category = "timeout";
    } else if (enforce_health_ && health_safe_stop_) {
      reason = "localization lost - safe stop";
      category = "safe_stop";
    } else if (have_scan_ && nearest_front_ < stop_distance_ && cmd_.linear.x > 0.0) {
      // Forward motion refused, but rotation in place is still allowed so the
      // robot can turn away from whatever is in front of it.
      out.angular.z = clamp(cmd_.angular.z, -1.5, 1.5);
      reason = "obstacle at " + fmt(nearest_front_) + " m - forward blocked";
      category = "blocked";
    } else {
      out = cmd_;
      if (have_scan_ && nearest_front_ < slow_distance_ && out.linear.x > 0.0) {
        const double f = (nearest_front_ - stop_distance_) /
          std::max(1e-3, slow_distance_ - stop_distance_);
        // Floor at 0.35 rather than 0.15: the local planner already slows for
        // its own turn penalty, and the two multiply. A floor low enough to
        // make the robot crawl means it never clears the obstacle it is
        // slowing for, which is a deadlock rather than caution.
        out.linear.x *= clamp(f, 0.35, 1.0);
        reason = "slowing for obstacle at " + fmt(nearest_front_) + " m";
        category = "slowing";
      }
      out.linear.x = clamp(out.linear.x, -max_linear_, max_linear_);
    }

    pub_cmd_->publish(out);

    // Always publish the detailed reason; log only when the category changes.
    if (reason != last_reason_) {
      std_msgs::msg::String s;
      s.data = reason;
      pub_reason_->publish(s);
      last_reason_ = reason;
    }
    if (category != last_category_) {
      if (category == "clear") {
        RCLCPP_INFO(get_logger(), "safety: clear");
      } else {
        RCLCPP_INFO(get_logger(), "safety: %s", reason.c_str());
      }
      last_category_ = category;
    }
  }

  static double clamp(double v, double lo, double hi)
  {
    return std::max(lo, std::min(hi, v));
  }

  static std::string fmt(double v)
  {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
  }

  double stop_distance_{0.40};
  double slow_distance_{1.00};
  double front_angle_{0.9};
  double cmd_timeout_{0.6};
  double max_linear_{0.8};
  bool enforce_health_{true};
  bool estop_{false};
  bool health_safe_stop_{false};
  uint8_t health_state_{0};
  bool have_scan_{false};
  double nearest_front_{99.0};
  std::string last_reason_;
  std::string last_category_;
  geometry_msgs::msg::Twist cmd_;
  rclcpp::Time last_cmd_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<ira_interfaces::msg::LocalizationHealth>::SharedPtr sub_health_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_estop_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_reason_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
