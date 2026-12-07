// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Thin ROS wrapper around ira_core::LocalizationHealthSupervisor.
// Kept as its own node so the supervisor can be run against recorded rosbags
// without the rest of the stack -- which is how the benchmark sweeps its
// weights offline.

#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "ira_core/localization_health.hpp"
#include "ira_interfaces/msg/localization_health.hpp"
#include "ira_interfaces/msg/localization_signals.hpp"

using ira_core::HealthConfig;
using ira_core::HealthState;
using ira_core::LocalizationHealthSupervisor;
using ira_core::LocalizationSignals;

class LocalizationHealthNode : public rclcpp::Node
{
public:
  LocalizationHealthNode()
  : Node("localization_health")
  {
    HealthConfig cfg;
    cfg.w_lidar = declare_parameter<double>("weight_lidar", cfg.w_lidar);
    cfg.w_imu = declare_parameter<double>("weight_imu", cfg.w_imu);
    cfg.w_gnss = declare_parameter<double>("weight_gnss", cfg.w_gnss);
    cfg.w_slip = declare_parameter<double>("weight_slip", cfg.w_slip);
    cfg.w_cov = declare_parameter<double>("weight_covariance", cfg.w_cov);
    cfg.w_map = declare_parameter<double>("weight_map", cfg.w_map);
    cfg.lidar_good_score = declare_parameter<double>("lidar_good_score", cfg.lidar_good_score);
    cfg.cov_trace_limit = declare_parameter<double>("cov_trace_limit", cfg.cov_trace_limit);
    cfg.gnss_cov_limit = declare_parameter<double>("gnss_cov_limit", cfg.gnss_cov_limit);
    cfg.stale_correction_limit =
      declare_parameter<double>("stale_correction_limit", cfg.stale_correction_limit);
    cfg.th_excellent = declare_parameter<double>("threshold_excellent", cfg.th_excellent);
    cfg.th_healthy = declare_parameter<double>("threshold_healthy", cfg.th_healthy);
    cfg.th_degraded = declare_parameter<double>("threshold_degraded", cfg.th_degraded);
    cfg.th_critical = declare_parameter<double>("threshold_critical", cfg.th_critical);
    cfg.filter_tau = declare_parameter<double>("filter_tau", cfg.filter_tau);
    cfg.hysteresis = declare_parameter<double>("hysteresis", cfg.hysteresis);
    log_transitions_ = declare_parameter<bool>("log_transitions", true);
    supervisor_.setConfig(cfg);

    sub_ = create_subscription<ira_interfaces::msg::LocalizationSignals>(
      "localization/signals", 20,
      [this](ira_interfaces::msg::LocalizationSignals::SharedPtr msg) {onSignals(msg);});
    pub_ = create_publisher<ira_interfaces::msg::LocalizationHealth>(
      "localization/health", 20);

    RCLCPP_INFO(get_logger(), "reliability-aware localization supervisor up");
  }

private:
  void onSignals(const ira_interfaces::msg::LocalizationSignals::SharedPtr msg)
  {
    const rclcpp::Time t(msg->header.stamp);
    double dt = have_last_ ? (t - last_).seconds() : 0.1;
    if (dt <= 0.0 || dt > 2.0) {dt = 0.1;}
    last_ = t;
    have_last_ = true;

    LocalizationSignals sig;
    sig.lidar_match_score = msg->lidar_match_score;
    sig.lidar_valid_ratio = msg->lidar_valid_ratio;
    sig.imu_innovation = msg->imu_innovation;
    sig.gnss_covariance = msg->gnss_covariance;
    sig.gnss_expected = msg->gnss_expected;
    sig.gnss_available = msg->gnss_available;
    sig.wheel_slip = msg->wheel_slip;
    sig.pose_covariance_trace = msg->pose_covariance_trace;
    sig.map_consistency = msg->map_consistency;
    sig.loop_closure_quality = msg->loop_closure_quality;
    sig.seconds_since_correction = msg->seconds_since_correction;

    const auto rep = supervisor_.update(sig, dt);

    ira_interfaces::msg::LocalizationHealth out;
    out.header = msg->header;
    out.score = static_cast<float>(rep.score);
    out.state = static_cast<uint8_t>(rep.state);
    out.state_name = ira_core::healthStateName(rep.state);
    out.reason = rep.reason;
    out.score_lidar = static_cast<float>(rep.s_lidar);
    out.score_imu = static_cast<float>(rep.s_imu);
    out.score_gnss = static_cast<float>(rep.s_gnss);
    out.score_slip = static_cast<float>(rep.s_slip);
    out.score_covariance = static_cast<float>(rep.s_cov);
    out.score_map = static_cast<float>(rep.s_map);
    out.speed_scale = static_cast<float>(rep.action.speed_scale);
    out.pause_mission = rep.action.pause_mission;
    out.trigger_relocalization = rep.action.trigger_relocalization;
    out.safe_stop = rep.action.safe_stop;
    out.request_assistance = rep.action.request_assistance;
    pub_->publish(out);

    if (log_transitions_ && rep.state != previous_state_) {
      RCLCPP_WARN(
        get_logger(), "localization health %s -> %s (score %.2f, %s), speed x%.2f",
        ira_core::healthStateName(previous_state_),
        ira_core::healthStateName(rep.state),
        rep.score, rep.reason.c_str(), rep.action.speed_scale);
      previous_state_ = rep.state;
    }
  }

  LocalizationHealthSupervisor supervisor_;
  HealthState previous_state_{HealthState::EXCELLENT};
  bool log_transitions_{true};
  bool have_last_{false};
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<ira_interfaces::msg::LocalizationSignals>::SharedPtr sub_;
  rclcpp::Publisher<ira_interfaces::msg::LocalizationHealth>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationHealthNode>());
  rclcpp::shutdown();
  return 0;
}
