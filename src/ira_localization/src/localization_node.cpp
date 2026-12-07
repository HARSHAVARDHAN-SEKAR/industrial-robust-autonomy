// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Multi-sensor localization: EKF over (x, y, theta) fusing wheel odometry and
// gyro for prediction, with corrections from likelihood-field scan matching
// and (outdoors) GNSS. Publishes the map->odom transform and, critically, the
// raw quality signals the health supervisor consumes.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"
#include "ira_interfaces/msg/localization_signals.hpp"
#include "ira_interfaces/srv/relocalize.hpp"

using ira_core::angleDiff;
using ira_core::GridMap;
using ira_core::LaserScan2D;
using ira_core::LikelihoodField;
using ira_core::normalizeAngle;
using ira_core::Pose2D;
using ira_core::PoseEkf;
using ira_core::SlipDetector;

namespace
{

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  double r, p, y;
  tf2::Matrix3x3(tq).getRPY(r, p, y);
  return y;
}

geometry_msgs::msg::Quaternion yawToQuat(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  geometry_msgs::msg::Quaternion out;
  out.x = q.x();
  out.y = q.y();
  out.z = q.z();
  out.w = q.w();
  return out;
}

}  // namespace

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : Node("localization")
  {
    profile_ = declare_parameter<std::string>("profile", "cleaning");
    update_rate_ = declare_parameter<double>("update_rate", 10.0);
    use_scan_matching_ = declare_parameter<bool>("use_scan_matching", true);
    use_gnss_ = declare_parameter<bool>("use_gnss", profile_ == "agriculture");
    use_slip_adaptation_ = declare_parameter<bool>("use_slip_adaptation", true);
    auto_relocalize_ = declare_parameter<bool>("auto_relocalize", true);
    scan_match_accept_ = declare_parameter<double>("scan_match_accept", 0.25);
    scan_sigma_xy_ = declare_parameter<double>("scan_sigma_xy", 0.05);
    scan_sigma_theta_ = declare_parameter<double>("scan_sigma_theta", 0.03);
    gnss_max_covariance_ = declare_parameter<double>("gnss_max_covariance", 2.0);
    search_xy_ = declare_parameter<double>("search_window_xy", 0.30);
    search_theta_ = declare_parameter<double>("search_window_theta", 0.18);
    init_x_ = declare_parameter<double>("initial_x", 2.0);
    init_y_ = declare_parameter<double>("initial_y", 2.0);
    init_theta_ = declare_parameter<double>("initial_theta", 0.0);
    lost_score_ = declare_parameter<double>("lost_match_score", 0.12);
    lost_cycles_ = declare_parameter<int>("lost_cycles_before_reloc", 25);

    ekf_.reset(Pose2D(init_x_, init_y_, init_theta_));

    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onMap(msg);});

    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 20,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(msg);});

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::SharedPtr msg) {onImu(msg);});

    sub_gnss_ = create_subscription<nav_msgs::msg::Odometry>(
      "gnss/odom", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {onGnss(msg);});

    // The pose-graph back end reports a real loop-closure quality. When
    // ira_slam is not running this stays unset and the scan-match
    // approximation below is used instead.
    sub_loop_quality_ = create_subscription<std_msgs::msg::Float32>(
      "slam/loop_quality", 10,
      [this](std_msgs::msg::Float32::SharedPtr msg) {
        loop_quality_ = msg->data;
        last_loop_quality_time_ = now();
        have_loop_quality_ = true;
      });

    sub_consistency_ = create_subscription<std_msgs::msg::Float32>(
      "map_consistency", 10,
      [this](std_msgs::msg::Float32::SharedPtr msg) {map_consistency_ = msg->data;});

    pub_pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "localization/pose", 20);
    pub_signals_ = create_publisher<ira_interfaces::msg::LocalizationSignals>(
      "localization/signals", 20);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    srv_reloc_ = create_service<ira_interfaces::srv::Relocalize>(
      "localization/relocalize",
      [this](
        const std::shared_ptr<ira_interfaces::srv::Relocalize::Request> req,
        std::shared_ptr<ira_interfaces::srv::Relocalize::Response> res) {
        handleRelocalize(req, res);
      });

    last_update_ = now();
    last_correction_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, update_rate_)),
      [this]() {update();});

    RCLCPP_INFO(
      get_logger(),
      "localization up | profile=%s | scan_matching=%d gnss=%d slip_adaptation=%d "
      "auto_relocalize=%d",
      profile_.c_str(), use_scan_matching_, use_gnss_, use_slip_adaptation_,
      auto_relocalize_);
  }

private:
  // ------------------------------------------------------------ callbacks --
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->info.width == 0 || msg->info.height == 0) {return;}
    map_ = GridMap(
      static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y);
    auto & data = map_.mutableData();
    for (size_t i = 0; i < data.size() && i < msg->data.size(); ++i) {
      data[i] = msg->data[i];
    }
    field_.build(map_, 0.20);
    have_map_ = true;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_.angle_min = msg->angle_min;
    scan_.angle_increment = msg->angle_increment;
    scan_.range_min = msg->range_min;
    scan_.range_max = msg->range_max;
    scan_.ranges.assign(msg->ranges.begin(), msg->ranges.end());
    have_scan_ = true;
    last_scan_time_ = msg->header.stamp;

    size_t valid = 0;
    for (size_t i = 0; i < scan_.size(); ++i) {
      if (scan_.valid(i)) {++valid;}
    }
    lidar_valid_ratio_ = scan_.size() > 0 ?
      static_cast<double>(valid) / static_cast<double>(scan_.size()) : 0.0;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const Pose2D p(
      msg->pose.pose.position.x, msg->pose.pose.position.y,
      yawFromQuat(msg->pose.pose.orientation));
    if (have_odom_) {
      // Body-frame increment between the two odometry samples.
      const double dx = p.x - last_odom_.x;
      const double dy = p.y - last_odom_.y;
      const double dtheta = angleDiff(p.theta, last_odom_.theta);
      const double c = std::cos(last_odom_.theta), s = std::sin(last_odom_.theta);
      pending_dx_ += c * dx + s * dy;
      pending_dy_ += -s * dx + c * dy;
      pending_dtheta_ += dtheta;
    }
    last_odom_ = p;
    odom_v_ = msg->twist.twist.linear.x;
    odom_w_ = msg->twist.twist.angular.z;
    have_odom_ = true;
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    gyro_z_ = msg->angular_velocity.z;
    imu_yaw_ = yawFromQuat(msg->orientation);
    have_imu_ = true;
  }

  void onGnss(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    gnss_x_ = msg->pose.pose.position.x;
    gnss_y_ = msg->pose.pose.position.y;
    gnss_cov_ = std::max(msg->pose.covariance[0], 1e-6);
    last_gnss_time_ = now();
    have_gnss_ = true;
  }

  // --------------------------------------------------------------- update --
  void update()
  {
    const rclcpp::Time t = now();
    double dt = (t - last_update_).seconds();
    if (dt <= 0.0 || dt > 1.0) {dt = 1.0 / update_rate_;}
    last_update_ = t;

    if (!have_odom_) {return;}

    // --- slip detection -----------------------------------------------------
    if (have_imu_) {
      slip_.update(odom_w_, gyro_z_, odom_v_, dt);
    }
    const double inflation = use_slip_adaptation_ ? slip_.covarianceInflation() : 1.0;

    // --- prediction ---------------------------------------------------------
    // Consume the accumulated odometry increment as a body-frame motion.
    const double ds = std::hypot(pending_dx_, pending_dy_);
    const double sign = (pending_dx_ >= 0.0) ? 1.0 : -1.0;
    const double v = (dt > 1e-6) ? sign * ds / dt : 0.0;
    const double w = (dt > 1e-6) ? pending_dtheta_ / dt : 0.0;
    ekf_.predict(v, w, dt, inflation);
    pending_dx_ = pending_dy_ = pending_dtheta_ = 0.0;

    // --- corrections --------------------------------------------------------
    double match_score = 0.0;
    bool corrected = false;

    if (use_scan_matching_ && have_map_ && have_scan_ && lidar_valid_ratio_ > 0.05) {
      const auto res = ira_core::matchScan(
        scan_, ekf_.pose(), field_, search_xy_, search_theta_);
      match_score = res.score;
      if (res.score >= scan_match_accept_) {
        // Trust the match in proportion to its score.
        const double q = std::max(0.2, std::min(1.0, res.score / 0.6));
        ekf_.updatePose(res.pose, scan_sigma_xy_ / q, scan_sigma_theta_ / q);
        corrected = true;
        lost_counter_ = 0;
      } else if (res.score < lost_score_) {
        ++lost_counter_;
      }
    } else if (use_scan_matching_) {
      ++lost_counter_;
    }

    const bool gnss_fresh = have_gnss_ &&
      (t - last_gnss_time_).seconds() < 1.0;
    if (use_gnss_ && gnss_fresh && gnss_cov_ < gnss_max_covariance_) {
      // Re-integrating GNSS after an outage happens gradually: the reported
      // covariance is inflated for the first few seconds back so a bad first
      // fix cannot yank the estimate.
      const double since_return = (t - gnss_returned_at_).seconds();
      const double reintegration = (since_return < 3.0) ?
        (3.0 - since_return) : 0.0;
      const double sigma = std::sqrt(gnss_cov_) * (1.0 + reintegration);
      ekf_.updatePosition(gnss_x_, gnss_y_, sigma);
      corrected = true;
    }
    if (use_gnss_) {
      if (gnss_fresh && !gnss_was_available_) {gnss_returned_at_ = t;}
      gnss_was_available_ = gnss_fresh;
    }

    if (have_imu_) {
      imu_innovation_ = ekf_.updateHeading(imu_yaw_, 0.15);
    }

    if (corrected) {last_correction_ = t;}

    // --- automatic recovery --------------------------------------------------
    if (auto_relocalize_ && lost_counter_ > lost_cycles_ && have_map_ && have_scan_ &&
      lidar_valid_ratio_ > 0.3)
    {
      RCLCPP_WARN(
        get_logger(),
        "localization lost for %d cycles (match=%.3f) -- running global relocalization",
        lost_counter_, match_score);
      runGlobalRelocalization();
      lost_counter_ = 0;
    }

    publish(t, match_score);
  }

  void runGlobalRelocalization()
  {
    if (!have_map_ || !have_scan_) {return;}
    const auto res = ira_core::globalRelocalize(scan_, map_, field_, 0.5, 32);
    if (res.score > 0.30) {
      ekf_.reset(res.pose, 0.15, 0.08);
      ++relocalization_count_;
      last_correction_ = now();
      RCLCPP_INFO(
        get_logger(), "relocalized to (%.2f, %.2f, %.2f rad) score=%.3f",
        res.pose.x, res.pose.y, res.pose.theta, res.score);
    } else {
      RCLCPP_ERROR(
        get_logger(), "global relocalization failed (best score %.3f)", res.score);
    }
  }

  void handleRelocalize(
    const std::shared_ptr<ira_interfaces::srv::Relocalize::Request> req,
    std::shared_ptr<ira_interfaces::srv::Relocalize::Response> res)
  {
    if (!have_map_ || !have_scan_) {
      res->success = false;
      res->message = "no map or no scan yet";
      return;
    }
    ira_core::ScanMatchResult r;
    if (req->global_search) {
      r = ira_core::globalRelocalize(scan_, map_, field_, 0.5, 32);
    } else {
      r = ira_core::matchScan(scan_, ekf_.pose(), field_, 1.0, 0.6);
    }
    res->score = r.score;
    res->pose.x = r.pose.x;
    res->pose.y = r.pose.y;
    res->pose.theta = r.pose.theta;
    if (r.score > 0.30) {
      ekf_.reset(r.pose, 0.15, 0.08);
      ++relocalization_count_;
      lost_counter_ = 0;
      last_correction_ = now();
      res->success = true;
      res->message = "relocalized";
    } else {
      res->success = false;
      res->message = "relocalization score too low";
    }
    RCLCPP_INFO(get_logger(), "relocalize service: %s", res->message.c_str());
  }

  void publish(const rclcpp::Time & t, double match_score)
  {
    const Pose2D p = ekf_.pose();
    const auto & P = ekf_.covariance();

    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = t;
    pose_msg.header.frame_id = "map";
    pose_msg.pose.pose.position.x = p.x;
    pose_msg.pose.pose.position.y = p.y;
    pose_msg.pose.pose.orientation = yawToQuat(p.theta);
    pose_msg.pose.covariance[0] = P(0, 0);
    pose_msg.pose.covariance[1] = P(0, 1);
    pose_msg.pose.covariance[6] = P(1, 0);
    pose_msg.pose.covariance[7] = P(1, 1);
    pose_msg.pose.covariance[35] = P(2, 2);
    pub_pose_->publish(pose_msg);

    // map -> odom = (map -> base) * (odom -> base)^-1
    const double c = std::cos(p.theta - last_odom_.theta);
    const double s = std::sin(p.theta - last_odom_.theta);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.transform.translation.x = p.x - (c * last_odom_.x - s * last_odom_.y);
    tf.transform.translation.y = p.y - (s * last_odom_.x + c * last_odom_.y);
    tf.transform.rotation = yawToQuat(normalizeAngle(p.theta - last_odom_.theta));
    tf_broadcaster_->sendTransform(tf);

    ira_interfaces::msg::LocalizationSignals sig;
    sig.header.stamp = t;
    sig.header.frame_id = "map";
    sig.lidar_match_score = static_cast<float>(match_score);
    sig.lidar_valid_ratio = static_cast<float>(lidar_valid_ratio_);
    sig.imu_innovation = static_cast<float>(imu_innovation_);
    sig.gnss_covariance = static_cast<float>(use_gnss_ ? gnss_cov_ : 0.0);
    sig.gnss_expected = use_gnss_;
    sig.gnss_available = use_gnss_ && have_gnss_ &&
      (t - last_gnss_time_).seconds() < 1.0;
    sig.wheel_slip = static_cast<float>(slip_.slip());
    sig.pose_covariance_trace = static_cast<float>(ekf_.covarianceTrace());
    sig.map_consistency = static_cast<float>(map_consistency_);
    // A real loop closure is far better evidence than a single scan match,
    // so use it when the pose graph is running and its report is fresh.
    const bool loop_fresh = have_loop_quality_ &&
      (t - last_loop_quality_time_).seconds() < 5.0;
    sig.loop_closure_quality = loop_fresh
      ? static_cast<float>(loop_quality_)
      : static_cast<float>(std::min(1.0, match_score / 0.5));
    sig.seconds_since_correction = static_cast<float>((t - last_correction_).seconds());
    pub_signals_->publish(sig);
  }

  // -------------------------------------------------------------- members --
  std::string profile_;
  double update_rate_{10.0};
  bool use_scan_matching_{true};
  bool use_gnss_{false};
  bool use_slip_adaptation_{true};
  bool auto_relocalize_{true};
  double scan_match_accept_{0.25};
  double scan_sigma_xy_{0.05};
  double scan_sigma_theta_{0.03};
  double gnss_max_covariance_{2.0};
  double search_xy_{0.30};
  double search_theta_{0.18};
  double init_x_{2.0}, init_y_{2.0}, init_theta_{0.0};
  double lost_score_{0.12};
  int lost_cycles_{25};

  GridMap map_;
  LikelihoodField field_;
  LaserScan2D scan_;
  PoseEkf ekf_;
  SlipDetector slip_;

  bool have_map_{false};
  bool have_scan_{false};
  bool have_odom_{false};
  bool have_imu_{false};
  bool have_gnss_{false};
  bool gnss_was_available_{false};

  Pose2D last_odom_;
  double pending_dx_{0.0}, pending_dy_{0.0}, pending_dtheta_{0.0};
  double odom_v_{0.0}, odom_w_{0.0};
  double gyro_z_{0.0}, imu_yaw_{0.0};
  double gnss_x_{0.0}, gnss_y_{0.0}, gnss_cov_{0.0};
  double lidar_valid_ratio_{0.0};
  double imu_innovation_{0.0};
  double map_consistency_{1.0};
  double loop_quality_{0.0};
  bool have_loop_quality_{false};
  rclcpp::Time last_loop_quality_time_{0, 0, RCL_ROS_TIME};
  int lost_counter_{0};
  int relocalization_count_{0};

  rclcpp::Time last_update_;
  rclcpp::Time last_correction_;
  rclcpp::Time last_gnss_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gnss_returned_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_gnss_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_consistency_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_loop_quality_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<ira_interfaces::msg::LocalizationSignals>::SharedPtr pub_signals_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Service<ira_interfaces::srv::Relocalize>::SharedPtr srv_reloc_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
