// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Lightweight headless simulator for the two robot profiles.
//
// Why not Gazebo/CARLA here: this node exists so the *whole* stack -- mapping,
// localization, health supervision, coverage, mission recovery -- can be run,
// benchmarked and CI-tested inside a single container with no GPU and no
// external simulator install. The ROS graph it presents (/scan, /imu, /odom,
// /gnss/odom, /cmd_vel, TF) is exactly the graph Gazebo or CARLA would present,
// which is why the autonomy packages are simulator independent. See
// docs/simulators.md for the Gazebo and CARLA bridges.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "ira_core/grid_map.hpp"
#include "ira_interfaces/srv/inject_fault.hpp"

using namespace std::chrono_literals;
using ira_core::CELL_FREE;
using ira_core::CELL_OCCUPIED;
using ira_core::GridMap;
using ira_core::normalizeAngle;
using ira_core::Pose2D;

namespace
{

struct Actor
{
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.25};
  bool is_vehicle{false};
  bool active{true};
};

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

class WorldSimNode : public rclcpp::Node
{
public:
  WorldSimNode()
  : Node("world_sim"), rng_(42)
  {
    profile_ = declare_parameter<std::string>("profile", "cleaning");
    resolution_ = declare_parameter<double>("resolution", 0.05);
    world_width_ = declare_parameter<double>("world_width", 24.0);
    world_height_ = declare_parameter<double>("world_height", 16.0);
    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    scan_beams_ = declare_parameter<int>("scan_beams", 360);
    scan_range_max_ = declare_parameter<double>("scan_range_max", 12.0);
    scan_noise_ = declare_parameter<double>("scan_noise", 0.015);
    odom_noise_lin_ = declare_parameter<double>("odom_noise_linear", 0.02);
    odom_noise_ang_ = declare_parameter<double>("odom_noise_angular", 0.02);
    imu_noise_ = declare_parameter<double>("imu_noise", 0.004);
    gnss_noise_ = declare_parameter<double>("gnss_noise", 0.03);
    n_people_ = declare_parameter<int>("num_people", 4);
    // A launch-time override so the number of wandering people can be set from
    // the command line without editing the profile YAML -- num_people:=0 for a
    // clean coverage run, num_people:=6 to stress the dynamic-obstacle and
    // recovery behaviour. A negative value means "keep the profile default".
    const int people_override = declare_parameter<int>("num_people_override", -1);
    if (people_override >= 0) {n_people_ = people_override;}
    start_x_ = declare_parameter<double>("start_x", 2.0);
    start_y_ = declare_parameter<double>("start_y", 2.0);
    start_theta_ = declare_parameter<double>("start_theta", 0.0);
    dock_x_ = declare_parameter<double>("dock_x", 1.2);
    dock_y_ = declare_parameter<double>("dock_y", 1.2);
    row_spacing_ = declare_parameter<double>("row_spacing", 1.2);
    publish_prior_map_ = declare_parameter<bool>("publish_prior_map", true);
    prior_map_drift_ = declare_parameter<double>("prior_map_drift", 0.0);

    buildWorld();

    truth_ = Pose2D(start_x_, start_y_, start_theta_);
    odom_ = truth_;

    // --- publishers --------------------------------------------------------
    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_prior_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map_prior", latched);
    pub_truth_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("sim/truth_map", latched);
    pub_scan_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS());
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    pub_gnss_ = create_publisher<sensor_msgs::msg::NavSatFix>("gnss/fix", 10);
    pub_gnss_odom_ = create_publisher<nav_msgs::msg::Odometry>("gnss/odom", 10);
    pub_truth_ = create_publisher<nav_msgs::msg::Odometry>("ground_truth", 20);
    pub_joints_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);
    pub_actors_ = create_publisher<visualization_msgs::msg::MarkerArray>("sim/actors", 5);

    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        cmd_v_ = msg->linear.x;
        cmd_w_ = msg->angular.z;
        last_cmd_time_ = now();
      });

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    srv_fault_ = create_service<ira_interfaces::srv::InjectFault>(
      "sim/inject_fault",
      [this](
        const std::shared_ptr<ira_interfaces::srv::InjectFault::Request> req,
        std::shared_ptr<ira_interfaces::srv::InjectFault::Response> res) {
        handleFault(req, res);
      });

    publishMaps();
    last_time_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_)),
      [this]() {step();});

    RCLCPP_INFO(
      get_logger(),
      "world_sim up | profile=%s | world %.1f x %.1f m @ %.3f m/cell | start (%.2f, %.2f)",
      profile_.c_str(), world_width_, world_height_, resolution_, start_x_, start_y_);
  }

private:
  // ---------------------------------------------------------------- world --
  void buildWorld()
  {
    const int w = static_cast<int>(world_width_ / resolution_);
    const int h = static_cast<int>(world_height_ / resolution_);
    truth_map_ = GridMap(w, h, resolution_, 0.0, 0.0);
    for (auto & c : truth_map_.mutableData()) {c = CELL_FREE;}

    // Perimeter walls (0.2 m thick).
    fillBox(truth_map_, 0.0, 0.0, world_width_, 0.2);
    fillBox(truth_map_, 0.0, world_height_ - 0.2, world_width_, 0.2);
    fillBox(truth_map_, 0.0, 0.0, 0.2, world_height_);
    fillBox(truth_map_, world_width_ - 0.2, 0.0, 0.2, world_height_);

    if (profile_ == "agriculture") {
      buildField();
    } else {
      buildWarehouse();
    }

    // The a-priori map handed to the robot. Optionally *wrong* on purpose:
    // prior_map_drift removes a fraction of the movable furniture so the
    // lifelong mapping layer has something real to discover.
    prior_map_ = truth_map_;
    if (prior_map_drift_ > 0.0) {
      std::uniform_real_distribution<double> u(0.0, 1.0);
      for (const auto & box : movable_boxes_) {
        if (u(rng_) < prior_map_drift_) {
          fillBox(prior_map_, box[0], box[1], box[2], box[3], CELL_FREE);
        }
      }
    }
  }

  void buildWarehouse()
  {
    // An open service floor -- the kind of space a cleaning AMR actually works
    // (a mall concourse, an airport hall, a hospital floor): mostly open, with
    // a scatter of freestanding islands and pillars and wide aisles between
    // them. This is deliberately NOT a dense shelving maze. Full-height shelves
    // chop every coverage lane into pieces on opposite sides of a shelf, so the
    // robot spends its mission routing the long way around shelf after shelf
    // and covers almost nothing; an open floor sweeps in long boustrophedon
    // lanes the way real coverage works, and the islands still give the local
    // planner and the lifelong map real obstacles to handle.
    const double structural[][4] = {
      {4.0, 3.5, 1.6, 1.1}, {4.5, 10.5, 1.4, 1.2}, {9.0, 6.5, 2.2, 1.3},
      {13.0, 3.0, 1.1, 1.1}, {14.0, 11.0, 1.6, 1.1}, {18.5, 5.0, 1.2, 2.2},
      {19.5, 11.5, 1.1, 1.1}, {7.0, 12.5, 0.4, 0.4}, {11.5, 2.3, 0.4, 0.4},
      {21.0, 8.0, 0.5, 0.5}
    };
    for (const auto & s : structural) {fillBox(truth_map_, s[0], s[1], s[2], s[3]);}
    // Movable furniture: boxes that are NOT in the prior map, so the robot
    // discovers them by LiDAR, the lifelong map learns them, and the local
    // planner routes around them. Placement matters: a box must leave a
    // drivable gap, or it walls off a whole coverage lane and the mission
    // stalls on it. The first two used to sit at {6.0,1.2} and {12.0,1.5},
    // directly across the bottom sweep lane against the south wall with no
    // room below -- the robot blocked on the first one every run, before it
    // had covered 5 % of the floor. They now sit mid-aisle (≈1.4 m clearance
    // each side) so the robot meets them and goes around, which is the
    // behaviour the demo is meant to show.
    movable_boxes_ = {
      {9.0, 5.0, 0.5, 0.5},     // open floor, left of centre
      {16.5, 6.0, 0.5, 0.5},    // open floor, right of centre
      {17.0, 12.5, 0.8, 0.8},   // top open area
      {9.5, 13.0, 1.0, 0.6}     // top open area
    };
    for (const auto & b : movable_boxes_) {fillBox(truth_map_, b[0], b[1], b[2], b[3]);}

    // People wandering the aisles.
    std::uniform_real_distribution<double> ux(2.0, world_width_ - 2.0);
    std::uniform_real_distribution<double> uy(1.0, world_height_ - 1.0);
    std::uniform_real_distribution<double> uv(-0.8, 0.8);
    for (int i = 0; i < n_people_; ++i) {
      Actor a;
      for (int attempt = 0; attempt < 200; ++attempt) {
        a.x = ux(rng_);
        a.y = uy(rng_);
        if (!truth_map_.isOccupied(a.x, a.y)) {break;}
      }
      a.vx = uv(rng_);
      a.vy = uv(rng_);
      a.radius = 0.22;
      actors_.push_back(a);
    }
  }

  void buildField()
  {
    // Crop rows running along +x. Plants are modelled as short occupied
    // segments so the LiDAR sees a broken, realistic row rather than a wall.
    std::uniform_real_distribution<double> jitter(-0.05, 0.05);
    std::uniform_real_distribution<double> gap(0.0, 1.0);
    const double margin = 2.5;
    int row = 0;
    for (double y = margin; y < world_height_ - margin; y += row_spacing_) {
      for (double x = margin; x < world_width_ - margin; x += 0.30) {
        if (gap(rng_) < 0.12) {continue;}   // missing plants
        fillBox(truth_map_, x, y + jitter(rng_), 0.12, 0.12);
      }
      ++row;
    }
    field_rows_ = row;

    // A parked tractor blocking one row -- the mission-recovery scenario.
    tractor_box_ = {world_width_ * 0.55, margin + 6.0 * row_spacing_ - 0.35, 2.2, 0.9};
    fillBox(truth_map_, tractor_box_[0], tractor_box_[1], tractor_box_[2], tractor_box_[3]);
    movable_boxes_.push_back(tractor_box_);

    // A field worker.
    std::uniform_real_distribution<double> uv(-0.5, 0.5);
    for (int i = 0; i < std::max(0, n_people_ / 2); ++i) {
      Actor a;
      a.x = world_width_ * 0.3 + 2.0 * i;
      a.y = margin + 3.0 * row_spacing_;
      a.vx = uv(rng_);
      a.vy = uv(rng_);
      a.radius = 0.25;
      actors_.push_back(a);
    }
  }

  static void fillBox(
    GridMap & map, double x, double y, double w, double h, int8_t value = CELL_OCCUPIED)
  {
    const double res = map.resolution();
    for (double wx = x; wx < x + w; wx += res * 0.5) {
      for (double wy = y; wy < y + h; wy += res * 0.5) {
        int mx = 0, my = 0;
        if (map.worldToMap(wx, wy, mx, my)) {map.set(mx, my, value);}
      }
    }
  }

  void publishMaps()
  {
    if (publish_prior_map_) {pub_prior_map_->publish(toMsg(prior_map_));}
    pub_truth_map_->publish(toMsg(truth_map_));
  }

  nav_msgs::msg::OccupancyGrid toMsg(const GridMap & map)
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.info.resolution = static_cast<float>(map.resolution());
    msg.info.width = static_cast<uint32_t>(map.width());
    msg.info.height = static_cast<uint32_t>(map.height());
    msg.info.origin.position.x = map.originX();
    msg.info.origin.position.y = map.originY();
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(map.data().begin(), map.data().end());
    return msg;
  }

  // ----------------------------------------------------------------- step --
  void step()
  {
    const rclcpp::Time t = now();
    double dt = (t - last_time_).seconds();
    if (dt <= 0.0 || dt > 1.0) {dt = 1.0 / rate_hz_;}
    last_time_ = t;
    sim_time_ += dt;

    // Watchdog: if nothing commands the robot, stop it.
    if ((t - last_cmd_time_).seconds() > 1.0) {
      cmd_v_ = 0.0;
      cmd_w_ = 0.0;
    }

    integrateRobot(dt);
    updateActors(dt);

    publishScan(t);
    publishImu(t, dt);
    publishOdom(t);
    publishGnss(t);
    publishTruth(t);
    publishJoints(t);
    publishActorMarkers(t);

    if (map_dirty_) {
      publishMaps();
      map_dirty_ = false;
    }
  }

  void integrateRobot(double dt)
  {
    std::normal_distribution<double> n01(0.0, 1.0);

    // True motion, with a collision check against the static world.
    double v = cmd_v_;
    double w = cmd_w_;

    // Wheel slip: the wheels turn but the robot does not move as commanded.
    double slip_scale = 1.0;
    if (slip_active_) {
      slip_scale = std::max(0.0, 1.0 - slip_magnitude_);
    }

    const double nx = truth_.x + v * slip_scale * std::cos(truth_.theta) * dt;
    const double ny = truth_.y + v * slip_scale * std::sin(truth_.theta) * dt;
    if (!collides(nx, ny)) {
      truth_.x = nx;
      truth_.y = ny;
    } else {
      collisions_++;
    }
    truth_.theta = normalizeAngle(truth_.theta + w * slip_scale * dt);

    // Wheel odometry sees the *commanded* wheel rotation, i.e. it does NOT
    // see the slip -- that discrepancy is exactly what the slip detector and
    // the health supervisor must catch.
    const double odom_v = v * (1.0 + odom_noise_lin_ * n01(rng_));
    const double odom_w = w * (1.0 + odom_noise_ang_ * n01(rng_));
    odom_.x += odom_v * std::cos(odom_.theta) * dt;
    odom_.y += odom_v * std::sin(odom_.theta) * dt;
    odom_.theta = normalizeAngle(odom_.theta + odom_w * dt);
    odom_v_ = odom_v;
    odom_w_ = odom_w;

    wheel_angle_l_ = normalizeAngle(wheel_angle_l_ + (v - w * 0.25) / 0.10 * dt);
    wheel_angle_r_ = normalizeAngle(wheel_angle_r_ + (v + w * 0.25) / 0.10 * dt);

    distance_travelled_ += std::fabs(v * slip_scale) * dt;
  }

  bool collides(double x, double y) const
  {
    const double r = 0.28;
    for (double a = 0.0; a < 2.0 * M_PI; a += M_PI / 6.0) {
      if (truth_map_.isOccupied(x + r * std::cos(a), y + r * std::sin(a))) {return true;}
    }
    return false;
  }

  void updateActors(double dt)
  {
    std::uniform_real_distribution<double> u(-0.35, 0.35);
    for (auto & a : actors_) {
      if (!a.active) {continue;}
      a.x += a.vx * dt;
      a.y += a.vy * dt;
      // Bounce off the static world and the arena edges.
      if (truth_map_.isOccupied(a.x, a.y) || a.x < 0.5 || a.y < 0.5 ||
        a.x > world_width_ - 0.5 || a.y > world_height_ - 0.5)
      {
        a.x -= a.vx * dt * 2.0;
        a.y -= a.vy * dt * 2.0;
        a.vx = -a.vx + u(rng_) * 0.2;
        a.vy = -a.vy + u(rng_) * 0.2;
      }
      // Occasional direction change so the motion is not perfectly periodic.
      if (std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < 0.01) {
        a.vx += u(rng_);
        a.vy += u(rng_);
        const double sp = std::hypot(a.vx, a.vy);
        if (sp > 1.2) {a.vx *= 1.2 / sp; a.vy *= 1.2 / sp;}
      }
    }
  }

  // -------------------------------------------------------------- sensors --
  void publishScan(const rclcpp::Time & t)
  {
    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp = t;
    msg.header.frame_id = "base_scan";
    msg.angle_min = static_cast<float>(-M_PI);
    msg.angle_max = static_cast<float>(M_PI);
    msg.angle_increment = static_cast<float>(2.0 * M_PI / scan_beams_);
    msg.range_min = 0.12f;
    msg.range_max = static_cast<float>(scan_range_max_);
    msg.scan_time = static_cast<float>(1.0 / rate_hz_);
    msg.time_increment = 0.0f;
    msg.ranges.resize(static_cast<size_t>(scan_beams_));

    if (lidar_dropout_) {
      // A dead LiDAR reports all-infinite, which is what a real driver does
      // when the unit stops returning. The health supervisor must catch this.
      std::fill(
        msg.ranges.begin(), msg.ranges.end(),
        std::numeric_limits<float>::infinity());
      pub_scan_->publish(msg);
      return;
    }

    std::normal_distribution<double> noise(0.0, scan_noise_ * (1.0 + extra_noise_));
    for (int i = 0; i < scan_beams_; ++i) {
      const double a = truth_.theta + msg.angle_min + i * msg.angle_increment;
      double r = truth_map_.castRay(truth_.x, truth_.y, a, scan_range_max_);
      r = std::min(r, rayToActors(truth_.x, truth_.y, a, r));
      r += noise(rng_);
      if (r < msg.range_min) {r = msg.range_min;}
      msg.ranges[static_cast<size_t>(i)] = static_cast<float>(r);
    }
    pub_scan_->publish(msg);
  }

  /// Range at which a ray from (ox,oy) first intersects a dynamic actor.
  double rayToActors(double ox, double oy, double angle, double current) const
  {
    double best = current;
    const double ca = std::cos(angle), sa = std::sin(angle);
    for (const auto & a : actors_) {
      if (!a.active) {continue;}
      const double dx = a.x - ox, dy = a.y - oy;
      const double proj = dx * ca + dy * sa;
      if (proj <= 0.0 || proj > best) {continue;}
      const double perp2 = dx * dx + dy * dy - proj * proj;
      if (perp2 > a.radius * a.radius) {continue;}
      const double half = std::sqrt(std::max(0.0, a.radius * a.radius - perp2));
      best = std::min(best, proj - half);
    }
    return best;
  }

  void publishImu(const rclcpp::Time & t, double dt)
  {
    std::normal_distribution<double> n(0.0, imu_noise_);
    imu_bias_ += imu_drift_rate_ * dt;

    sensor_msgs::msg::Imu msg;
    msg.header.stamp = t;
    msg.header.frame_id = "imu_link";
    // The gyro measures the TRUE body rate, not the commanded one: this is
    // the signal that exposes wheel slip.
    const double true_w = cmd_w_ * (slip_active_ ? std::max(0.0, 1.0 - slip_magnitude_) : 1.0);
    msg.angular_velocity.z = true_w + n(rng_) + imu_bias_;
    msg.linear_acceleration.x = 0.0;
    msg.linear_acceleration.z = 9.81;
    msg.orientation = yawToQuat(normalizeAngle(truth_.theta + imu_bias_ * 5.0 + n(rng_)));
    msg.orientation_covariance[8] = imu_noise_ * imu_noise_;
    msg.angular_velocity_covariance[8] = imu_noise_ * imu_noise_;
    pub_imu_->publish(msg);
  }

  void publishOdom(const rclcpp::Time & t)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = t;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = odom_.x;
    msg.pose.pose.position.y = odom_.y;
    msg.pose.pose.orientation = yawToQuat(odom_.theta);
    msg.twist.twist.linear.x = odom_v_;
    msg.twist.twist.angular.z = odom_w_;
    msg.pose.covariance[0] = 0.02;
    msg.pose.covariance[7] = 0.02;
    msg.pose.covariance[35] = 0.02;
    pub_odom_->publish(msg);

    // odom -> base_link. map -> odom is owned by the localization node.
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = odom_.x;
    tf.transform.translation.y = odom_.y;
    tf.transform.rotation = yawToQuat(odom_.theta);
    tf_broadcaster_->sendTransform(tf);
  }

  void publishGnss(const rclcpp::Time & t)
  {
    if (profile_ != "agriculture") {return;}

    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp = t;
    fix.header.frame_id = "gnss_link";

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = t;
    odom.header.frame_id = "map";
    odom.child_frame_id = "base_link";

    if (gnss_dropout_) {
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
      fix.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      pub_gnss_->publish(fix);
      return;   // no /gnss/odom at all: the estimator must notice the silence
    }

    std::normal_distribution<double> n(0.0, gnss_noise_ * (1.0 + gnss_degradation_));
    const double sigma = gnss_noise_ * (1.0 + gnss_degradation_);
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    fix.latitude = 48.8566 + truth_.y / 111320.0;
    fix.longitude = 2.3522 + truth_.x / (111320.0 * std::cos(48.8566 * M_PI / 180.0));
    fix.altitude = 35.0;
    fix.position_covariance[0] = sigma * sigma;
    fix.position_covariance[4] = sigma * sigma;
    fix.position_covariance[8] = sigma * sigma * 4.0;
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;
    pub_gnss_->publish(fix);

    odom.pose.pose.position.x = truth_.x + n(rng_);
    odom.pose.pose.position.y = truth_.y + n(rng_);
    odom.pose.pose.orientation = yawToQuat(truth_.theta);
    odom.pose.covariance[0] = sigma * sigma;
    odom.pose.covariance[7] = sigma * sigma;
    pub_gnss_odom_->publish(odom);
  }

  void publishTruth(const rclcpp::Time & t)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = t;
    msg.header.frame_id = "map";
    msg.child_frame_id = "base_link_truth";
    msg.pose.pose.position.x = truth_.x;
    msg.pose.pose.position.y = truth_.y;
    msg.pose.pose.orientation = yawToQuat(truth_.theta);
    msg.twist.twist.linear.x = cmd_v_;
    msg.twist.twist.angular.z = cmd_w_;
    // Piggy-back the simulator's own bookkeeping for the benchmark scripts.
    msg.pose.covariance[0] = distance_travelled_;
    msg.pose.covariance[1] = static_cast<double>(collisions_);
    pub_truth_->publish(msg);
  }

  void publishJoints(const rclcpp::Time & t)
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = t;
    js.name = {"left_wheel_joint", "right_wheel_joint"};
    js.position = {wheel_angle_l_, wheel_angle_r_};
    pub_joints_->publish(js);
  }

  void publishActorMarkers(const rclcpp::Time & t)
  {
    visualization_msgs::msg::MarkerArray arr;
    int id = 0;
    for (const auto & a : actors_) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";
      m.header.stamp = t;
      m.ns = "sim_actors";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = a.active ? visualization_msgs::msg::Marker::ADD :
        visualization_msgs::msg::Marker::DELETE;
      m.pose.position.x = a.x;
      m.pose.position.y = a.y;
      m.pose.position.z = 0.85;
      m.pose.orientation.w = 1.0;
      m.scale.x = a.radius * 2.0;
      m.scale.y = a.radius * 2.0;
      m.scale.z = 1.7;
      m.color.r = 0.95f;
      m.color.g = 0.35f;
      m.color.b = 0.1f;
      m.color.a = 0.85f;
      arr.markers.push_back(m);
    }
    pub_actors_->publish(arr);
  }

  // ------------------------------------------------------ fault injection --
  void handleFault(
    const std::shared_ptr<ira_interfaces::srv::InjectFault::Request> req,
    std::shared_ptr<ira_interfaces::srv::InjectFault::Response> res)
  {
    const std::string & f = req->fault;
    res->success = true;

    if (f == "lidar_dropout") {
      lidar_dropout_ = req->enable;
      res->message = req->enable ? "LiDAR returns disabled" : "LiDAR restored";
    } else if (f == "gnss_dropout") {
      gnss_dropout_ = req->enable;
      res->message = req->enable ? "GNSS fix lost" : "GNSS fix restored";
    } else if (f == "gnss_degrade") {
      gnss_degradation_ = req->enable ? std::max(0.0, req->value) : 0.0;
      res->message = "GNSS covariance scaled";
    } else if (f == "imu_drift") {
      imu_drift_rate_ = req->enable ? req->value : 0.0;
      if (!req->enable) {imu_bias_ = 0.0;}
      res->message = "IMU bias drift set";
    } else if (f == "wheel_slip") {
      slip_active_ = req->enable;
      slip_magnitude_ = std::max(0.0, std::min(1.0, req->value > 0.0 ? req->value : 0.6));
      res->message = "Wheel slip set";
    } else if (f == "sensor_noise") {
      extra_noise_ = req->enable ? std::max(0.0, req->value) : 0.0;
      res->message = "Extra sensor noise set";
    } else if (f == "teleport") {
      truth_.x = req->x;
      truth_.y = req->y;
      truth_.theta = req->theta;
      // Odometry is deliberately NOT updated: from the robot's point of view
      // nothing happened. This is the kidnapped-robot problem.
      res->message = "Robot teleported; odometry left untouched";
    } else if (f == "crowd") {
      const int n = static_cast<int>(req->value > 0 ? req->value : 20);
      spawnCrowd(req->enable ? n : 0);
      res->message = req->enable ? "Crowd spawned around robot" : "Crowd cleared";
    } else if (f == "move_furniture") {
      moveFurniture();
      res->message = "Movable furniture relocated";
    } else if (f == "block_lane") {
      blockAhead(req->enable, req->value > 0.0 ? req->value : 3.0);
      res->message = req->enable ? "Obstacle placed ahead of robot" : "Blockage removed";
    } else {
      res->success = false;
      res->message = "unknown fault: " + f;
    }

    RCLCPP_WARN(
      get_logger(), "[fault] %s enable=%d value=%.2f -> %s",
      f.c_str(), static_cast<int>(req->enable), req->value, res->message.c_str());
  }

  void spawnCrowd(int n)
  {
    // Remove any previous crowd (actors beyond the originally configured set).
    while (static_cast<int>(actors_.size()) > base_actor_count()) {actors_.pop_back();}
    std::uniform_real_distribution<double> ang(0.0, 2.0 * M_PI);
    std::uniform_real_distribution<double> rad(1.2, 4.0);
    std::uniform_real_distribution<double> uv(-0.7, 0.7);
    for (int i = 0; i < n; ++i) {
      Actor a;
      const double r = rad(rng_), th = ang(rng_);
      a.x = truth_.x + r * std::cos(th);
      a.y = truth_.y + r * std::sin(th);
      a.vx = uv(rng_);
      a.vy = uv(rng_);
      a.radius = 0.22;
      if (truth_map_.isOccupied(a.x, a.y)) {continue;}
      actors_.push_back(a);
    }
  }

  int base_actor_count() const
  {
    return profile_ == "agriculture" ? std::max(0, n_people_ / 2) : n_people_;
  }

  void moveFurniture()
  {
    std::uniform_real_distribution<double> shift(-2.5, 2.5);
    for (auto & b : movable_boxes_) {
      fillBox(truth_map_, b[0], b[1], b[2], b[3], CELL_FREE);
      const double nx = std::max(1.0, std::min(world_width_ - 2.0, b[0] + shift(rng_)));
      const double ny = std::max(1.0, std::min(world_height_ - 2.0, b[1] + shift(rng_)));
      b[0] = nx;
      b[1] = ny;
      fillBox(truth_map_, b[0], b[1], b[2], b[3]);
    }
    map_dirty_ = true;
  }

  void blockAhead(bool enable, double distance)
  {
    const double bx = truth_.x + distance * std::cos(truth_.theta) - 0.6;
    const double by = truth_.y + distance * std::sin(truth_.theta) - 0.6;
    if (enable) {
      block_box_ = {bx, by, 1.2, 1.2};
      fillBox(truth_map_, bx, by, 1.2, 1.2);
      block_present_ = true;
    } else if (block_present_) {
      fillBox(truth_map_, block_box_[0], block_box_[1], block_box_[2], block_box_[3], CELL_FREE);
      block_present_ = false;
    }
    map_dirty_ = true;
  }

  // ------------------------------------------------------------- members --
  std::string profile_;
  double resolution_{0.05};
  double world_width_{24.0};
  double world_height_{16.0};
  double rate_hz_{20.0};
  int scan_beams_{360};
  double scan_range_max_{12.0};
  double scan_noise_{0.015};
  double odom_noise_lin_{0.02};
  double odom_noise_ang_{0.02};
  double imu_noise_{0.004};
  double gnss_noise_{0.03};
  int n_people_{4};
  double start_x_{2.0}, start_y_{2.0}, start_theta_{0.0};
  double dock_x_{1.2}, dock_y_{1.2};
  double row_spacing_{1.2};
  bool publish_prior_map_{true};
  double prior_map_drift_{0.0};
  int field_rows_{0};

  GridMap truth_map_;
  GridMap prior_map_;
  std::vector<std::vector<double>> movable_boxes_;
  std::vector<double> tractor_box_;
  std::vector<double> block_box_;
  bool block_present_{false};
  bool map_dirty_{false};

  Pose2D truth_;
  Pose2D odom_;
  double cmd_v_{0.0}, cmd_w_{0.0};
  double odom_v_{0.0}, odom_w_{0.0};
  double wheel_angle_l_{0.0}, wheel_angle_r_{0.0};
  double distance_travelled_{0.0};
  double sim_time_{0.0};
  int collisions_{0};

  // Fault state.
  bool lidar_dropout_{false};
  bool gnss_dropout_{false};
  double gnss_degradation_{0.0};
  double imu_drift_rate_{0.0};
  double imu_bias_{0.0};
  bool slip_active_{false};
  double slip_magnitude_{0.0};
  double extra_noise_{0.0};

  std::vector<Actor> actors_;
  std::mt19937 rng_;

  rclcpp::Time last_time_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_prior_map_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_truth_map_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gnss_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_gnss_odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_truth_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joints_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_actors_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Service<ira_interfaces::srv::InjectFault>::SharedPtr srv_fault_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldSimNode>());
  rclcpp::shutdown();
  return 0;
}
