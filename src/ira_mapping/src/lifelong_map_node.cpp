// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Lifelong mapping + dynamic object handling.
//
// Takes the a-priori map, keeps a static and a dynamic layer, classifies
// laser clusters, and refuses to write people into the map. Publishes the
// working /map that localization and the coverage planner consume, plus the
// map-consistency signal used by the health supervisor.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "ira_core/grid_map.hpp"
#include "ira_core/lifelong_map.hpp"

using ira_core::DetectedObject;
using ira_core::DynamicObjectDetector;
using ira_core::GridMap;
using ira_core::LaserScan2D;
using ira_core::LifelongMap;
using ira_core::ObjectClass;
using ira_core::Pose2D;

class LifelongMapNode : public rclcpp::Node
{
public:
  LifelongMapNode()
  : Node("lifelong_map")
  {
    enable_lifelong_ = declare_parameter<bool>("enable_lifelong_update", true);
    enable_dynamic_filter_ = declare_parameter<bool>("enable_dynamic_filter", true);
    update_rate_ = declare_parameter<double>("update_rate", 5.0);
    republish_period_ = declare_parameter<double>("map_publish_period", 2.0);

    LifelongMap::Config cfg;
    cfg.hit_gain = declare_parameter<double>("hit_gain", cfg.hit_gain);
    cfg.miss_gain = declare_parameter<double>("miss_gain", cfg.miss_gain);
    cfg.promote_threshold =
      declare_parameter<double>("promote_threshold", cfg.promote_threshold);
    cfg.demote_threshold =
      declare_parameter<double>("demote_threshold", cfg.demote_threshold);
    map_.setConfig(cfg);

    DynamicObjectDetector::Config dcfg;
    dcfg.cluster_tolerance = declare_parameter<double>("cluster_tolerance", dcfg.cluster_tolerance);
    dcfg.person_max_radius = declare_parameter<double>("person_max_radius", dcfg.person_max_radius);
    dcfg.cart_max_radius = declare_parameter<double>("cart_max_radius", dcfg.cart_max_radius);
    detector_.setConfig(dcfg);

    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    sub_prior_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map_prior", latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onPrior(msg);});
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "localization/pose", 20,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {onPose(msg);});

    pub_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", latched);
    pub_dynamic_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map/dynamic", latched);
    pub_consistency_ = create_publisher<std_msgs::msg::Float32>("map_consistency", 20);
    pub_objects_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "dynamic_objects", 10);
    pub_filtered_ = create_publisher<sensor_msgs::msg::LaserScan>("scan/static_only", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, update_rate_)),
      [this]() {update();});

    RCLCPP_INFO(
      get_logger(), "lifelong_map up | lifelong_update=%d dynamic_filter=%d",
      enable_lifelong_, enable_dynamic_filter_);
  }

private:
  void onPrior(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->info.width == 0 || msg->info.height == 0) {return;}
    GridMap prior(
      static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y);
    auto & data = prior.mutableData();
    for (size_t i = 0; i < data.size() && i < msg->data.size(); ++i) {
      // Treat unknown prior cells as free so coverage planning has something
      // to work with; occupancy will be corrected by observation.
      data[i] = (msg->data[i] < 0) ? ira_core::CELL_FREE : msg->data[i];
    }
    map_.initialize(prior);
    have_map_ = true;
    publishMaps();
    RCLCPP_INFO(
      get_logger(), "prior map received: %u x %u @ %.3f m",
      msg->info.width, msg->info.height, msg->info.resolution);
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_.angle_min = msg->angle_min;
    scan_.angle_increment = msg->angle_increment;
    scan_.range_min = msg->range_min;
    scan_.range_max = msg->range_max;
    scan_.ranges.assign(msg->ranges.begin(), msg->ranges.end());
    last_scan_header_ = msg->header;
    have_scan_ = true;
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

  void update()
  {
    if (!have_map_ || !have_scan_ || !have_pose_) {return;}
    const double dt = 1.0 / update_rate_;

    const auto objects = detector_.detect(scan_, pose_, map_.field(), dt);

    if (enable_lifelong_) {
      map_.integrate(scan_, pose_, enable_dynamic_filter_ ? objects :
        std::vector<DetectedObject>{});
    }

    std_msgs::msg::Float32 cons;
    cons.data = static_cast<float>(map_.mapConsistency(scan_, pose_));
    pub_consistency_->publish(cons);

    publishObjects(objects);
    publishFilteredScan(objects);

    field_refresh_timer_ += dt;
    if (field_refresh_timer_ >= 1.0) {
      map_.refreshField();
      field_refresh_timer_ = 0.0;
    }

    map_publish_timer_ += dt;
    if (map_publish_timer_ >= republish_period_) {
      publishMaps();
      map_publish_timer_ = 0.0;
    }
  }

  void publishMaps()
  {
    pub_map_->publish(toMsg(map_.staticMap()));
    pub_dynamic_->publish(toMsg(map_.dynamicMap()));
  }

  nav_msgs::msg::OccupancyGrid toMsg(const GridMap & m)
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.info.resolution = static_cast<float>(m.resolution());
    msg.info.width = static_cast<uint32_t>(m.width());
    msg.info.height = static_cast<uint32_t>(m.height());
    msg.info.origin.position.x = m.originX();
    msg.info.origin.position.y = m.originY();
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(m.data().begin(), m.data().end());
    return msg;
  }

  void publishObjects(const std::vector<DetectedObject> & objects)
  {
    visualization_msgs::msg::MarkerArray arr;
    int id = 0;
    size_t people = 0;
    for (const auto & o : objects) {
      if (o.matches_static_map) {continue;}   // only draw what is NOT in the map
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";
      m.header.stamp = now();
      m.ns = "detected";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.lifetime = rclcpp::Duration::from_seconds(0.5);
      m.pose.position.x = o.centroid.x();
      m.pose.position.y = o.centroid.y();
      m.pose.position.z = 0.4;
      m.pose.orientation.w = 1.0;
      const double d = std::max(0.2, o.radius * 2.0);
      m.scale.x = d;
      m.scale.y = d;
      m.scale.z = 0.8;
      switch (o.cls) {
        case ObjectClass::PERSON:
          m.color.r = 1.0f; m.color.g = 0.1f; m.color.b = 0.1f;
          ++people;
          break;
        case ObjectClass::CART:
          m.color.r = 1.0f; m.color.g = 0.7f; m.color.b = 0.0f;
          break;
        default:
          m.color.r = 0.3f; m.color.g = 0.6f; m.color.b = 1.0f;
          break;
      }
      m.color.a = 0.7f;
      arr.markers.push_back(m);
    }
    pub_objects_->publish(arr);

    if (people != last_people_count_) {
      RCLCPP_INFO(
        get_logger(), "dynamic objects: %zu person-class blobs excluded from the map",
        people);
      last_people_count_ = people;
    }
  }

  /// Republish the scan with person/cart returns removed. Anything that wants
  /// a clean view of the permanent world (e.g. an external SLAM front end)
  /// subscribes here instead of /scan.
  void publishFilteredScan(const std::vector<DetectedObject> & objects)
  {
    sensor_msgs::msg::LaserScan out;
    out.header = last_scan_header_;
    out.angle_min = static_cast<float>(scan_.angle_min);
    out.angle_increment = static_cast<float>(scan_.angle_increment);
    out.angle_max = static_cast<float>(
      scan_.angle_min + scan_.angle_increment * static_cast<double>(scan_.size()));
    out.range_min = static_cast<float>(scan_.range_min);
    out.range_max = static_cast<float>(scan_.range_max);
    out.ranges.resize(scan_.size());

    const double c = std::cos(pose_.theta), s = std::sin(pose_.theta);
    for (size_t i = 0; i < scan_.size(); ++i) {
      float r = static_cast<float>(scan_.ranges[i]);
      if (scan_.valid(i)) {
        const double a = scan_.angleAt(i);
        const double lx = scan_.ranges[i] * std::cos(a);
        const double ly = scan_.ranges[i] * std::sin(a);
        const double wx = pose_.x + c * lx - s * ly;
        const double wy = pose_.y + s * lx + c * ly;
        for (const auto & o : objects) {
          if (o.cls != ObjectClass::PERSON && o.cls != ObjectClass::CART) {continue;}
          const double dx = wx - o.centroid.x(), dy = wy - o.centroid.y();
          const double rr = o.radius + 0.2;
          if (dx * dx + dy * dy < rr * rr) {
            r = std::numeric_limits<float>::infinity();
            break;
          }
        }
      }
      out.ranges[i] = r;
    }
    pub_filtered_->publish(out);
  }

  LifelongMap map_;
  DynamicObjectDetector detector_;
  LaserScan2D scan_;
  Pose2D pose_;
  std_msgs::msg::Header last_scan_header_;

  bool enable_lifelong_{true};
  bool enable_dynamic_filter_{true};
  double update_rate_{5.0};
  double republish_period_{2.0};
  double field_refresh_timer_{0.0};
  double map_publish_timer_{0.0};
  size_t last_people_count_{9999};

  bool have_map_{false};
  bool have_scan_{false};
  bool have_pose_{false};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_prior_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_map_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_dynamic_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_consistency_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_objects_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_filtered_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LifelongMapNode>());
  rclcpp::shutdown();
  return 0;
}
