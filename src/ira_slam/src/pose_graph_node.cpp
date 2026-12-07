// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Pose-graph SLAM back end.
//
// Keyframes are added on distance/rotation, sequential motion becomes
// between-factors, revisited places are found by scan matching against past
// keyframes and become loop closures, and GNSS (outdoor profile) enters as a
// position-only prior.
//
// Two optimiser implementations sit behind one interface:
//   * GTSAM iSAM2 when GTSAM is found at configure time -- incremental, with a
//     Huber robust kernel on loop closures. This is the production path.
//   * ira_core::PoseGraph2D otherwise -- sparse Gauss-Newton with the same
//     factor types, so the package still builds and runs without GTSAM.
//
// The node publishes the optimised trajectory, the graph for RViz, and a loop
// closure quality signal that the localization health supervisor consumes.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"
#include "ira_core/pose_graph.hpp"

#ifdef IRA_HAVE_GTSAM
#include <gtsam/geometry/Pose2.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#endif

using ira_core::BetweenFactor2D;
using ira_core::GridMap;
using ira_core::informationFromSigmas;
using ira_core::Keyframe;
using ira_core::KeyframeSelector;
using ira_core::LaserScan2D;
using ira_core::LikelihoodField;
using ira_core::Pose2D;
using ira_core::PoseGraph2D;
using ira_core::PriorFactor2D;
using ira_core::relativePose;

namespace
{

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  const tf2::Quaternion tq(q.x, q.y, q.z, q.w);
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

/// Optimiser abstraction, so the node body is identical either way.
class PoseGraphBackend
{
public:
  virtual ~PoseGraphBackend() = default;
  virtual void insertNodeEstimate(size_t node, const Pose2D & initial) = 0;
  virtual void addOdometry(
    size_t from, size_t to, const Pose2D & measured, double sigma_xy,
    double sigma_theta) = 0;
  virtual void addLoopClosure(
    size_t from, size_t to, const Pose2D & measured, double sigma_xy,
    double sigma_theta) = 0;
  virtual void addPositionPrior(size_t node, double x, double y, double sigma_xy) = 0;
  virtual void addAnchor(size_t node, const Pose2D & pose) = 0;
  virtual bool optimize() = 0;
  virtual Pose2D estimate(size_t node) const = 0;
  virtual size_t size() const = 0;
  virtual const char * name() const = 0;
};

// --------------------------------------------------------------- fallback --
class FallbackBackend : public PoseGraphBackend
{
public:
  void insertNodeEstimate(size_t node, const Pose2D & initial) override
  {
    while (graph_.nodeCount() <= node) {graph_.addNode(initial);}
    graph_.setNode(node, initial);
  }

  void addOdometry(
    size_t from, size_t to, const Pose2D & m, double sxy, double sth) override
  {
    graph_.addBetween(
      BetweenFactor2D(from, to, m, informationFromSigmas(sxy, sth), false));
  }

  void addLoopClosure(
    size_t from, size_t to, const Pose2D & m, double sxy, double sth) override
  {
    graph_.addBetween(
      BetweenFactor2D(from, to, m, informationFromSigmas(sxy, sth), true));
  }

  void addPositionPrior(size_t node, double x, double y, double sxy) override
  {
    graph_.addPrior(
      PriorFactor2D(
        node, Pose2D(x, y, 0.0), informationFromSigmas(sxy, 1.0), true));
  }

  void addAnchor(size_t node, const Pose2D & pose) override
  {
    graph_.addPrior(
      PriorFactor2D(node, pose, informationFromSigmas(0.01, 0.01), false));
  }

  bool optimize() override
  {
    const auto r = graph_.optimize();
    return r.converged || r.final_error <= r.initial_error;
  }

  Pose2D estimate(size_t node) const override
  {
    return node < graph_.nodeCount() ? graph_.node(node) : Pose2D();
  }

  size_t size() const override {return graph_.nodeCount();}
  const char * name() const override
  {
    return "ira_core::PoseGraph2D (sparse Gauss-Newton)";
  }

private:
  PoseGraph2D graph_;
};

// ------------------------------------------------------------------ GTSAM --
#ifdef IRA_HAVE_GTSAM
class GtsamBackend : public PoseGraphBackend
{
public:
  GtsamBackend()
  {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.01;
    params.relinearizeSkip = 1;
    isam_ = std::make_unique<gtsam::ISAM2>(params);
  }

  void insertNodeEstimate(size_t node, const Pose2D & initial) override
  {
    const gtsam::Symbol key('x', node);
    if (!values_.exists(key) && !estimate_.exists(key)) {
      values_.insert(key, gtsam::Pose2(initial.x, initial.y, initial.theta));
    }
  }

  void addOdometry(
    size_t from, size_t to, const Pose2D & m, double sxy, double sth) override
  {
    auto noise = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sxy, sxy, sth));
    graph_.add(
      gtsam::BetweenFactor<gtsam::Pose2>(
        gtsam::Symbol('x', from), gtsam::Symbol('x', to),
        gtsam::Pose2(m.x, m.y, m.theta), noise));
  }

  void addLoopClosure(
    size_t from, size_t to, const Pose2D & m, double sxy, double sth) override
  {
    // Huber kernel: a false positive loop closure must not warp the graph.
    auto base = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sxy, sxy, sth));
    auto robust = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(1.345), base);
    graph_.add(
      gtsam::BetweenFactor<gtsam::Pose2>(
        gtsam::Symbol('x', from), gtsam::Symbol('x', to),
        gtsam::Pose2(m.x, m.y, m.theta), robust));
  }

  void addPositionPrior(size_t node, double x, double y, double sxy) override
  {
    // Heading is left effectively unconstrained by a very large sigma.
    auto noise = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sxy, sxy, 1e3));
    graph_.add(
      gtsam::PriorFactor<gtsam::Pose2>(
        gtsam::Symbol('x', node), gtsam::Pose2(x, y, 0.0), noise));
  }

  void addAnchor(size_t node, const Pose2D & pose) override
  {
    auto noise = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.01, 0.01, 0.01));
    graph_.add(
      gtsam::PriorFactor<gtsam::Pose2>(
        gtsam::Symbol('x', node), gtsam::Pose2(pose.x, pose.y, pose.theta), noise));
  }

  bool optimize() override
  {
    try {
      isam_->update(graph_, values_);
      isam_->update();
      estimate_ = isam_->calculateEstimate();
      graph_.resize(0);
      values_.clear();
      return true;
    } catch (const std::exception &) {
      graph_.resize(0);
      values_.clear();
      return false;
    }
  }

  Pose2D estimate(size_t node) const override
  {
    const gtsam::Symbol key('x', node);
    if (!estimate_.exists(key)) {return Pose2D();}
    const auto p = estimate_.at<gtsam::Pose2>(key);
    return Pose2D(p.x(), p.y(), p.theta());
  }

  size_t size() const override {return estimate_.size();}
  const char * name() const override {return "GTSAM iSAM2";}

private:
  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::NonlinearFactorGraph graph_;
  gtsam::Values values_;
  gtsam::Values estimate_;
};
#endif  // IRA_HAVE_GTSAM

// ------------------------------------------------------------------- node --
class PoseGraphNode : public rclcpp::Node
{
public:
  PoseGraphNode()
  : Node("pose_graph")
  {
    use_gnss_ = declare_parameter<bool>("use_gnss", false);
    use_loop_closure_ = declare_parameter<bool>("use_loop_closure", true);
    optimize_period_ = declare_parameter<double>("optimize_period", 1.0);
    odom_sigma_xy_ = declare_parameter<double>("odom_sigma_xy", 0.06);
    odom_sigma_theta_ = declare_parameter<double>("odom_sigma_theta", 0.04);
    loop_sigma_xy_ = declare_parameter<double>("loop_sigma_xy", 0.10);
    loop_sigma_theta_ = declare_parameter<double>("loop_sigma_theta", 0.06);
    loop_accept_score_ = declare_parameter<double>("loop_accept_score", 0.45);
    loop_max_correction_ = declare_parameter<double>("loop_max_correction", 1.5);
    quality_decay_seconds_ = declare_parameter<double>("quality_decay_seconds", 120.0);

    KeyframeSelector::Config kcfg;
    kcfg.distance_threshold = declare_parameter<double>("keyframe_distance", 0.75);
    kcfg.angle_threshold = declare_parameter<double>("keyframe_angle", 0.45);
    kcfg.loop_search_radius = declare_parameter<double>("loop_search_radius", 4.0);
    kcfg.min_node_gap =
      static_cast<size_t>(declare_parameter<int>("loop_min_node_gap", 12));
    kcfg.max_candidates =
      static_cast<size_t>(declare_parameter<int>("loop_max_candidates", 5));
    selector_.setConfig(kcfg);

#ifdef IRA_HAVE_GTSAM
    backend_ = std::make_unique<GtsamBackend>();
#else
    backend_ = std::make_unique<FallbackBackend>();
#endif

    const auto latched =
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onMap(msg);});
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "localization/pose", 20,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        onPose(msg);
      });
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    sub_gnss_ = create_subscription<nav_msgs::msg::Odometry>(
      "gnss/odom", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {onGnss(msg);});

    pub_path_ = create_publisher<nav_msgs::msg::Path>("slam/trajectory", 5);
    pub_quality_ = create_publisher<std_msgs::msg::Float32>("slam/loop_quality", 10);
    pub_loops_ = create_publisher<std_msgs::msg::UInt32>("slam/loop_closures", 10);
    pub_markers_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("slam/graph", 5);
    pub_corrected_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "slam/corrected_pose", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(std::max(0.1, optimize_period_)),
      [this]() {optimizeAndPublish();});

    RCLCPP_INFO(
      get_logger(), "pose_graph up | backend: %s | loop_closure=%s gnss=%s",
      backend_->name(), use_loop_closure_ ? "on" : "off", use_gnss_ ? "on" : "off");
  }

private:
  // ------------------------------------------------------------- callbacks
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->info.width == 0 || msg->info.height == 0) {return;}
    map_ = GridMap(
      static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x,
      msg->info.origin.position.y);
    auto & d = map_.mutableData();
    const size_t n = std::min(d.size(), msg->data.size());
    for (size_t i = 0; i < n; ++i) {d[i] = msg->data[i];}
    field_.build(map_, 0.2);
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
  }

  void onGnss(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    gnss_x_ = msg->pose.pose.position.x;
    gnss_y_ = msg->pose.pose.position.y;
    gnss_sigma_ = std::sqrt(std::max(1e-4, msg->pose.covariance[0]));
    gnss_stamp_ = now();
    have_gnss_ = true;
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    const Pose2D p(
      msg->pose.pose.position.x, msg->pose.pose.position.y,
      yawFromQuat(msg->pose.pose.orientation));
    if (!selector_.shouldAddKeyframe(p, keyframes_.empty())) {return;}
    addKeyframe(p);
  }

  // ------------------------------------------------------------- keyframes
  void addKeyframe(const Pose2D & p)
  {
    const size_t id = keyframes_.size();

    Keyframe kf;
    kf.node_id = id;
    kf.pose = p;
    kf.stamp = now().seconds();
    if (have_scan_) {
      // Endpoints in the keyframe's own frame, so a later match against this
      // keyframe is a pure relative-pose problem.
      kf.points = ira_core::scanToPoints(scan_, Pose2D(0, 0, 0), 2);
    }
    keyframes_.push_back(kf);
    selector_.accept(p);

    backend_->insertNodeEstimate(id, p);

    if (id == 0) {
      backend_->addAnchor(0, p);
    } else {
      backend_->addOdometry(
        id - 1, id, relativePose(keyframes_[id - 1].pose, p),
        odom_sigma_xy_, odom_sigma_theta_);
    }

    if (use_gnss_ && have_gnss_ && (now() - gnss_stamp_).seconds() < 1.0) {
      backend_->addPositionPrior(id, gnss_x_, gnss_y_, gnss_sigma_);
    }

    if (use_loop_closure_ && have_map_) {detectLoopClosures(id);}
    graph_dirty_ = true;
  }

  /// Match the current scan against the map, seeded at each candidate
  /// keyframe's pose. A strong match at a spatially near but temporally
  /// distant keyframe is a revisit, and becomes a loop-closure constraint.
  void detectLoopClosures(size_t id)
  {
    if (!have_scan_ || keyframes_.empty()) {return;}
    const auto candidates =
      selector_.findCandidates(keyframes_, keyframes_[id].pose);

    for (size_t c : candidates) {
      const auto res =
        ira_core::matchScan(scan_, keyframes_[c].pose, field_, 0.8, 0.5);
      if (res.score < loop_accept_score_) {continue;}

      // Sanity gate: the implied correction must be physically plausible.
      const double shift = std::hypot(
        res.pose.x - keyframes_[id].pose.x, res.pose.y - keyframes_[id].pose.y);
      if (shift > loop_max_correction_) {continue;}

      backend_->addLoopClosure(
        c, id, relativePose(keyframes_[c].pose, res.pose),
        loop_sigma_xy_, loop_sigma_theta_);
      ++loop_closures_;
      last_loop_score_ = res.score;
      last_loop_time_ = now().seconds();
      RCLCPP_INFO(
        get_logger(),
        "loop closure %zu <-> %zu accepted (score %.2f, correction %.2f m)",
        c, id, res.score, shift);
      // One closure per keyframe keeps the graph sparse and the solve fast.
      break;
    }
  }

  // ------------------------------------------------------------- optimize
  void optimizeAndPublish()
  {
    if (!graph_dirty_ || keyframes_.size() < 2) {
      publishQuality();
      return;
    }
    graph_dirty_ = false;

    if (!backend_->optimize()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "pose graph optimization did not converge this cycle");
      return;
    }

    for (size_t i = 0; i < keyframes_.size(); ++i) {
      const Pose2D e = backend_->estimate(i);
      if (std::isfinite(e.x) && std::isfinite(e.y) && std::isfinite(e.theta)) {
        keyframes_[i].pose = e;
      }
    }

    publishTrajectory();
    publishGraphMarkers();
    publishQuality();
    publishCorrectedPose();
  }

  void publishTrajectory()
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "map";
    path.poses.reserve(keyframes_.size());
    for (const auto & kf : keyframes_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = kf.pose.x;
      ps.pose.position.y = kf.pose.y;
      ps.pose.orientation = yawToQuat(kf.pose.theta);
      path.poses.push_back(ps);
    }
    pub_path_->publish(path);
  }

  void publishGraphMarkers()
  {
    visualization_msgs::msg::MarkerArray arr;

    visualization_msgs::msg::Marker nodes;
    nodes.header.frame_id = "map";
    nodes.header.stamp = now();
    nodes.ns = "pose_graph_nodes";
    nodes.id = 0;
    nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes.action = visualization_msgs::msg::Marker::ADD;
    nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.12;
    nodes.color.r = 0.2f;
    nodes.color.g = 0.9f;
    nodes.color.b = 0.4f;
    nodes.color.a = 0.9f;
    nodes.pose.orientation.w = 1.0;
    for (const auto & kf : keyframes_) {
      geometry_msgs::msg::Point p;
      p.x = kf.pose.x;
      p.y = kf.pose.y;
      p.z = 0.12;
      nodes.points.push_back(p);
    }
    arr.markers.push_back(nodes);

    visualization_msgs::msg::Marker edges;
    edges.header = nodes.header;
    edges.ns = "pose_graph_edges";
    edges.id = 1;
    edges.type = visualization_msgs::msg::Marker::LINE_STRIP;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.scale.x = 0.03;
    edges.color.r = 0.3f;
    edges.color.g = 0.6f;
    edges.color.b = 1.0f;
    edges.color.a = 0.8f;
    edges.pose.orientation.w = 1.0;
    edges.points = nodes.points;
    arr.markers.push_back(edges);

    pub_markers_->publish(arr);
  }

  void publishQuality()
  {
    std_msgs::msg::Float32 q;
    if (loop_closures_ == 0) {
      // No closure yet is not evidence of a bad map, nor of a good one.
      q.data = 0.5f;
    } else {
      // Decay with time since the last accepted closure: a stale closure is
      // weak evidence that the map is still consistent.
      const double age = now().seconds() - last_loop_time_;
      const double decay =
        std::max(0.3, 1.0 - age / std::max(1.0, quality_decay_seconds_));
      q.data = static_cast<float>(std::min(1.0, last_loop_score_ / 0.6) * decay);
    }
    pub_quality_->publish(q);

    std_msgs::msg::UInt32 n;
    n.data = loop_closures_;
    pub_loops_->publish(n);
  }

  void publishCorrectedPose()
  {
    if (keyframes_.empty()) {return;}
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    const Pose2D & p = keyframes_.back().pose;
    msg.pose.pose.position.x = p.x;
    msg.pose.pose.position.y = p.y;
    msg.pose.pose.orientation = yawToQuat(p.theta);
    msg.pose.covariance[0] = 0.02;
    msg.pose.covariance[7] = 0.02;
    msg.pose.covariance[35] = 0.01;
    pub_corrected_->publish(msg);
  }

  std::unique_ptr<PoseGraphBackend> backend_;
  KeyframeSelector selector_;
  std::vector<Keyframe> keyframes_;
  GridMap map_;
  LikelihoodField field_;
  LaserScan2D scan_;

  bool use_gnss_{false};
  bool use_loop_closure_{true};
  double optimize_period_{1.0};
  double odom_sigma_xy_{0.06}, odom_sigma_theta_{0.04};
  double loop_sigma_xy_{0.10}, loop_sigma_theta_{0.06};
  double loop_accept_score_{0.45};
  double loop_max_correction_{1.5};
  double quality_decay_seconds_{120.0};

  bool have_map_{false}, have_scan_{false}, have_gnss_{false};
  bool graph_dirty_{false};
  double gnss_x_{0.0}, gnss_y_{0.0}, gnss_sigma_{0.5};
  rclcpp::Time gnss_stamp_{0, 0, RCL_ROS_TIME};
  uint32_t loop_closures_{0};
  double last_loop_score_{0.0};
  double last_loop_time_{0.0};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    sub_pose_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_gnss_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_quality_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_loops_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    pub_corrected_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseGraphNode>());
  rclcpp::shutdown();
  return 0;
}
