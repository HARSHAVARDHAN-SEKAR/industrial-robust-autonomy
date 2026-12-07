// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Mission manager: the layer that makes this a robot product rather than a
// SLAM demo.
//
// Owns the coverage plan, the battery/dock cycle, the blocked-lane retry
// list, and the reaction to the localization health supervisor. Publishes
// /plan for the local planner and /mission/status for the dashboard.
//
//   PLANNING -> COVERING -> (PAUSED_HEALTH | RELOCALIZING | BLOCKED
//                            | TO_DOCK -> DOCKING -> CHARGING -> RESUMING)
//            -> RETRY_BLOCKED -> COMPLETE

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

#include "ira_core/coverage.hpp"
#include "ira_core/grid_map.hpp"
#include "ira_core/row_navigation.hpp"
#include "ira_interfaces/msg/coverage_status.hpp"
#include "ira_interfaces/msg/localization_health.hpp"
#include "ira_interfaces/msg/mission_status.hpp"
#include "ira_interfaces/srv/mission_command.hpp"
#include "ira_interfaces/srv/relocalize.hpp"

using ira_core::CoverageConfig;
using ira_core::CoveragePlanner;
using ira_core::GridMap;
using ira_core::Pose2D;
using ira_core::Waypoint;
using MissionStatus = ira_interfaces::msg::MissionStatus;

namespace
{
const char * stateName(uint8_t s)
{
  switch (s) {
    case MissionStatus::STATE_INIT: return "INIT";
    case MissionStatus::STATE_PLANNING: return "PLANNING";
    case MissionStatus::STATE_COVERING: return "COVERING";
    case MissionStatus::STATE_PAUSED_HEALTH: return "PAUSED_HEALTH";
    case MissionStatus::STATE_RELOCALIZING: return "RELOCALIZING";
    case MissionStatus::STATE_BLOCKED: return "BLOCKED";
    case MissionStatus::STATE_TO_DOCK: return "TO_DOCK";
    case MissionStatus::STATE_DOCKING: return "DOCKING";
    case MissionStatus::STATE_CHARGING: return "CHARGING";
    case MissionStatus::STATE_RESUMING: return "RESUMING";
    case MissionStatus::STATE_RETRY_BLOCKED: return "RETRY_BLOCKED";
    case MissionStatus::STATE_COMPLETE: return "COMPLETE";
    case MissionStatus::STATE_SAFE_STOP: return "SAFE_STOP";
    default: return "UNKNOWN";
  }
}
}  // namespace

class MissionManagerNode : public rclcpp::Node
{
public:
  MissionManagerNode()
  : Node("mission_manager")
  {
    profile_ = declare_parameter<std::string>("profile", "cleaning");
    mission_name_ = declare_parameter<std::string>(
      "mission_name", profile_ == "agriculture" ? "Field Coverage" : "Warehouse Floor Cleaning");
    auto_start_ = declare_parameter<bool>("auto_start", true);
    use_health_ = declare_parameter<bool>("use_health_supervisor", true);
    use_recovery_ = declare_parameter<bool>("use_recovery", true);
    use_docking_ = declare_parameter<bool>("use_docking", profile_ != "agriculture");

    cov_cfg_.tool_width = declare_parameter<double>("tool_width", 0.55);
    cov_cfg_.robot_radius = declare_parameter<double>("robot_radius", 0.32);
    cov_cfg_.lane_overlap = declare_parameter<double>("lane_overlap", 0.12);
    cov_cfg_.waypoint_spacing = declare_parameter<double>("waypoint_spacing", 0.35);
    // Lanes must be planned with the clearance the LOCAL PLANNER enforces, not
    // the robot's physical radius. The local planner rejects any rollout that
    // comes within its own robot_radius + safety_margin of an obstacle, so a
    // lane planned at the physical radius alone is undrivable by construction:
    // the robot stops at the start of it and reports nothing wrong. Keep this
    // in step with local_planner.safety_margin in the profile YAML.
    cov_cfg_.planning_clearance = declare_parameter<double>(
      "planning_clearance", cov_cfg_.robot_radius + 0.35);
    cov_cfg_.min_lane_length = declare_parameter<double>("min_lane_length", 0.8);
    // Sweep down the aisles, not across the shelves. The cleaning warehouse has
    // tall vertical shelves, so horizontal lanes would make the robot try to
    // cross five shelves on every lane and stall; vertical lanes run clear down
    // each aisle.
    cov_cfg_.vertical_lanes = declare_parameter<bool>("vertical_lanes", false);

    dock_x_ = declare_parameter<double>("dock_x", 1.2);
    dock_y_ = declare_parameter<double>("dock_y", 1.2);
    battery_full_ = declare_parameter<double>("battery_full", 100.0);
    battery_drain_per_m_ = declare_parameter<double>("battery_drain_per_metre", 0.10);
    battery_drain_per_s_ = declare_parameter<double>("battery_drain_per_second", 0.012);
    battery_dock_threshold_ = declare_parameter<double>("battery_dock_threshold", 20.0);
    charge_rate_ = declare_parameter<double>("charge_rate_per_second", 12.0);
    dock_tolerance_ = declare_parameter<double>("dock_tolerance", 0.25);
    blocked_wait_ = declare_parameter<double>("blocked_wait_seconds", 5.0);
    relocalize_timeout_ = declare_parameter<double>("relocalize_timeout", 20.0);
    row_spacing_ = declare_parameter<double>("row_spacing", 1.2);

    battery_ = battery_full_;

    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onMap(msg);});
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "localization/pose", 20,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {onPose(msg);});
    sub_health_ = create_subscription<ira_interfaces::msg::LocalizationHealth>(
      "localization/health", 20,
      [this](ira_interfaces::msg::LocalizationHealth::SharedPtr msg) {onHealth(msg);});
    sub_reached_ = create_subscription<std_msgs::msg::Bool>(
      "local_planner/goal_reached", 5,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {goal_reached_ = true;}
      });
    sub_blocked_ = create_subscription<std_msgs::msg::Bool>(
      "local_planner/blocked", 5,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {blocked_flag_ = true;}
      });

    pub_plan_ = create_publisher<nav_msgs::msg::Path>("plan", 5);
    pub_status_ = create_publisher<MissionStatus>("mission/status", 10);
    pub_coverage_ = create_publisher<ira_interfaces::msg::CoverageStatus>(
      "coverage/status", 10);
    pub_covered_grid_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "coverage/grid", latched);

    client_reloc_ = create_client<ira_interfaces::srv::Relocalize>("localization/relocalize");

    srv_cmd_ = create_service<ira_interfaces::srv::MissionCommand>(
      "mission/command",
      [this](
        const std::shared_ptr<ira_interfaces::srv::MissionCommand::Request> req,
        std::shared_ptr<ira_interfaces::srv::MissionCommand::Response> res) {
        handleCommand(req, res);
      });

    start_time_ = now();
    last_tick_ = now();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() {tick();});

    RCLCPP_INFO(
      get_logger(),
      "mission_manager up | profile=%s | health=%d recovery=%d docking=%d",
      profile_.c_str(), use_health_, use_recovery_, use_docking_);
  }

private:
  // ------------------------------------------------------------ callbacks --
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (msg->info.width == 0 || msg->info.height == 0) {return;}
    map_ = GridMap(
      static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y);
    auto & d = map_.mutableData();
    for (size_t i = 0; i < d.size() && i < msg->data.size(); ++i) {
      d[i] = (msg->data[i] < 0) ? ira_core::CELL_FREE : msg->data[i];
    }
    have_map_ = true;
  }

  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    const Pose2D np(msg->pose.pose.position.x, msg->pose.pose.position.y, y);
    if (have_pose_) {
      const double d = std::hypot(np.x - pose_.x, np.y - pose_.y);
      if (d < 1.0) {distance_travelled_ += d;}   // ignore relocalization jumps
    }
    pose_ = np;
    have_pose_ = true;
  }

  void onHealth(const ira_interfaces::msg::LocalizationHealth::SharedPtr msg)
  {
    health_score_ = msg->score;
    health_state_ = msg->state;
    health_pause_ = msg->pause_mission;
    health_reloc_ = msg->trigger_relocalization;
    health_safe_stop_ = msg->safe_stop;
    have_health_ = true;
  }

  // ----------------------------------------------------------- state loop --
  void tick()
  {
    const rclcpp::Time t = now();
    double dt = (t - last_tick_).seconds();
    if (dt <= 0.0 || dt > 2.0) {dt = 0.2;}
    last_tick_ = t;
    elapsed_ = (t - start_time_).seconds();

    updateBattery(dt);
    if (planned_ && have_pose_) {planner_.markCovered(pose_.x, pose_.y);}

    switch (state_) {
      case MissionStatus::STATE_INIT: tickInit(); break;
      case MissionStatus::STATE_PLANNING: tickPlanning(); break;
      case MissionStatus::STATE_COVERING: tickCovering(); break;
      case MissionStatus::STATE_PAUSED_HEALTH: tickPausedHealth(); break;
      case MissionStatus::STATE_RELOCALIZING: tickRelocalizing(); break;
      case MissionStatus::STATE_BLOCKED: tickBlocked(); break;
      case MissionStatus::STATE_TO_DOCK: tickToDock(); break;
      case MissionStatus::STATE_DOCKING: tickDocking(); break;
      case MissionStatus::STATE_CHARGING: tickCharging(dt); break;
      case MissionStatus::STATE_RESUMING: tickResuming(); break;
      case MissionStatus::STATE_RETRY_BLOCKED: tickRetryBlocked(); break;
      case MissionStatus::STATE_COMPLETE: break;
      case MissionStatus::STATE_SAFE_STOP: tickSafeStop(); break;
      default: break;
    }

    publishStatus();
    if (++publish_counter_ % 10 == 0 && planned_) {publishCoveredGrid();}
  }

  void tickInit()
  {
    if (have_map_ && have_pose_ && auto_start_) {transition(MissionStatus::STATE_PLANNING);}
  }

  void tickPlanning()
  {
    if (!have_map_) {return;}
    planner_.setConfig(cov_cfg_);
    planner_.plan(map_);
    planned_ = true;
    plan_cursor_ = 0;
    retry_pass_ = false;

    if (planner_.waypoints().empty()) {
      RCLCPP_ERROR(get_logger(), "coverage planner produced no waypoints; is the map free?");
      transition(MissionStatus::STATE_SAFE_STOP);
      return;
    }
    RCLCPP_INFO(
      get_logger(), "coverage plan: %zu waypoints across %d lanes, %zu free cells",
      planner_.waypoints().size(), planner_.laneCount(), planner_.stats().total_cells);
    publishPlanFrom(0);
    transition(MissionStatus::STATE_COVERING);
  }

  void tickCovering()
  {
    // Priority 1: localization health.
    if (use_health_ && have_health_) {
      if (health_safe_stop_) {
        ++interventions_;
        transition(MissionStatus::STATE_SAFE_STOP);
        return;
      }
      if (health_pause_ || health_reloc_) {
        transition(MissionStatus::STATE_PAUSED_HEALTH);
        return;
      }
    }

    // Priority 2: battery.
    if (use_docking_ && battery_ <= battery_dock_threshold_) {
      saveResumePoint();
      RCLCPP_WARN(
        get_logger(), "battery %.1f%% -- pausing at waypoint %zu and returning to dock",
        battery_, resume_index_);
      publishDockPath();
      transition(MissionStatus::STATE_TO_DOCK);
      return;
    }

    // Priority 3: a lane we cannot get through.
    if (blocked_flag_) {
      blocked_flag_ = false;
      blocked_since_ = now();
      transition(MissionStatus::STATE_BLOCKED);
      return;
    }

    // Priority 4: pass finished.
    if (goal_reached_) {
      goal_reached_ = false;
      if (!planner_.blockedLanes().empty() && use_recovery_ && !retry_pass_) {
        retry_pass_ = true;
        RCLCPP_INFO(
          get_logger(), "main pass done; retrying %zu blocked lane(s)",
          planner_.blockedLanes().size());
        transition(MissionStatus::STATE_RETRY_BLOCKED);
      } else {
        finish();
      }
    }
  }

  void tickPausedHealth()
  {
    stopRobot();
    if (health_reloc_ && !reloc_in_flight_) {
      requestRelocalization();
      reloc_started_ = now();
      transition(MissionStatus::STATE_RELOCALIZING);
      return;
    }
    if (!health_pause_ && !health_reloc_) {
      RCLCPP_INFO(get_logger(), "localization recovered (%.2f) -- resuming coverage",
        health_score_);
      republishFromCursor();
      transition(MissionStatus::STATE_COVERING);
    }
  }

  void tickRelocalizing()
  {
    stopRobot();
    if (reloc_in_flight_) {
      if ((now() - reloc_started_).seconds() > relocalize_timeout_) {
        RCLCPP_ERROR(get_logger(), "relocalization timed out");
        reloc_in_flight_ = false;
        ++interventions_;
        transition(MissionStatus::STATE_SAFE_STOP);
      }
      return;
    }
    if (reloc_success_) {
      ++relocalizations_;
      RCLCPP_INFO(
        get_logger(), "relocalized -- resuming unfinished area at waypoint %zu", plan_cursor_);
      republishFromCursor();
      transition(MissionStatus::STATE_COVERING);
    } else if ((now() - reloc_started_).seconds() > relocalize_timeout_) {
      ++interventions_;
      transition(MissionStatus::STATE_SAFE_STOP);
    } else if (!health_pause_ && !health_reloc_) {
      republishFromCursor();
      transition(MissionStatus::STATE_COVERING);
    } else {
      requestRelocalization();
    }
  }

  void tickBlocked()
  {
    // Wait a little: most blockages in a warehouse or a field clear by
    // themselves (a person walks on, a tractor moves).
    const double waited = (now() - blocked_since_).seconds();
    if (waited < blocked_wait_) {
      stopRobot();
      return;
    }
    if (!use_recovery_) {
      // Baseline behaviour: no recovery logic, the mission just stalls and
      // needs a human. This is the comparison the benchmark reports.
      ++interventions_;
      RCLCPP_ERROR(get_logger(), "blocked and recovery disabled -- human intervention required");
      transition(MissionStatus::STATE_SAFE_STOP);
      return;
    }

    const int lane = currentLane();
    planner_.markLaneBlocked(lane);
    ++recoveries_;
    RCLCPP_WARN(
      get_logger(), "lane %d blocked for %.1f s -- skipping it and continuing; will retry later",
      lane, waited);

    const size_t next = planner_.nextUnblockedIndex(plan_cursor_);
    if (next >= planner_.waypoints().size()) {
      transition(MissionStatus::STATE_RETRY_BLOCKED);
      return;
    }
    plan_cursor_ = next;
    publishPlanFrom(plan_cursor_);
    transition(MissionStatus::STATE_COVERING);
  }

  void tickToDock()
  {
    if (std::hypot(pose_.x - dock_x_, pose_.y - dock_y_) < 1.0) {
      transition(MissionStatus::STATE_DOCKING);
    }
    if (goal_reached_) {
      goal_reached_ = false;
      transition(MissionStatus::STATE_DOCKING);
    }
  }

  void tickDocking()
  {
    // Precise dock approach: drive the last metre on a dedicated short path
    // and confirm arrival by pose, not by the planner's goal tolerance.
    const double d = std::hypot(pose_.x - dock_x_, pose_.y - dock_y_);
    if (d < dock_tolerance_) {
      stopRobot();
      ++dock_cycles_;
      RCLCPP_INFO(get_logger(), "docked (%.2f m from target) -- charging", d);
      transition(MissionStatus::STATE_CHARGING);
      return;
    }
    publishDockPath();
  }

  void tickCharging(double dt)
  {
    stopRobot();
    battery_ = std::min(battery_full_, battery_ + charge_rate_ * dt);
    if (battery_ >= battery_full_ * 0.99) {
      RCLCPP_INFO(
        get_logger(), "charged -- returning to interrupted position (waypoint %zu)",
        resume_index_);
      transition(MissionStatus::STATE_RESUMING);
    }
  }

  void tickResuming()
  {
    // Drive back to exactly where cleaning was interrupted, then continue the
    // *same* plan from that index. Coverage bookkeeping was never reset, so
    // the robot does not re-clean what it already did.
    plan_cursor_ = resume_index_;
    publishPlanFrom(plan_cursor_);
    transition(MissionStatus::STATE_COVERING);
  }

  void tickRetryBlocked()
  {
    const size_t idx = planner_.firstRetryIndex();
    if (idx >= planner_.waypoints().size()) {
      finish();
      return;
    }
    const int lane = planner_.waypoints()[idx].lane;
    RCLCPP_INFO(get_logger(), "retrying previously blocked lane %d", lane);
    planner_.clearLaneBlocked(lane);
    plan_cursor_ = idx;
    publishPlanFrom(idx);
    transition(MissionStatus::STATE_COVERING);
  }

  void tickSafeStop()
  {
    stopRobot();
    // A safe stop is recoverable: if health comes back on its own we resume
    // rather than requiring a restart.
    if (use_health_ && have_health_ && !health_safe_stop_ && health_score_ > 0.5) {
      RCLCPP_INFO(get_logger(), "health restored after safe stop -- resuming");
      republishFromCursor();
      transition(MissionStatus::STATE_COVERING);
    }
  }

  void finish()
  {
    RCLCPP_INFO(
      get_logger(),
      "MISSION COMPLETE | coverage %.1f%% | %.1f m | %.0f s | relocalizations %u | "
      "recoveries %u | interventions %u",
      planner_.stats().coveragePercent(), distance_travelled_, elapsed_,
      relocalizations_, recoveries_, interventions_);
    stopRobot();
    transition(MissionStatus::STATE_COMPLETE);
  }

  // -------------------------------------------------------------- helpers --
  int currentLane() const
  {
    if (!planned_ || plan_cursor_ >= planner_.waypoints().size()) {return -1;}
    return planner_.waypoints()[plan_cursor_].lane;
  }

  void saveResumePoint()
  {
    resume_index_ = nearestWaypointIndex();
    plan_cursor_ = resume_index_;
  }

  size_t nearestWaypointIndex() const
  {
    if (!planned_) {return 0;}
    const auto & wps = planner_.waypoints();
    size_t best = plan_cursor_;
    double best_d = 1e18;
    for (size_t i = plan_cursor_; i < wps.size(); ++i) {
      const double d = std::hypot(wps[i].x - pose_.x, wps[i].y - pose_.y);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
      if (d < 0.3) {break;}
    }
    return best;
  }

  void republishFromCursor()
  {
    plan_cursor_ = nearestWaypointIndex();
    publishPlanFrom(plan_cursor_);
  }

  void publishPlanFrom(size_t start)
  {
    if (!planned_) {return;}
    const auto & wps = planner_.waypoints();
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "map";
    for (size_t i = start; i < wps.size(); ++i) {
      if (planner_.isLaneBlocked(wps[i].lane)) {continue;}
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = wps[i].x;
      ps.pose.position.y = wps[i].y;
      ps.pose.position.z = static_cast<double>(wps[i].lane);  // lane id channel
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    goal_reached_ = false;
    pub_plan_->publish(path);
  }

  void publishDockPath()
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "map";
    const int n = 12;
    for (int i = 1; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = pose_.x + t * (dock_x_ - pose_.x);
      ps.pose.position.y = pose_.y + t * (dock_y_ - pose_.y);
      ps.pose.position.z = -1.0;   // lane -1 marks a non-coverage path
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    goal_reached_ = false;
    pub_plan_->publish(path);
  }

  void stopRobot()
  {
    nav_msgs::msg::Path empty;
    empty.header.stamp = now();
    empty.header.frame_id = "map";
    pub_plan_->publish(empty);
  }

  void requestRelocalization()
  {
    if (!client_reloc_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "relocalize service not available yet");
      return;
    }
    auto req = std::make_shared<ira_interfaces::srv::Relocalize::Request>();
    req->global_search = true;
    reloc_in_flight_ = true;
    reloc_success_ = false;
    client_reloc_->async_send_request(
      req,
      [this](rclcpp::Client<ira_interfaces::srv::Relocalize>::SharedFuture future) {
        const auto res = future.get();
        reloc_in_flight_ = false;
        reloc_success_ = res->success;
        RCLCPP_INFO(
          get_logger(), "relocalization %s (score %.3f)",
          res->success ? "succeeded" : "failed", res->score);
      });
  }

  void updateBattery(double dt)
  {
    if (state_ == MissionStatus::STATE_CHARGING) {return;}
    const double moved = std::max(0.0, distance_travelled_ - battery_last_distance_);
    battery_last_distance_ = distance_travelled_;
    battery_ = std::max(
      0.0, battery_ - moved * battery_drain_per_m_ - dt * battery_drain_per_s_);
  }

  void transition(uint8_t next)
  {
    if (next == state_) {return;}
    RCLCPP_INFO(get_logger(), "mission %s -> %s", stateName(state_), stateName(next));
    state_ = next;
  }

  void handleCommand(
    const std::shared_ptr<ira_interfaces::srv::MissionCommand::Request> req,
    std::shared_ptr<ira_interfaces::srv::MissionCommand::Response> res)
  {
    const std::string & c = req->command;
    res->success = true;
    if (c == "start") {
      transition(have_map_ ? MissionStatus::STATE_PLANNING : MissionStatus::STATE_INIT);
      res->message = "mission starting";
    } else if (c == "pause") {
      saveResumePoint();
      stopRobot();
      transition(MissionStatus::STATE_SAFE_STOP);
      res->message = "paused";
    } else if (c == "resume") {
      republishFromCursor();
      transition(MissionStatus::STATE_COVERING);
      res->message = "resumed";
    } else if (c == "dock") {
      saveResumePoint();
      publishDockPath();
      transition(MissionStatus::STATE_TO_DOCK);
      res->message = "returning to dock";
    } else if (c == "replan") {
      transition(MissionStatus::STATE_PLANNING);
      res->message = "replanning coverage";
    } else if (c == "abort") {
      stopRobot();
      transition(MissionStatus::STATE_COMPLETE);
      res->message = "aborted";
    } else {
      res->success = false;
      res->message = "unknown command: " + c;
    }
    RCLCPP_INFO(get_logger(), "mission command '%s': %s", c.c_str(), res->message.c_str());
  }

  // ------------------------------------------------------------ telemetry --
  void publishStatus()
  {
    MissionStatus msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.mission_name = mission_name_;
    msg.profile = profile_;
    msg.state = state_;
    msg.state_name = stateName(state_);
    if (planned_) {
      const auto & st = planner_.stats();
      msg.coverage_percent = static_cast<float>(st.coveragePercent());
      msg.missed_percent = static_cast<float>(st.missedPercent());
      msg.overlap_percent = static_cast<float>(st.overlapPercent());
      msg.lanes_total = static_cast<uint32_t>(planner_.laneCount());
      msg.lanes_blocked = static_cast<uint32_t>(planner_.blockedLanes().size());
      msg.lanes_completed = static_cast<uint32_t>(
        std::max(0, currentLane() < 0 ? planner_.laneCount() : currentLane()));
    }
    msg.distance_travelled = static_cast<float>(distance_travelled_);
    msg.elapsed_seconds = static_cast<float>(elapsed_);
    msg.battery = static_cast<float>(battery_);
    msg.relocalizations = relocalizations_;
    msg.interventions = interventions_;
    msg.recoveries = recoveries_;
    msg.dock_cycles = dock_cycles_;
    msg.localization_health = static_cast<float>(health_score_);
    msg.status_text = statusText();
    pub_status_->publish(msg);

    if (planned_) {
      ira_interfaces::msg::CoverageStatus cs;
      cs.header = msg.header;
      const auto & st = planner_.stats();
      cs.total_cells = static_cast<uint32_t>(st.total_cells);
      cs.covered_cells = static_cast<uint32_t>(st.covered_cells);
      cs.overlap_events = static_cast<uint32_t>(st.overlap_events);
      cs.coverage_percent = static_cast<float>(st.coveragePercent());
      cs.missed_percent = static_cast<float>(st.missedPercent());
      cs.overlap_percent = static_cast<float>(st.overlapPercent());
      cs.waypoints_total = static_cast<uint32_t>(planner_.waypoints().size());
      cs.waypoint_index = static_cast<uint32_t>(plan_cursor_);
      pub_coverage_->publish(cs);
    }
  }

  std::string statusText() const
  {
    switch (state_) {
      case MissionStatus::STATE_COVERING: return "CLEANING";
      case MissionStatus::STATE_TO_DOCK: return "RETURNING TO DOCK";
      case MissionStatus::STATE_CHARGING: return "CHARGING";
      case MissionStatus::STATE_RESUMING: return "RESUMING INTERRUPTED AREA";
      case MissionStatus::STATE_RELOCALIZING: return "LOCALIZATION LOST - RELOCALIZING";
      case MissionStatus::STATE_PAUSED_HEALTH: return "PAUSED - DEGRADED LOCALIZATION";
      case MissionStatus::STATE_BLOCKED: return "OBSTACLE - WAITING";
      case MissionStatus::STATE_RETRY_BLOCKED: return "RETRYING SKIPPED LANES";
      case MissionStatus::STATE_SAFE_STOP: return "SAFE STOP - ASSISTANCE REQUESTED";
      case MissionStatus::STATE_COMPLETE: return "MISSION COMPLETE";
      default: return stateName(state_);
    }
  }

  void publishCoveredGrid()
  {
    const auto & mask = planner_.coveredMask();
    if (mask.empty()) {return;}
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.info.resolution = static_cast<float>(map_.resolution());
    msg.info.width = static_cast<uint32_t>(map_.width());
    msg.info.height = static_cast<uint32_t>(map_.height());
    msg.info.origin.position.x = map_.originX();
    msg.info.origin.position.y = map_.originY();
    msg.info.origin.orientation.w = 1.0;
    msg.data.resize(mask.size());
    for (size_t i = 0; i < mask.size(); ++i) {
      msg.data[i] = mask[i] ? static_cast<int8_t>(100) :
        (map_.data()[i] == ira_core::CELL_FREE ? static_cast<int8_t>(0) :
        static_cast<int8_t>(-1));
    }
    pub_covered_grid_->publish(msg);
  }

  // -------------------------------------------------------------- members --
  std::string profile_;
  std::string mission_name_;
  bool auto_start_{true};
  bool use_health_{true};
  bool use_recovery_{true};
  bool use_docking_{true};

  CoverageConfig cov_cfg_;
  CoveragePlanner planner_;
  GridMap map_;
  Pose2D pose_;

  uint8_t state_{MissionStatus::STATE_INIT};
  bool planned_{false};
  bool retry_pass_{false};
  size_t plan_cursor_{0};
  size_t resume_index_{0};

  bool have_map_{false};
  bool have_pose_{false};
  bool have_health_{false};
  bool goal_reached_{false};
  bool blocked_flag_{false};

  double health_score_{1.0};
  uint8_t health_state_{0};
  bool health_pause_{false};
  bool health_reloc_{false};
  bool health_safe_stop_{false};

  bool reloc_in_flight_{false};
  bool reloc_success_{false};
  rclcpp::Time reloc_started_{0, 0, RCL_ROS_TIME};
  rclcpp::Time blocked_since_{0, 0, RCL_ROS_TIME};

  double dock_x_{1.2}, dock_y_{1.2};
  double battery_{100.0}, battery_full_{100.0};
  double battery_drain_per_m_{0.10}, battery_drain_per_s_{0.012};
  double battery_dock_threshold_{20.0}, charge_rate_{12.0};
  double dock_tolerance_{0.25};
  double blocked_wait_{5.0};
  double relocalize_timeout_{20.0};
  double row_spacing_{1.2};

  double distance_travelled_{0.0};
  double battery_last_distance_{0.0};
  double elapsed_{0.0};
  uint32_t relocalizations_{0};
  uint32_t interventions_{0};
  uint32_t recoveries_{0};
  uint32_t dock_cycles_{0};
  int publish_counter_{0};

  rclcpp::Time start_time_;
  rclcpp::Time last_tick_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<ira_interfaces::msg::LocalizationHealth>::SharedPtr sub_health_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_reached_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_blocked_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_plan_;
  rclcpp::Publisher<MissionStatus>::SharedPtr pub_status_;
  rclcpp::Publisher<ira_interfaces::msg::CoverageStatus>::SharedPtr pub_coverage_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_covered_grid_;
  rclcpp::Client<ira_interfaces::srv::Relocalize>::SharedPtr client_reloc_;
  rclcpp::Service<ira_interfaces::srv::MissionCommand>::SharedPtr srv_cmd_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManagerNode>());
  rclcpp::shutdown();
  return 0;
}
