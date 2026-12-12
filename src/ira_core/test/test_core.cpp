// Copyright 2026 Harshavardhan Sekar. Apache-2.0
#include <gtest/gtest.h>
#include <map>
#include <array>

#include <cmath>
#include <random>
#include <vector>

#include "ira_core/controller.hpp"
#include "ira_core/coverage.hpp"
#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"
#include "ira_core/lifelong_map.hpp"
#include "ira_core/localization_health.hpp"
#include "ira_core/pose_graph.hpp"
#include "ira_core/row_navigation.hpp"

using namespace ira_core;  // NOLINT

namespace
{

/// A 10 x 8 m room with walls and two obstacles.
GridMap makeRoom()
{
  const double res = 0.05;
  GridMap map(static_cast<int>(10.0 / res), static_cast<int>(8.0 / res), res, 0.0, 0.0);
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      const bool wall = (x < 4 || y < 4 || x >= map.width() - 4 || y >= map.height() - 4);
      map.set(x, y, wall ? CELL_OCCUPIED : CELL_FREE);
    }
  }
  // A table at (3,3)-(4,4) and a shelf at (7,5)-(8,6).
  for (double wx = 3.0; wx < 4.0; wx += res) {
    for (double wy = 3.0; wy < 4.0; wy += res) {
      int mx, my;
      if (map.worldToMap(wx, wy, mx, my)) {map.set(mx, my, CELL_OCCUPIED);}
    }
  }
  for (double wx = 7.0; wx < 8.0; wx += res) {
    for (double wy = 5.0; wy < 6.0; wy += res) {
      int mx, my;
      if (map.worldToMap(wx, wy, mx, my)) {map.set(mx, my, CELL_OCCUPIED);}
    }
  }
  return map;
}

LaserScan2D simulateScan(const GridMap & map, const Pose2D & pose, int beams = 180)
{
  LaserScan2D scan;
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / static_cast<double>(beams);
  scan.range_min = 0.10;
  scan.range_max = 12.0;
  scan.ranges.resize(static_cast<size_t>(beams));
  for (int i = 0; i < beams; ++i) {
    const double a = pose.theta + scan.angle_min + i * scan.angle_increment;
    scan.ranges[static_cast<size_t>(i)] = map.castRay(pose.x, pose.y, a, scan.range_max);
  }
  return scan;
}

}  // namespace

// ---------------------------------------------------------------- grid map --

TEST(GridMap, WorldMapRoundTrip)
{
  GridMap map(100, 100, 0.05, -2.0, -3.0);
  int mx = 0, my = 0;
  ASSERT_TRUE(map.worldToMap(0.0, 0.0, mx, my));
  double wx = 0.0, wy = 0.0;
  map.mapToWorld(mx, my, wx, wy);
  EXPECT_NEAR(wx, 0.0, map.resolution());
  EXPECT_NEAR(wy, 0.0, map.resolution());
}

TEST(GridMap, OutOfBoundsBehavesLikeWall)
{
  GridMap map(10, 10, 0.1, 0.0, 0.0);
  for (auto & c : map.mutableData()) {c = CELL_FREE;}
  EXPECT_TRUE(map.isOccupied(-5.0, -5.0));
  EXPECT_FALSE(map.isOccupied(0.5, 0.5));
}

TEST(GridMap, RayCastHitsWall)
{
  const auto map = makeRoom();
  // Facing +x from the middle of the room; the far wall is at x ~= 9.8.
  const double r = map.castRay(5.0, 1.0, 0.0, 20.0);
  EXPECT_GT(r, 4.0);
  EXPECT_LT(r, 5.2);
}

TEST(LikelihoodField, DistanceIncreasesAwayFromWall)
{
  const auto map = makeRoom();
  LikelihoodField field(map, 0.2);
  ASSERT_TRUE(field.valid());
  const double near_wall = field.distanceAt(0.25, 4.0);
  const double mid_room = field.distanceAt(5.0, 1.5);
  EXPECT_LT(near_wall, mid_room);
  EXPECT_GT(field.likelihoodAt(0.05, 4.0), field.likelihoodAt(5.0, 1.5));
}

// --------------------------------------------------------------- estimator --

TEST(PoseEkf, PredictIntegratesMotion)
{
  PoseEkf ekf;
  ekf.reset(Pose2D(0.0, 0.0, 0.0));
  for (int i = 0; i < 100; ++i) {ekf.predict(1.0, 0.0, 0.01);}
  const auto p = ekf.pose();
  EXPECT_NEAR(p.x, 1.0, 1e-6);
  EXPECT_NEAR(p.y, 0.0, 1e-6);
}

TEST(PoseEkf, CovarianceGrowsWithoutCorrection)
{
  PoseEkf ekf;
  ekf.reset(Pose2D(0, 0, 0));
  const double t0 = ekf.covarianceTrace();
  for (int i = 0; i < 200; ++i) {ekf.predict(0.5, 0.1, 0.02);}
  EXPECT_GT(ekf.covarianceTrace(), t0);
}

TEST(PoseEkf, PoseUpdateShrinksCovariance)
{
  PoseEkf ekf;
  ekf.reset(Pose2D(0, 0, 0));
  for (int i = 0; i < 200; ++i) {ekf.predict(0.5, 0.1, 0.02);}
  const double before = ekf.covarianceTrace();
  ekf.updatePose(ekf.pose(), 0.02, 0.01);
  EXPECT_LT(ekf.covarianceTrace(), before);
}

TEST(PoseEkf, SlipInflatesProcessNoise)
{
  PoseEkf a, b;
  a.reset(Pose2D(0, 0, 0));
  b.reset(Pose2D(0, 0, 0));
  for (int i = 0; i < 50; ++i) {
    a.predict(0.5, 0.0, 0.02, 1.0);
    b.predict(0.5, 0.0, 0.02, 5.0);
  }
  EXPECT_GT(b.covarianceTrace(), a.covarianceTrace());
}

TEST(SlipDetector, DetectsWheelGyroDisagreement)
{
  SlipDetector d;
  for (int i = 0; i < 100; ++i) {d.update(0.5, 0.5, 0.4, 0.02);}
  EXPECT_LT(d.slip(), 0.1);
  for (int i = 0; i < 100; ++i) {d.update(0.8, 0.0, 0.4, 0.02);}
  EXPECT_GT(d.slip(), 0.5);
  EXPECT_GT(d.covarianceInflation(), 2.0);
}

TEST(ScanMatcher, RecoversSmallOffset)
{
  const auto map = makeRoom();
  LikelihoodField field(map, 0.2);
  const Pose2D truth(5.0, 4.0, 0.3);
  const auto scan = simulateScan(map, truth, 240);

  const Pose2D guess(5.0 + 0.18, 4.0 - 0.15, 0.3 + 0.10);
  const auto res = matchScan(scan, guess, field, 0.35, 0.20);

  EXPECT_TRUE(res.converged);
  EXPECT_LT(std::hypot(res.pose.x - truth.x, res.pose.y - truth.y), 0.12);
  EXPECT_LT(std::fabs(angleDiff(res.pose.theta, truth.theta)), 0.10);
}

TEST(ScanMatcher, GlobalRelocalizationAfterKidnap)
{
  const auto map = makeRoom();
  LikelihoodField field(map, 0.25);
  const Pose2D truth(2.0, 6.0, -1.2);
  const auto scan = simulateScan(map, truth, 360);

  const auto res = globalRelocalize(scan, map, field, 0.5, 32);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(std::hypot(res.pose.x - truth.x, res.pose.y - truth.y), 0.5);
}

// ------------------------------------------------------- health supervisor --

TEST(HealthSupervisor, NominalSignalsGiveHighScore)
{
  LocalizationHealthSupervisor sup;
  LocalizationSignals sig;
  sig.lidar_match_score = 0.75;
  sig.lidar_valid_ratio = 0.95;
  sig.pose_covariance_trace = 0.02;
  sig.map_consistency = 0.95;
  HealthReport rep;
  for (int i = 0; i < 50; ++i) {rep = sup.update(sig, 0.1);}
  EXPECT_GT(rep.score, 0.8);
  EXPECT_EQ(rep.state, HealthState::EXCELLENT);
  EXPECT_NEAR(rep.action.speed_scale, 1.0, 1e-9);
}

TEST(HealthSupervisor, LidarLossDrivesScoreDown)
{
  LocalizationHealthSupervisor sup;
  LocalizationSignals good;
  good.lidar_match_score = 0.75;
  good.lidar_valid_ratio = 0.95;
  good.pose_covariance_trace = 0.02;
  good.map_consistency = 0.95;
  for (int i = 0; i < 30; ++i) {sup.update(good, 0.1);}

  LocalizationSignals dead = good;
  dead.lidar_match_score = 0.02;
  dead.lidar_valid_ratio = 0.0;
  dead.pose_covariance_trace = 0.9;
  dead.map_consistency = 0.1;
  dead.seconds_since_correction = 12.0;

  HealthReport rep;
  for (int i = 0; i < 60; ++i) {rep = sup.update(dead, 0.1);}
  EXPECT_LT(rep.score, 0.3);
  EXPECT_TRUE(rep.action.pause_mission);
  EXPECT_TRUE(rep.action.trigger_relocalization);
  EXPECT_NEAR(rep.action.speed_scale, 0.0, 1e-9);
}

TEST(HealthSupervisor, VetoPreventsGoodOdometryMaskingDeadLidar)
{
  // Everything perfect except the LiDAR and the covariance.
  LocalizationHealthSupervisor sup;
  LocalizationSignals sig;
  sig.lidar_match_score = 0.0;
  sig.lidar_valid_ratio = 0.0;
  sig.imu_innovation = 0.0;
  sig.wheel_slip = 0.0;
  sig.pose_covariance_trace = 1.4;
  sig.map_consistency = 1.0;
  sig.loop_closure_quality = 1.0;
  HealthReport rep;
  for (int i = 0; i < 60; ++i) {rep = sup.update(sig, 0.1);}
  EXPECT_LT(rep.score, 0.45) << "veto term must stop healthy odometry hiding a dead lidar";
}

TEST(HealthSupervisor, GnssOutageOnlyPenalisesOutdoorProfile)
{
  LocalizationSignals indoor;
  indoor.lidar_match_score = 0.7;
  indoor.lidar_valid_ratio = 0.9;
  indoor.pose_covariance_trace = 0.05;
  indoor.gnss_expected = false;
  indoor.gnss_available = false;

  LocalizationSignals outdoor = indoor;
  outdoor.gnss_expected = true;

  LocalizationHealthSupervisor a, b;
  HealthReport ra, rb;
  for (int i = 0; i < 40; ++i) {
    ra = a.update(indoor, 0.1);
    rb = b.update(outdoor, 0.1);
  }
  EXPECT_GT(ra.score, rb.score);
}

TEST(HealthSupervisor, DegradesFastRecoversSlow)
{
  LocalizationHealthSupervisor sup;
  LocalizationSignals good;
  good.lidar_match_score = 0.8;
  good.lidar_valid_ratio = 1.0;
  good.pose_covariance_trace = 0.01;
  good.map_consistency = 1.0;
  for (int i = 0; i < 40; ++i) {sup.update(good, 0.1);}

  LocalizationSignals bad = good;
  bad.lidar_match_score = 0.05;
  bad.lidar_valid_ratio = 0.05;
  bad.pose_covariance_trace = 1.0;

  double after_bad = 0.0;
  for (int i = 0; i < 5; ++i) {after_bad = sup.update(bad, 0.1).score;}
  const double dropped = 1.0 - after_bad;

  double after_good = after_bad;
  for (int i = 0; i < 5; ++i) {after_good = sup.update(good, 0.1).score;}
  const double regained = after_good - after_bad;

  EXPECT_GT(dropped, regained) << "recovery must be slower than degradation";
}

// ----------------------------------------------------------------- coverage --

TEST(CoveragePlanner, GeneratesLanesOverFreeSpace)
{
  const auto map = makeRoom();
  CoverageConfig cfg;
  cfg.tool_width = 0.5;
  cfg.robot_radius = 0.3;
  CoveragePlanner planner(cfg);
  planner.plan(map);

  EXPECT_GT(planner.waypoints().size(), 100u);
  EXPECT_GT(planner.laneCount(), 5);
  EXPECT_GT(planner.stats().total_cells, 1000u);

  // No waypoint may sit inside an inflated obstacle.
  for (const auto & wp : planner.waypoints()) {
    EXPECT_TRUE(planner.inflatedMap().isFree(wp.x, wp.y))
      << "waypoint (" << wp.x << ", " << wp.y << ") is not in safe free space";
  }
}

TEST(CoveragePlanner, LanesAlternateDirection)
{
  const auto map = makeRoom();
  CoveragePlanner planner;
  planner.plan(map);
  const auto & wps = planner.waypoints();
  ASSERT_GT(wps.size(), 20u);
  // Collect the net x-motion per lane; consecutive lanes should not all agree.
  std::vector<double> lane_dir;
  int cur = wps[0].lane;
  double start_x = wps[0].x, end_x = wps[0].x;
  for (const auto & wp : wps) {
    if (wp.lane != cur) {
      lane_dir.push_back(end_x - start_x);
      cur = wp.lane;
      start_x = wp.x;
    }
    end_x = wp.x;
  }
  lane_dir.push_back(end_x - start_x);
  ASSERT_GT(lane_dir.size(), 3u);
  bool has_pos = false, has_neg = false;
  for (double d : lane_dir) {
    if (d > 0.5) {has_pos = true;}
    if (d < -0.5) {has_neg = true;}
  }
  EXPECT_TRUE(has_pos && has_neg) << "boustrophedon must sweep in both directions";
}

TEST(CoveragePlanner, FollowingThePlanCoversTheRoom)
{
  const auto map = makeRoom();
  CoverageConfig cfg;
  cfg.tool_width = 0.6;
  cfg.robot_radius = 0.25;
  cfg.lane_overlap = 0.15;
  CoveragePlanner planner(cfg);
  planner.plan(map);
  for (const auto & wp : planner.waypoints()) {planner.markCovered(wp.x, wp.y);}
  EXPECT_GT(planner.stats().coveragePercent(), 80.0);
}

TEST(CoveragePlanner, BlockedLaneIsSkippedAndRetryable)
{
  const auto map = makeRoom();
  CoveragePlanner planner;
  planner.plan(map);
  ASSERT_GT(planner.laneCount(), 2);

  planner.markLaneBlocked(1);
  EXPECT_TRUE(planner.isLaneBlocked(1));

  // Find the first waypoint of lane 1, then make sure we skip past it.
  size_t first_lane1 = 0;
  while (first_lane1 < planner.waypoints().size() &&
    planner.waypoints()[first_lane1].lane != 1) {++first_lane1;}
  ASSERT_LT(first_lane1, planner.waypoints().size());
  const size_t next = planner.nextUnblockedIndex(first_lane1);
  EXPECT_NE(planner.waypoints()[next].lane, 1);

  EXPECT_EQ(planner.firstRetryIndex(), first_lane1);
  planner.clearLaneBlocked(1);
  EXPECT_FALSE(planner.isLaneBlocked(1));
}

TEST(Controller, IndexAdvancesPastAWaypointPassedWide)
{
  // The stall that made the robot orbit its start corner: steering at a
  // lookahead point one or two waypoints ahead makes the robot cut corners, so
  // it passes path[path_index] wider than goal_tolerance and the index used to
  // stick there forever. Progress must be monotone regardless of how wide the
  // robot goes.
  ControllerConfig cfg;
  cfg.goal_tolerance = 0.22;
  PurePursuitController ctrl(cfg);

  std::vector<Waypoint> path;
  for (int i = 0; i < 12; ++i) {
    Waypoint wp;
    wp.x = 0.35 * static_cast<double>(i);
    wp.y = 0.0;
    path.push_back(wp);
  }

  ObstacleField empty;
  ControlDebug dbg;
  size_t idx = 0;

  // Drive along the path but offset 0.30 m laterally -- wider than
  // goal_tolerance, so no waypoint is ever "reached" by proximity.
  for (int i = 0; i < 10; ++i) {
    Pose2D pose(0.35 * static_cast<double>(i), 0.30, 0.0);
    ctrl.computeCommand(pose, path, idx, empty, 1.0, dbg);
  }

  EXPECT_GT(idx, 5u)
    << "index stuck at " << idx << " after passing 10 waypoints offset 0.30 m: "
    << "the robot would orbit this waypoint indefinitely";

  // And it must never run backwards.
  const size_t before = idx;
  Pose2D pose(0.35 * 9.0, 0.30, 0.0);
  ctrl.computeCommand(pose, path, idx, empty, 1.0, dbg);
  EXPECT_GE(idx, before) << "path index must be monotone";
}

TEST(CoveragePlanner, EveryLaneIsDrivableByTheLocalPlanner)
{
  // The stall that left the robot motionless at lane 0 with nothing logged:
  // coverage inflated obstacles by the robot's physical radius (0.32 m) while
  // the local planner refuses any rollout within robot_radius + safety_margin
  // (0.67 m). Perimeter lanes were therefore undrivable by construction. Every
  // waypoint the planner emits must clear the distance the local planner
  // actually enforces, or the mission cannot be executed at all.
  const auto map = makeRoom();

  CoverageConfig cfg;
  cfg.robot_radius = 0.32;
  cfg.planning_clearance = 0.32 + 0.35;   // local planner's rejection radius
  CoveragePlanner planner(cfg);
  planner.plan(map);

  ASSERT_FALSE(planner.waypoints().empty());

  // A map inflated by the local planner's clearance: a waypoint sitting on a
  // non-free cell here is one the local planner would refuse to drive into.
  const GridMap forbidden = map.inflated(0.32 + 0.35);

  size_t undrivable = 0;
  for (const auto & wp : planner.waypoints()) {
    int cx = 0, cy = 0;
    if (!forbidden.worldToMap(wp.x, wp.y, cx, cy)) {continue;}
    if (forbidden.data()[forbidden.index(cx, cy)] != CELL_FREE) {++undrivable;}
  }

  EXPECT_EQ(undrivable, 0u)
    << undrivable << " of " << planner.waypoints().size()
    << " waypoints are inside the local planner's rejection radius; the robot "
    << "would stall on them with no error reported";
}

TEST(CoveragePlanner, TurnAroundsLetTheRobotRoundLaneEnds)
{
  // Without a turn-around arc the next lane's start sits one lane_step up and
  // 180 deg back, tighter than the robot's turning circle, so it pivots on the
  // spot at every lane end and a sweep crawls. The planner now inserts a
  // validated semicircular turn; the controller must round it and advance
  // through several lanes rather than stalling at lane 0.
  GridMap map(200, 160, 0.05, 0.0, 0.0);
  for (int y = 0; y < 160; ++y) {for (int x = 0; x < 200; ++x) {map.set(x, y, CELL_FREE);}}
  for (int x = 0; x < 200; ++x) {map.set(x, 0, CELL_OCCUPIED); map.set(x, 159, CELL_OCCUPIED);}
  for (int y = 0; y < 160; ++y) {map.set(0, y, CELL_OCCUPIED); map.set(199, y, CELL_OCCUPIED);}

  CoverageConfig cfg;
  cfg.robot_radius = 0.32;
  cfg.planning_clearance = 0.67;
  CoveragePlanner planner(cfg);
  planner.plan(map);
  ASSERT_GT(planner.laneCount(), 4);

  // Arc waypoints must actually be inserted -- more turn waypoints than lanes.
  // When the arc was silently discarded at every wall there was exactly one
  // turn waypoint per lane (the lane end) and the robot pivoted and stalled.
  int turn_wp = 0;
  for (const auto & wp : planner.waypoints()) {if (wp.is_turn) {++turn_wp;}}
  EXPECT_GT(turn_wp, planner.laneCount())
    << "no turn-around arcs were inserted; the robot will pivot at lane ends";

  // Every turn/arc waypoint the planner emitted must be drivable.
  const GridMap inflated = map.inflated(0.67);
  for (const auto & wp : planner.waypoints()) {
    if (!wp.is_turn) {continue;}
    int cx = 0, cy = 0;
    if (!inflated.worldToMap(wp.x, wp.y, cx, cy)) {continue;}
    EXPECT_EQ(inflated.data()[inflated.index(cx, cy)], CELL_FREE)
      << "a turn-around waypoint is inside an obstacle";
  }

  ControllerConfig cc;
  cc.max_linear = 0.55; cc.max_angular = 1.1; cc.safety_margin = 0.35;
  PurePursuitController ctrl(cc);
  ObstacleField empty;
  ControlDebug dbg;
  size_t idx = 0;
  const auto & wps = planner.waypoints();
  Pose2D pose(wps[0].x, wps[0].y, 0.0);
  const double dt = 1.0 / 15.0;
  int max_lane = 0;
  for (int s = 0; s < 240 * 15 && idx + 1 < wps.size(); ++s) {
    const auto cmd = ctrl.computeCommand(pose, wps, idx, empty, 1.0, dbg);
    pose.x += cmd.v * std::cos(pose.theta) * dt;
    pose.y += cmd.v * std::sin(pose.theta) * dt;
    pose.theta = normalizeAngle(pose.theta + cmd.omega * dt);
    max_lane = std::max(max_lane, wps[idx].lane);
  }
  EXPECT_GE(max_lane, 3)
    << "robot only reached lane " << max_lane << "; it is pivoting at lane ends";
}

TEST(CoveragePlanner, VerticalLanesRunDownAislesNotAcrossShelves)
{
  // A hall taller than it is wide (12 x 16 m) with three tall vertical shelves
  // that run most of its height. Horizontal lanes make the robot try to cross
  // shelf after shelf and stall; vertical lanes run the full aisle height.
  GridMap map(240, 320, 0.05, 0.0, 0.0);
  for (int y = 0; y < 320; ++y) {for (int x = 0; x < 240; ++x) {map.set(x, y, CELL_FREE);}}
  for (int x = 0; x < 240; ++x) {map.set(x, 0, CELL_OCCUPIED); map.set(x, 319, CELL_OCCUPIED);}
  for (int y = 0; y < 320; ++y) {map.set(0, y, CELL_OCCUPIED); map.set(239, y, CELL_OCCUPIED);}
  // Shelves: tall in y (10 m), thin in x, leaving vertical aisles between them.
  auto shelf = [&](double x0, double y0, double w, double h) {
    for (double x = x0; x < x0 + w; x += 0.025) {
      for (double y = y0; y < y0 + h; y += 0.025) {
        int mx = 0, my = 0;
        if (map.worldToMap(x, y, mx, my)) {map.set(mx, my, CELL_OCCUPIED);}
      }
    }
  };
  shelf(3.0, 3.0, 0.6, 10.0);
  shelf(6.0, 3.0, 0.6, 10.0);
  shelf(9.0, 3.0, 0.6, 10.0);

  auto longestRun = [](const CoveragePlanner & p) {
    std::map<int, std::array<double, 4>> ext;
    for (const auto & w : p.waypoints()) {
      auto it = ext.find(w.lane);
      if (it == ext.end()) {ext[w.lane] = {w.x, w.x, w.y, w.y};}
      else {
        auto & e = it->second;
        e[0] = std::min(e[0], w.x); e[1] = std::max(e[1], w.x);
        e[2] = std::min(e[2], w.y); e[3] = std::max(e[3], w.y);
      }
    }
    double best = 0.0;
    for (const auto & kv : ext) {
      best = std::max(best, std::max(kv.second[1] - kv.second[0], kv.second[3] - kv.second[2]));
    }
    return best;
  };

  CoverageConfig cfg;
  cfg.robot_radius = 0.2;
  cfg.planning_clearance = 0.35;

  cfg.vertical_lanes = false;
  CoveragePlanner horiz(cfg);
  horiz.plan(map);
  ASSERT_FALSE(horiz.waypoints().empty());

  cfg.vertical_lanes = true;
  CoveragePlanner vert(cfg);
  vert.plan(map);
  ASSERT_FALSE(vert.waypoints().empty());

  // Vertical lanes sweep the full aisle height in one run; horizontal lanes in
  // the shelf band are chopped into short segments between the shelves.
  EXPECT_GT(longestRun(vert), longestRun(horiz) + 1.0)
    << "vertical " << longestRun(vert) << " m vs horizontal " << longestRun(horiz) << " m";

  // Coverage accounting still works in the real frame after the transpose.
  EXPECT_GT(vert.stats().total_cells, 0u);
  vert.markCovered(1.5, 8.0);
  EXPECT_GT(vert.stats().covered_cells, 0u);
}

TEST(Controller, SkipsAWaypointStrandedBehindAnObstacle)
{
  // A boustrophedon lane chopped by a shelf leaves its next piece on the far
  // side. The robot must skip to a reachable waypoint rather than grind in
  // place: here waypoint 1 sits straight behind a wall and waypoint 2 is clear
  // off to the side. computeCommand must advance the index past the stranded
  // one instead of pivoting forever.
  ControllerConfig cfg;
  cfg.robot_radius = 0.2;
  cfg.safety_margin = 0.2;
  PurePursuitController ctrl(cfg);

  std::vector<Waypoint> path(3);
  path[0].x = 0.5;  path[0].y = 0.0;   // start
  path[1].x = 3.0;  path[1].y = 0.0;   // straight ahead, behind the wall
  path[2].x = 0.0;  path[2].y = 1.5;   // back away from the wall, clear

  // A wall right in front of the robot, so every forward rollout collides.
  std::vector<Eigen::Vector2d> pts;
  for (double y = -1.5; y <= 1.5; y += 0.05) {pts.emplace_back(0.8, y);}
  ObstacleField obstacles;
  obstacles.setPoints(pts);

  Pose2D pose(0.5, 0.0, 0.0);
  size_t idx = 0;
  ControlDebug dbg;

  // A few cycles: the robot cannot reach waypoint 1 through the wall, so it
  // should skip to the reachable waypoint 2.
  for (int i = 0; i < 5 && idx < 2; ++i) {
    ctrl.computeCommand(pose, path, idx, obstacles, 1.0, dbg);
  }
  EXPECT_GE(idx, 2u)
    << "robot did not skip the waypoint stranded behind the wall (idx " << idx << ")";
}

TEST(CoveragePlanner, OverlapIsRateIndependent)
{
  // A stalled robot re-marks the same disc every cycle. Counting each re-mark
  // made overlapPercent depend on the call rate and grow without bound; a
  // 62-second stall reported 5757%. Each cell may contribute one overlap
  // event, so the figure stays bounded and means something.
  const auto map = makeRoom();
  CoveragePlanner planner;
  planner.plan(map);

  // Two passes over one spot: every cell of the disc is now an overlap, so
  // the figure is 100% of the covered area and cannot climb past it.
  planner.markCovered(5.0, 4.0);
  ASSERT_GT(planner.stats().covered_cells, 0u) << "test fixture must be free space";
  planner.markCovered(5.0, 4.0);
  const double after_two = planner.stats().overlapPercent();
  for (int i = 0; i < 400; ++i) {
    planner.markCovered(5.0, 4.0);
  }
  EXPECT_NEAR(planner.stats().overlapPercent(), after_two, 1e-9)
    << "400 further re-marks of the same spot must not change the figure";
  EXPECT_LE(planner.stats().overlapPercent(), 100.0)
    << "overlap cannot exceed the covered area; got "
    << planner.stats().overlapPercent();

  // Driving on reaches new cells, which must not be counted as overlap.
  const size_t overlap_before = planner.stats().overlap_events;
  const size_t fresh = planner.markCovered(6.2, 4.0);
  EXPECT_GT(fresh, 0u) << "a step of 1.2 m must reach new ground";
  EXPECT_EQ(planner.stats().overlap_events, overlap_before)
    << "fresh ground is not overlap";
}

TEST(CoveragePlanner, OverlapIsAccounted)
{
  const auto map = makeRoom();
  CoveragePlanner planner;
  planner.plan(map);
  planner.markCovered(5.0, 4.0);
  const size_t fresh_second = planner.markCovered(5.0, 4.0);
  EXPECT_EQ(fresh_second, 0u);
  // Overlap counts only when a cell is re-covered from a *different* pass
  // (robot >= ~0.6*tool_width = 6 cells away), so re-stamping the same spot
  // above does not count. Mark once more ~0.35 m aside: the two tool discs
  // still share cells, now re-covered from a distinct position.
  planner.markCovered(5.35, 4.0);
  EXPECT_GT(planner.stats().overlap_events, 0u);
}

// --------------------------------------------------------------- controller --

TEST(Controller, DrivesTowardsPathAndStopsAtGoal)
{
  ControllerConfig cfg;
  PurePursuitController ctrl(cfg);
  std::vector<Waypoint> path;
  for (int i = 0; i <= 20; ++i) {
    Waypoint wp;
    wp.x = 0.25 * i;
    wp.y = 0.0;
    path.push_back(wp);
  }
  ObstacleField obstacles;   // empty: nothing in the way
  Pose2D pose(0.0, 0.0, 0.0);
  size_t idx = 0;
  ControlDebug dbg;

  double travelled = 0.0;
  for (int step = 0; step < 600; ++step) {
    const auto cmd = ctrl.computeCommand(pose, path, idx, obstacles, 1.0, dbg);
    if (dbg.goal_reached) {break;}
    const double dt = 0.05;
    pose.x += cmd.v * std::cos(pose.theta) * dt;
    pose.y += cmd.v * std::sin(pose.theta) * dt;
    pose.theta = normalizeAngle(pose.theta + cmd.omega * dt);
    travelled += std::fabs(cmd.v) * dt;
  }
  EXPECT_TRUE(dbg.goal_reached);
  EXPECT_GT(pose.x, 4.5);
  EXPECT_LT(std::fabs(pose.y), 0.5);
  EXPECT_GT(travelled, 4.0);
}

TEST(Controller, HealthScaleZeroCommandsStop)
{
  PurePursuitController ctrl;
  std::vector<Waypoint> path;
  for (int i = 0; i <= 10; ++i) {
    Waypoint wp;
    wp.x = 0.5 * i;
    path.push_back(wp);
  }
  ObstacleField obstacles;
  Pose2D pose(0, 0, 0);
  size_t idx = 0;
  ControlDebug dbg;
  const auto cmd = ctrl.computeCommand(pose, path, idx, obstacles, 0.0, dbg);
  EXPECT_NEAR(cmd.v, 0.0, 1e-9);
  EXPECT_NEAR(cmd.omega, 0.0, 1e-9);
}

TEST(Controller, DegradedHealthReducesSpeed)
{
  PurePursuitController ctrl;
  std::vector<Waypoint> path;
  for (int i = 0; i <= 10; ++i) {
    Waypoint wp;
    wp.x = 0.5 * i;
    path.push_back(wp);
  }
  ObstacleField obstacles;
  Pose2D pose(0, 0, 0);
  size_t i1 = 0, i2 = 0;
  ControlDebug d1, d2;
  const auto fast = ctrl.computeCommand(pose, path, i1, obstacles, 1.0, d1);
  const auto slow = ctrl.computeCommand(pose, path, i2, obstacles, 0.4, d2);
  EXPECT_GT(fast.v, slow.v);
}

TEST(Controller, RefusesToDriveIntoAnObstacle)
{
  PurePursuitController ctrl;
  std::vector<Waypoint> path;
  for (int i = 0; i <= 10; ++i) {
    Waypoint wp;
    wp.x = 0.5 * i;
    path.push_back(wp);
  }
  // A wall of points 0.8 m ahead of the robot.
  std::vector<Eigen::Vector2d> pts;
  for (double y = -1.5; y <= 1.5; y += 0.05) {pts.emplace_back(0.8, y);}
  ObstacleField obstacles;
  obstacles.setPoints(pts);

  Pose2D pose(0, 0, 0);
  size_t idx = 0;
  ControlDebug dbg;

  // Simulate: the robot must never get within its radius of the wall.
  double closest = 99.0;
  for (int step = 0; step < 200; ++step) {
    const auto cmd = ctrl.computeCommand(pose, path, idx, obstacles, 1.0, dbg);
    const double dt = 0.05;
    pose.x += cmd.v * std::cos(pose.theta) * dt;
    pose.y += cmd.v * std::sin(pose.theta) * dt;
    pose.theta = normalizeAngle(pose.theta + cmd.omega * dt);
    closest = std::min(closest, obstacles.distanceTo(pose.x, pose.y));
  }
  EXPECT_GT(closest, ctrl.config().robot_radius * 0.9);
}

// ----------------------------------------------------------- lifelong map --

TEST(DynamicObjectDetector, SeparatesMappedWallFromUnmappedBlob)
{
  auto map = makeRoom();
  LikelihoodField field(map, 0.2);

  // Add a person (not in the map) 1.5 m in front of the robot.
  auto world = map;
  for (double wx = 6.4; wx < 6.7; wx += 0.05) {
    for (double wy = 3.9; wy < 4.2; wy += 0.05) {
      int mx, my;
      if (world.worldToMap(wx, wy, mx, my)) {world.set(mx, my, CELL_OCCUPIED);}
    }
  }
  const Pose2D pose(5.0, 4.0, 0.0);
  const auto scan = simulateScan(world, pose, 360);

  DynamicObjectDetector det;
  const auto objs = det.detect(scan, pose, field, 0.1);
  ASSERT_FALSE(objs.empty());

  bool found_unmapped = false;
  bool found_mapped = false;
  for (const auto & o : objs) {
    if (!o.matches_static_map && (o.centroid - Eigen::Vector2d(6.55, 4.05)).norm() < 0.6) {
      found_unmapped = true;
      EXPECT_EQ(o.cls, ObjectClass::PERSON);
    }
    if (o.matches_static_map) {found_mapped = true;}
  }
  EXPECT_TRUE(found_unmapped) << "the unmapped blob must be detected as dynamic";
  EXPECT_TRUE(found_mapped) << "the walls must still be recognised as mapped";
}

TEST(LifelongMap, PersonIsNeverWeldedIntoTheMap)
{
  auto prior = makeRoom();
  LifelongMap lm;
  lm.initialize(prior);

  auto world = prior;
  const double px = 6.5, py = 4.0;
  for (double wx = px - 0.15; wx < px + 0.15; wx += 0.05) {
    for (double wy = py - 0.15; wy < py + 0.15; wy += 0.05) {
      int mx, my;
      if (world.worldToMap(wx, wy, mx, my)) {world.set(mx, my, CELL_OCCUPIED);}
    }
  }

  const Pose2D pose(5.0, 4.0, 0.0);
  DynamicObjectDetector det;
  for (int i = 0; i < 30; ++i) {
    const auto scan = simulateScan(world, pose, 360);
    auto objs = det.detect(scan, pose, lm.field(), 0.1);
    // Force the person label (the blob is stationary in this test).
    for (auto & o : objs) {
      if (!o.matches_static_map) {o.cls = ObjectClass::PERSON;}
    }
    lm.integrate(scan, pose, objs);
  }
  EXPECT_FALSE(lm.staticMap().isOccupied(px, py))
    << "a person standing still for 30 scans must not become a static obstacle";
}

TEST(LifelongMap, PersistentNewObjectIsPromotedToStatic)
{
  auto prior = makeRoom();
  LifelongMap lm;
  lm.initialize(prior);

  // A pallet appears at (6.5, 4.0) and stays there.
  auto world = prior;
  const double px = 6.5, py = 4.0;
  for (double wx = px - 0.3; wx < px + 0.3; wx += 0.05) {
    for (double wy = py - 0.3; wy < py + 0.3; wy += 0.05) {
      int mx, my;
      if (world.worldToMap(wx, wy, mx, my)) {world.set(mx, my, CELL_OCCUPIED);}
    }
  }
  const Pose2D pose(5.0, 4.0, 0.0);
  for (int i = 0; i < 40; ++i) {
    const auto scan = simulateScan(world, pose, 360);
    // No rejection: the detector classified it as furniture/cart.
    lm.integrate(scan, pose, {});
  }
  // Only the *visible surface* of the pallet can be promoted -- the cells
  // behind it are occluded and must legitimately stay unknown/free.
  bool surface_occupied = false;
  for (double wx = px - 0.35; wx <= px + 0.05; wx += 0.05) {
    for (double wy = py - 0.35; wy <= py + 0.35; wy += 0.05) {
      if (lm.staticMap().isOccupied(wx, wy)) {surface_occupied = true;}
    }
  }
  EXPECT_TRUE(surface_occupied)
    << "an object seen 40 times in a row must be promoted into the static layer";
  EXPECT_GT(lm.promotions(), 0u);
}

TEST(LifelongMap, MapConsistencyDropsWhenMapIsWrong)
{
  const auto map = makeRoom();
  LifelongMap lm;
  lm.initialize(map);
  const Pose2D pose(5.0, 4.0, 0.0);

  const auto good_scan = simulateScan(map, pose, 360);
  const double good = lm.mapConsistency(good_scan, pose);

  // Same scan interpreted from a badly wrong pose.
  const double bad = lm.mapConsistency(good_scan, Pose2D(2.0, 6.5, 1.5));
  EXPECT_GT(good, 0.8);
  EXPECT_LT(bad, good);
}

// ------------------------------------------------------------ row navigation --

TEST(CropRowDetector, FindsCentreOfTwoRows)
{
  // Build a synthetic scan of two crop rows at y = +0.6 and y = -0.6.
  LaserScan2D scan;
  const int beams = 360;
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / beams;
  scan.range_min = 0.05;
  scan.range_max = 10.0;
  scan.ranges.assign(static_cast<size_t>(beams), scan.range_max);

  auto addPoint = [&](double bx, double by) {
      const double r = std::hypot(bx, by);
      const double a = std::atan2(by, bx);
      int i = static_cast<int>(std::round((a - scan.angle_min) / scan.angle_increment));
      if (i >= 0 && i < beams) {scan.ranges[static_cast<size_t>(i)] =
        std::min(scan.ranges[static_cast<size_t>(i)], r);}
    };
  for (double x = 0.3; x < 4.0; x += 0.05) {
    addPoint(x, 0.6);
    addPoint(x, -0.6);
  }

  CropRowDetector det;
  const auto est = det.detect(scan);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(est.cross_track_error, 0.0, 0.15);
  EXPECT_GT(est.confidence, 0.9);
}

TEST(CropRowDetector, DetectsLateralOffset)
{
  LaserScan2D scan;
  const int beams = 360;
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / beams;
  scan.range_min = 0.05;
  scan.range_max = 10.0;
  scan.ranges.assign(static_cast<size_t>(beams), scan.range_max);
  auto addPoint = [&](double bx, double by) {
      const double r = std::hypot(bx, by);
      const double a = std::atan2(by, bx);
      int i = static_cast<int>(std::round((a - scan.angle_min) / scan.angle_increment));
      if (i >= 0 && i < beams) {scan.ranges[static_cast<size_t>(i)] =
        std::min(scan.ranges[static_cast<size_t>(i)], r);}
    };
  // Robot sits 0.3 m to the right of centre: left row at 0.9, right at -0.3.
  for (double x = 0.3; x < 4.0; x += 0.05) {
    addPoint(x, 0.9);
    addPoint(x, -0.3);
  }
  CropRowDetector det;
  const auto est = det.detect(scan);
  ASSERT_TRUE(est.valid);
  EXPECT_GT(est.cross_track_error, 0.15) << "centreline should be to the robot's left";
}

TEST(HeadlandTurn, ProducesConnectedPathToNextRow)
{
  HeadlandConfig cfg;
  cfg.row_spacing = 1.2;
  cfg.min_turn_radius = 0.9;
  const Pose2D exit(40.0, 0.0, 0.0);
  const auto path = generateHeadlandTurn(exit, 1.2, cfg, 1);
  ASSERT_GT(path.size(), 5u);
  for (const auto & wp : path) {EXPECT_EQ(wp.lane, 1);}
  // No jumps between consecutive waypoints.
  for (size_t i = 1; i < path.size(); ++i) {
    const double d = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    EXPECT_LT(d, 1.0) << "headland path has a discontinuity at index " << i;
  }
}

TEST(HeadlandTurn, TightRowSpacingUsesBulbTurn)
{
  HeadlandConfig cfg;
  cfg.row_spacing = 0.7;
  cfg.min_turn_radius = 1.2;   // 2R > spacing -> must use the bulb manoeuvre
  const Pose2D exit(10.0, 0.0, 0.0);
  const auto tight = generateHeadlandTurn(exit, 0.7, cfg, 3);
  const auto wide = generateHeadlandTurn(exit, 3.0, cfg, 3);
  EXPECT_GT(tight.size(), wide.size())
    << "a bulb turn needs more waypoints than a plain half circle";
}

TEST(FieldMission, BuildsAlternatingRows)
{
  FieldMission::Config cfg;
  cfg.row_count = 6;
  cfg.row_length = 10.0;
  cfg.row_spacing = 1.0;
  cfg.waypoint_spacing = 1.0;
  FieldMission m(cfg);
  m.build();
  ASSERT_FALSE(m.waypoints().empty());
  EXPECT_EQ(m.rowCount(), 6);

  // Row 0 runs +x, row 1 runs -x.
  std::vector<Waypoint> row0, row1;
  for (const auto & wp : m.waypoints()) {
    if (wp.lane == 0) {row0.push_back(wp);}
    if (wp.lane == 1) {row1.push_back(wp);}
  }
  ASSERT_GT(row0.size(), 2u);
  ASSERT_GT(row1.size(), 2u);
  EXPECT_GT(row0.back().x, row0.front().x);
  EXPECT_LT(row1.back().x, row1.front().x);
}

// ------------------------------------------------------------- pose graph --

namespace
{

/// Ground truth for a closed square loop of `steps` odometry increments.
std::vector<Pose2D> squareLoopTruth(int steps)
{
  std::vector<Pose2D> truth{Pose2D(0, 0, 0)};
  for (int i = 0; i < steps; ++i) {
    const Pose2D s(0.5, 0.0, (i % 10 == 9) ? M_PI / 2 : 0.0);
    truth.push_back(composePose(truth.back(), s));
  }
  return truth;
}

double avgError(const PoseGraph2D & g, const std::vector<Pose2D> & truth)
{
  double e = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    e += std::hypot(g.node(i).x - truth[i].x, g.node(i).y - truth[i].y);
  }
  return e / static_cast<double>(truth.size());
}

double maxError(const PoseGraph2D & g, const std::vector<Pose2D> & truth)
{
  double e = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    e = std::max(e, std::hypot(g.node(i).x - truth[i].x, g.node(i).y - truth[i].y));
  }
  return e;
}

/// Build a noisy odometry chain over the given truth, returning the graph.
PoseGraph2D noisyChain(const std::vector<Pose2D> & truth, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nxy(0.0, 0.01), nth(0.0, 0.012);
  PoseGraph2D g;
  Pose2D dr(0, 0, 0);
  g.addNode(dr);
  for (size_t i = 0; i + 1 < truth.size(); ++i) {
    const Pose2D s = relativePose(truth[i], truth[i + 1]);
    const Pose2D noisy(s.x + nxy(rng), s.y + nxy(rng), s.theta + nth(rng));
    dr = composePose(dr, noisy);
    g.addNode(dr);
    g.addBetween(
      BetweenFactor2D(i, i + 1, noisy, informationFromSigmas(0.05, 0.03)));
  }
  return g;
}

}  // namespace

TEST(PoseGraph, ComposeAndRelativeAreInverses)
{
  const Pose2D a(1.5, -2.0, 0.7), b(3.1, 4.4, -1.2);
  const Pose2D back = composePose(a, relativePose(a, b));
  EXPECT_NEAR(back.x, b.x, 1e-9);
  EXPECT_NEAR(back.y, b.y, 1e-9);
  EXPECT_NEAR(angleDiff(back.theta, b.theta), 0.0, 1e-9);

  const Pose2D self = relativePose(a, a);
  EXPECT_NEAR(self.x, 0.0, 1e-9);
  EXPECT_NEAR(self.y, 0.0, 1e-9);
  EXPECT_NEAR(self.theta, 0.0, 1e-9);
}

TEST(PoseGraph, InvertPoseIsATrueInverse)
{
  const Pose2D a(2.0, -1.0, 0.9);
  const Pose2D id = composePose(a, invertPose(a));
  EXPECT_NEAR(id.x, 0.0, 1e-9);
  EXPECT_NEAR(id.y, 0.0, 1e-9);
  EXPECT_NEAR(id.theta, 0.0, 1e-9);
}

TEST(PoseGraph, PerfectOdometryChainHasZeroError)
{
  PoseGraph2D g;
  Pose2D p(0, 0, 0);
  g.addNode(p);
  for (int i = 1; i < 10; ++i) {
    const Pose2D step(0.5, 0.0, 0.1);
    p = composePose(p, step);
    g.addNode(p);
    g.addBetween(
      BetweenFactor2D(i - 1, i, step, informationFromSigmas(0.05, 0.02)));
  }
  EXPECT_LT(g.totalError(), 1e-9);
  const auto r = g.optimize();
  EXPECT_LT(r.final_error, 1e-6);
}

TEST(PoseGraph, SingleLoopClosureEliminatesEndpointDrift)
{
  const int N = 40;
  const auto truth = squareLoopTruth(N);
  PoseGraph2D g = noisyChain(truth, 7);

  auto endpoint = [&]() {
      return std::hypot(g.node(N).x - truth[N].x, g.node(N).y - truth[N].y);
    };
  const double end_before = endpoint();
  const double max_before = maxError(g, truth);
  ASSERT_GT(end_before, 0.1) << "the test needs meaningful accumulated drift";

  g.addBetween(
    BetweenFactor2D(
      0, N, relativePose(truth[0], truth[N]),
      informationFromSigmas(0.03, 0.02), true));
  g.addPrior(PriorFactor2D(0, truth[0], informationFromSigmas(0.01, 0.01)));

  const auto r = g.optimize();
  EXPECT_TRUE(r.converged);
  EXPECT_LT(r.final_error, r.initial_error);
  EXPECT_EQ(g.loopClosureCount(), 1u);
  EXPECT_LT(endpoint(), 0.02) << "loop closure must pin the revisited pose";
  EXPECT_LT(maxError(g, truth), max_before);
  // Note: a single closure redistributes error around the loop, so the *mean*
  // absolute error need not fall. Consistency is what is asserted here.
}

TEST(PoseGraph, RepeatedVisitsCollapseAccumulatedDrift)
{
  // The realistic case: the robot covers the same area twice and recognises
  // where it has been. This is what a pose graph is actually for.
  const int L = 40, N = L * 2;
  const auto truth = squareLoopTruth(N);
  PoseGraph2D g = noisyChain(truth, 11);

  const double avg_before = avgError(g, truth);
  const double max_before = maxError(g, truth);

  for (int k = 0; k <= L; k += 5) {
    g.addBetween(
      BetweenFactor2D(
        k, k + L, relativePose(truth[k], truth[k + L]),
        informationFromSigmas(0.03, 0.02), true));
  }
  g.addPrior(PriorFactor2D(0, truth[0], informationFromSigmas(0.01, 0.01)));

  const auto r = g.optimize();
  EXPECT_TRUE(r.converged);
  EXPECT_GT(g.loopClosureCount(), 5u);
  EXPECT_LT(avgError(g, truth), avg_before * 0.25)
    << "before=" << avg_before << " after=" << avgError(g, truth);
  EXPECT_LT(maxError(g, truth), max_before * 0.25);
}

TEST(PoseGraph, RobustKernelResistsOneBadLoopClosure)
{
  PoseGraph2D g;
  Pose2D p(0, 0, 0);
  g.addNode(p);
  for (int i = 1; i <= 20; ++i) {
    const Pose2D s(0.5, 0.0, 0.0);
    p = composePose(p, s);
    g.addNode(p);
    g.addBetween(
      BetweenFactor2D(i - 1, i, s, informationFromSigmas(0.02, 0.01)));
  }
  g.addPrior(PriorFactor2D(0, Pose2D(0, 0, 0), informationFromSigmas(0.01, 0.01)));
  // A false positive claiming node 20 is back at the start.
  g.addBetween(
    BetweenFactor2D(
      0, 20, Pose2D(0.2, 0.0, 0.0), informationFromSigmas(0.1, 0.1), true));
  g.optimize();
  EXPECT_GT(g.node(20).x, 6.0)
    << "a single bad closure must not collapse the trajectory; x="
    << g.node(20).x;
}

TEST(PoseGraph, GnssPriorConstrainsPositionButNotHeading)
{
  PoseGraph2D g;
  g.addNode(Pose2D(0, 0, 0));
  g.addNode(Pose2D(1.0, 0.0, 0.8));
  g.addBetween(
    BetweenFactor2D(0, 1, Pose2D(1.0, 0.0, 0.8), informationFromSigmas(0.5, 0.5)));
  // Position-only prior pulling node 1 sideways; heading must be untouched.
  g.addPrior(
    PriorFactor2D(
      1, Pose2D(1.0, 1.0, -3.0), informationFromSigmas(0.02, 0.02), true));
  g.optimize();
  EXPECT_GT(g.node(1).y, 0.3) << "position prior should pull y upward";
  EXPECT_NEAR(g.node(1).theta, 0.8, 0.35)
    << "heading must not be dragged toward the prior's theta";
}

TEST(KeyframeSelector, TriggersOnDistanceAndAngle)
{
  KeyframeSelector ks;
  EXPECT_TRUE(ks.shouldAddKeyframe(Pose2D(0, 0, 0), true));
  ks.accept(Pose2D(0, 0, 0));
  EXPECT_FALSE(ks.shouldAddKeyframe(Pose2D(0.2, 0, 0), false));
  EXPECT_TRUE(ks.shouldAddKeyframe(Pose2D(1.0, 0, 0), false));
  EXPECT_TRUE(ks.shouldAddKeyframe(Pose2D(0.1, 0, 0.6), false));
}

TEST(KeyframeSelector, FindsSpatiallyNearButTemporallyDistantFrames)
{
  KeyframeSelector::Config cfg;
  cfg.min_node_gap = 5;
  cfg.loop_search_radius = 1.0;
  KeyframeSelector ks(cfg);

  std::vector<Keyframe> kfs;
  for (int i = 0; i < 20; ++i) {
    Keyframe k;
    k.node_id = static_cast<size_t>(i);
    k.pose = Pose2D(i * 0.5, 0, 0);
    kfs.push_back(k);
  }
  const auto cands = ks.findCandidates(kfs, Pose2D(0.5, 0, 0));
  ASSERT_FALSE(cands.empty());
  EXPECT_EQ(cands[0], 1u);
  for (size_t c : cands) {
    EXPECT_LE(c, kfs.size() - cfg.min_node_gap);
  }
}

TEST(KeyframeSelector, RefusesClosuresWithTooFewFrames)
{
  KeyframeSelector::Config cfg;
  cfg.min_node_gap = 12;
  KeyframeSelector ks(cfg);
  std::vector<Keyframe> kfs(5);
  EXPECT_TRUE(ks.findCandidates(kfs, Pose2D(0, 0, 0)).empty());
}
