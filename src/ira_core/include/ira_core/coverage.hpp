// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Boustrophedon coverage planning for a cleaning tool of finite width, plus
// coverage bookkeeping (covered / missed / overlap) and mission resume.

#ifndef IRA_CORE__COVERAGE_HPP_
#define IRA_CORE__COVERAGE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#include "ira_core/grid_map.hpp"

namespace ira_core
{

struct Waypoint
{
  double x{0.0};
  double y{0.0};
  int lane{0};          ///< which boustrophedon lane (or crop row) this belongs to
  bool is_turn{false};  ///< headland / lane-change waypoint
};

struct CoverageStats
{
  size_t total_cells{0};
  size_t covered_cells{0};
  size_t overlap_events{0};   ///< cells covered more than once, counted once each
  size_t blocked_cells{0};

  double coveragePercent() const
  {
    if (total_cells == 0) {return 0.0;}
    return 100.0 * static_cast<double>(covered_cells) / static_cast<double>(total_cells);
  }

  double missedPercent() const {return 100.0 - coveragePercent();}

  /// Percentage of covered cells that were visited more than once.
  ///
  /// Each cell contributes at most one overlap event, however many times it is
  /// re-marked. Counting every re-mark instead makes the figure depend on the
  /// rate markCovered() is called at and unbounded above: a robot that stalls
  /// on one spot for a minute reports thousands of percent, which is how this
  /// was first noticed.
  double overlapPercent() const
  {
    if (covered_cells == 0) {return 0.0;}
    return 100.0 * static_cast<double>(overlap_events) / static_cast<double>(covered_cells);
  }
};

struct CoverageConfig
{
  double tool_width{0.50};      ///< effective cleaning/implement width [m]
  double robot_radius{0.30};    ///< physical half-width of the robot [m]
  /// Clearance the lanes are planned with. MUST match the clearance the local
  /// planner enforces (its robot_radius + safety_margin), not the robot's
  /// physical radius. Planning at the physical radius emits perimeter lanes
  /// that the local planner refuses to drive, so the robot sits at the start
  /// of lane 0 and never moves -- with no error anywhere, because every
  /// component is behaving exactly as written. 0 means "fall back to
  /// robot_radius".
  double planning_clearance{0.0};
  double lane_overlap{0.10};    ///< fraction of tool width overlapped between lanes
  /// Distance each sweep lane stops short of a wall at its ends. A U-turn
  /// against a wall has no room for a turn-around arc, so the robot can only
  /// pivot -- and pure pursuit limit-cycles on that pivot and never leaves the
  /// corner. Ending the lane a turn-radius short leaves room for a smooth arc.
  /// The thin edge strip this leaves uncovered is what a wall-follow pass is
  /// for. 0 keeps lanes running fully to the wall (the old behaviour).
  double turn_margin{0.35};
  /// Sweep lanes down the map's y axis instead of across its x axis. Set this
  /// to match the long axis of the aisles: a warehouse with tall shelves and
  /// vertical aisles wants vertical lanes, so the robot drives down each aisle
  /// rather than trying to cross shelf after shelf.
  bool vertical_lanes{false};
  double waypoint_spacing{0.35};///< sampling along a lane [m]
  double min_lane_length{0.6};  ///< discard slivers shorter than this [m]
  /// Route between lanes that are not in a straight free line of each other
  /// (a lane chopped by a shelf leaves its next piece on the far side) with an
  /// A* path through the free space, so the whole coverage path is drivable by
  /// the local planner. Without it the robot drives straight at the shelf,
  /// stalls, and the mission skips the lane. 0 disables (old behaviour).
  bool route_between_lanes{true};
  /// Extra clearance (beyond the planning clearance) that inter-lane A* routes
  /// are planned with, so a transit path runs down the middle of a corridor
  /// instead of scraping the inflated boundary where the local planner has no
  /// tracking margin and stalls. Falls back to the base clearance in passages
  /// too tight for the margin.
  double route_clearance_margin{0.22};
};

/// Generates a boustrophedon path over the free space of `map`.
///
/// The map is first inflated by the robot radius so the produced path is
/// kinematically safe; coverage accounting however uses the *uninflated*
/// free space, because the floor under the robot's footprint still counts
/// as cleaned.
class CoveragePlanner
{
public:
  CoveragePlanner() = default;
  explicit CoveragePlanner(const CoverageConfig & cfg)
  : cfg_(cfg) {}

  void setConfig(const CoverageConfig & cfg) {cfg_ = cfg;}
  const CoverageConfig & config() const {return cfg_;}

  /// Build the coverage plan. `map` must be an occupancy grid where free
  /// cells are CELL_FREE.
  /// The clearance lanes are actually planned with.
  double effectiveClearance() const
  {
    return cfg_.planning_clearance > 1e-9 ? cfg_.planning_clearance : cfg_.robot_radius;
  }

  /// Transpose a grid (swap x and y). Assumes origin (0,0), which every map in
  /// this project uses. Used to sweep lanes along the other axis.
  static GridMap transposed(const GridMap & m)
  {
    GridMap t(m.height(), m.width(), m.resolution(), 0.0, 0.0);
    for (int j = 0; j < m.width(); ++j) {
      for (int i = 0; i < m.height(); ++i) {
        t.set(i, j, m.data()[m.index(j, i)]);
      }
    }
    return t;
  }

  void plan(const GridMap & map)
  {
    waypoints_.clear();
    blocked_lanes_.clear();
    const double clr = effectiveClearance();

    // Generate the lanes. With vertical_lanes the sweep runs on a transposed
    // map, so lanes run down the map's y axis instead of across its x axis --
    // i.e. down warehouse aisles rather than across the shelves that block
    // them. The waypoints come back in the transposed frame and are swapped
    // to the real frame afterwards.
    if (cfg_.vertical_lanes) {
      map_ = transposed(map);
      inflated_ = map_.inflated(clr);
      sweepLanes();
      for (auto & wp : waypoints_) {std::swap(wp.x, wp.y);}
    } else {
      map_ = map;
      inflated_ = map.inflated(clr);
      sweepLanes();
    }

    // Coverage accounting is always in the real frame.
    map_ = map;
    inflated_ = map.inflated(clr);
    route_inflated_ = map.inflated(clr + std::max(0.0, cfg_.route_clearance_margin));

    // Stitch the lanes together with A* routes through free space wherever two
    // consecutive waypoints are not in a straight free line of each other.
    if (cfg_.route_between_lanes) {stitchTransitions();}

    covered_.assign(map_.data().size(), 0);
    mark_cx_.assign(map_.data().size(), -1000000);
    mark_cy_.assign(map_.data().size(), -1000000);
    stats_ = CoverageStats{};
    for (size_t i = 0; i < map_.data().size(); ++i) {
      if (map_.data()[i] == CELL_FREE) {stats_.total_cells++;}
    }
  }

  /// Sweep horizontal lanes across map_, filling waypoints_. On a transposed
  /// map this produces vertical lanes in the real frame.
  void sweepLanes()
  {
    const double lane_step = std::max(0.05, cfg_.tool_width * (1.0 - cfg_.lane_overlap));
    const double y0 = map_.originY();
    const double y1 = y0 + map_.height() * map_.resolution();
    const double x0 = map_.originX();
    const double x1 = x0 + map_.width() * map_.resolution();

    int lane_id = 0;
    bool left_to_right = true;

    for (double y = y0 + lane_step * 0.5; y <= y1; y += lane_step) {
      // Split this horizontal line into maximal free segments.
      std::vector<std::pair<double, double>> segments;
      bool in_seg = false;
      double seg_start = 0.0;
      const double sx = std::max(0.02, map_.resolution());
      for (double x = x0; x <= x1; x += sx) {
        const bool free = inflated_.isFree(x, y);
        if (free && !in_seg) {
          in_seg = true;
          seg_start = x;
        } else if (!free && in_seg) {
          in_seg = false;
          if (x - seg_start >= cfg_.min_lane_length) {segments.emplace_back(seg_start, x - sx);}
        }
      }
      if (in_seg && (x1 - seg_start) >= cfg_.min_lane_length) {
        segments.emplace_back(seg_start, x1 - sx);
      }

      if (segments.empty()) {continue;}
      if (!left_to_right) {std::reverse(segments.begin(), segments.end());}

      for (auto & seg : segments) {
        double a = seg.first, b = seg.second;
        if (!left_to_right) {std::swap(a, b);}
        const double dir = (b >= a) ? 1.0 : -1.0;

        // Pull the lane ends in by turn_margin so a turn-around arc has room at
        // the wall. Skip the trim if it would leave too little lane to sweep.
        if (cfg_.turn_margin > 0.0 &&
          std::fabs(b - a) > 2.0 * cfg_.turn_margin + cfg_.waypoint_spacing)
        {
          a += dir * cfg_.turn_margin;
          b -= dir * cfg_.turn_margin;
        }
        const double len = std::fabs(b - a);
        const int n = std::max(1, static_cast<int>(len / cfg_.waypoint_spacing));

        // Smooth the lane-to-lane turn. Without this the next waypoint sits one
        // lane_step (≈0.48 m) up and 180° back, but the robot's turning circle
        // at speed is ≈0.5 m -- wider than the gap -- so it cannot arc the
        // U-turn and has to stop and pivot on the spot at every lane end. That
        // reads as "stuck turning" and makes a full sweep crawl. Inserting a
        // semicircular turn-around that bulges in the robot's arrival heading
        // lets it round each turn at speed, the way a real coverage robot does.
        addTurnAround(a, y);

        for (int i = 0; i <= n; ++i) {
          Waypoint wp;
          wp.x = a + dir * (len * static_cast<double>(i) / static_cast<double>(n));
          wp.y = y;
          wp.lane = lane_id;
          wp.is_turn = (i == n);
          waypoints_.push_back(wp);
        }
        lane_id++;
      }
      left_to_right = !left_to_right;
    }
    lane_count_ = lane_id;
  }

  /// Insert a semicircular turn-around connecting the current last waypoint to
  /// the next lane's start (tx, ty). Only acts on a genuine lane change (a
  /// mostly-vertical hop bigger than one spacing); a short horizontal step to
  /// the next segment in the same row is left alone. Every arc point is checked
  /// against the inflated map, and the whole arc is discarded if any point is
  /// not drivable, so the planner never emits a turn the robot could not take.
  void addTurnAround(double tx, double ty)
  {
    if (waypoints_.size() < 2) {return;}
    const Waypoint prev = waypoints_.back();
    const double dx = tx - prev.x, dy = ty - prev.y;
    const double gap = std::hypot(dx, dy);
    if (gap < cfg_.waypoint_spacing * 1.2) {return;}        // already adjacent
    if (std::fabs(dy) < cfg_.waypoint_spacing) {return;}    // same-row segment hop

    // Bulge in the robot's arrival heading (sign of its last x-step), which is
    // the natural direction for the U-turn.
    const Waypoint prev2 = waypoints_[waypoints_.size() - 2];
    const double head = prev.x - prev2.x;
    const double bulge = (head >= 0.0) ? 1.0 : -1.0;

    const double cx = (prev.x + tx) * 0.5, cy = (prev.y + ty) * 0.5;
    const double r = gap * 0.5;
    const double a0 = std::atan2(prev.y - cy, prev.x - cx);

    // Sweep 180° from prev to tx, going through the bulge side.
    const int steps = std::max(4, static_cast<int>(M_PI * r / cfg_.waypoint_spacing));
    std::vector<Waypoint> arc;
    for (int k = 1; k < steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(steps);
      const double ang = a0 + bulge * M_PI * t;
      Waypoint wp;
      wp.x = cx + r * std::cos(ang);
      wp.y = cy + r * std::sin(ang);
      wp.lane = prev.lane;
      wp.is_turn = true;
      if (!inflated_.isFree(wp.x, wp.y)) {return;}          // unsafe arc: skip it
      arc.push_back(wp);
    }
    for (const auto & wp : arc) {waypoints_.push_back(wp);}
  }

  /// True if the straight segment (ax,ay)->(bx,by) stays on free cells of `g`.
  static bool straightFreeOn(const GridMap & g,
    double ax, double ay, double bx, double by)
  {
    const double step = g.resolution() * 0.5;
    const double d = std::hypot(bx - ax, by - ay);
    const int n = std::max(1, static_cast<int>(d / step));
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(n);
      if (!g.isFree(ax + (bx - ax) * t, ay + (by - ay) * t)) {return false;}
    }
    return true;
  }

  /// True if the robot could drive (ax,ay)->(bx,by) in a straight line at the
  /// base planning clearance.
  bool straightFree(double ax, double ay, double bx, double by) const
  {
    return straightFreeOn(inflated_, ax, ay, bx, by);
  }

  /// 8-connected A* over the free cells of the inflated map. Fills `out` with
  /// the world-frame corner points of a drivable path from (ax,ay) to (bx,by),
  /// endpoints excluded, string-pulled so only direction changes remain.
  /// Returns false if no free path exists.
  bool routeFreeOn(const GridMap & g, double ax, double ay, double bx, double by,
    std::vector<std::pair<double, double>> & out) const
  {
    out.clear();
    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!g.worldToMap(ax, ay, sx, sy)) {return false;}
    if (!g.worldToMap(bx, by, gx, gy)) {return false;}
    const int W = g.width(), H = g.height();
    const auto freeAt = [&](int x, int y) {
      return g.inBounds(x, y) &&
             g.data()[g.index(x, y)] == CELL_FREE;
    };
    if (!freeAt(sx, sy) || !freeAt(gx, gy)) {return false;}

    const size_t N = static_cast<size_t>(W) * static_cast<size_t>(H);
    const float INF = std::numeric_limits<float>::infinity();
    std::vector<float> gscore(N, INF);
    std::vector<int> came(N, -1);
    const auto id = [&](int x, int y) {return static_cast<size_t>(y) * W + x;};
    const auto h = [&](int x, int y) {
      return static_cast<float>(std::hypot(gx - x, gy - y));
    };
    using Node = std::pair<float, int>;   // (f, cell id)
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    gscore[id(sx, sy)] = 0.0f;
    open.push({h(sx, sy), static_cast<int>(id(sx, sy))});
    const int goal = static_cast<int>(id(gx, gy));
    const int dxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dys[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    bool found = false;
    while (!open.empty()) {
      const int cur = open.top().second;
      open.pop();
      if (cur == goal) {found = true; break;}
      const int cx = cur % W, cy = cur / W;
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dxs[k], ny = cy + dys[k];
        if (!freeAt(nx, ny)) {continue;}
        // A diagonal move must not cut an obstacle corner: both orthogonal
        // cells it passes between have to be free, or the straight line later
        // clips the corner and the robot drives into it.
        if (k >= 4 && (!freeAt(cx + dxs[k], cy) || !freeAt(cx, cy + dys[k]))) {continue;}
        const float step = (k < 4) ? 1.0f : 1.41421356f;
        const float ng = gscore[cur] + step;
        const size_t nid = id(nx, ny);
        if (ng < gscore[nid]) {
          gscore[nid] = ng;
          came[nid] = cur;
          open.push({ng + h(nx, ny), static_cast<int>(nid)});
        }
      }
    }
    if (!found) {return false;}

    // Reconstruct, then string-pull: keep a corner only where the straight line
    // from the last kept point would leave free space.
    std::vector<std::pair<int, int>> cells;
    for (int c = goal; c != -1; c = came[c]) {cells.emplace_back(c % W, c / W);}
    std::reverse(cells.begin(), cells.end());

    // Interior points in world coordinates (endpoints handled by the caller).
    std::vector<std::pair<double, double>> pts;
    for (size_t i = 1; i + 1 < cells.size(); ++i) {
      double wx = 0.0, wy = 0.0;
      g.mapToWorld(cells[i].first, cells[i].second, wx, wy);
      pts.emplace_back(wx, wy);
    }

    // Greedy line-of-sight simplification: from the current anchor, keep the
    // farthest point still reachable in a straight free line, pin it, repeat.
    // This guarantees every kept segment (start->first, corner->corner,
    // last->goal) is straight-free, so the whole route is drivable.
    double ancx = ax, ancy = ay;
    size_t i = 0;
    while (i < pts.size()) {
      size_t j = i;
      while (j + 1 < pts.size() &&
        straightFreeOn(g, ancx, ancy, pts[j + 1].first, pts[j + 1].second))
      {
        ++j;
      }
      // If even pts[i] is not visible from the anchor (a corner right at the
      // anchor), still pin it -- it is one cell away and keeps the chain whole.
      out.push_back(pts[j]);
      ancx = pts[j].first;
      ancy = pts[j].second;
      i = j + 1;
    }
    return true;
  }

  /// Route (ax,ay)->(bx,by), preferring a path with extra clearance (down the
  /// middle of corridors) so the local planner has tracking margin; fall back
  /// to the base clearance if the roomier map has no connected path (a passage
  /// only wide enough at the base clearance).
  bool routeFree(double ax, double ay, double bx, double by,
    std::vector<std::pair<double, double>> & out) const
  {
    if (route_inflated_.width() == inflated_.width() &&
      routeFreeOn(route_inflated_, ax, ay, bx, by, out))
    {
      return true;
    }
    return routeFreeOn(inflated_, ax, ay, bx, by, out);
  }

  /// Rebuild waypoints_, inserting an A* route wherever two consecutive
  /// waypoints are not in a straight free line of each other. This makes the
  /// entire coverage path drivable by a straight-line-following local planner:
  /// a lane stranded on the far side of a shelf is now reached by driving
  /// around it, instead of the robot stalling and the lane being skipped.
  void stitchTransitions()
  {
    if (waypoints_.size() < 2) {return;}
    std::vector<Waypoint> out;
    out.reserve(waypoints_.size() * 2);
    out.push_back(waypoints_.front());
    for (size_t i = 1; i < waypoints_.size(); ++i) {
      const Waypoint & prev = out.back();
      const Waypoint & cur = waypoints_[i];
      if (!straightFree(prev.x, prev.y, cur.x, cur.y)) {
        std::vector<std::pair<double, double>> route;
        if (routeFree(prev.x, prev.y, cur.x, cur.y, route)) {
          for (const auto & p : route) {
            Waypoint t;
            t.x = p.first;
            t.y = p.second;
            t.lane = cur.lane;
            t.is_turn = true;     // a routed corner: never let the lookahead cut it
            out.push_back(t);
          }
        }
        // If no route exists the jump is left as-is; the mission's lane-skip
        // handles a genuinely unreachable lane.
      }
      out.push_back(cur);
    }
    waypoints_.swap(out);
  }

  const std::vector<Waypoint> & waypoints() const {return waypoints_;}
  int laneCount() const {return lane_count_;}
  const CoverageStats & stats() const {return stats_;}
  const GridMap & map() const {return map_;}
  const GridMap & inflatedMap() const {return inflated_;}

  /// Mark the disc of radius tool_width/2 around (x,y) as covered.
  /// Returns the number of *newly* covered cells.
  size_t markCovered(double x, double y)
  {
    if (covered_.empty()) {return 0;}
    const double r = cfg_.tool_width * 0.5;
    const int cr = std::max(0, static_cast<int>(std::ceil(r / map_.resolution())));
    int cx = 0, cy = 0;
    if (!map_.worldToMap(x, y, cx, cy)) {return 0;}
    // A cell counts as overlapped only when it is re-covered from a robot
    // position at least ~0.6*tool_width away from where it was last marked.
    // Without this the tool disc (far wider than one control step) re-stamps
    // every cell many times within a single pass, so overlap trivially reads
    // ~95%. This threshold sits between the within-pass step (a few cm) and
    // the next lane (~lane_step, ~0.48 m), so it measures real re-cleaning.
    const int omc = std::max(1, static_cast<int>((cfg_.tool_width * 0.6) / map_.resolution()));
    const long omc2 = static_cast<long>(omc) * static_cast<long>(omc);
    size_t fresh = 0;
    for (int dy = -cr; dy <= cr; ++dy) {
      for (int dx = -cr; dx <= cr; ++dx) {
        if (dx * dx + dy * dy > cr * cr) {continue;}
        const int nx = cx + dx, ny = cy + dy;
        if (!map_.inBounds(nx, ny)) {continue;}
        const size_t idx = map_.index(nx, ny);
        if (map_.data()[idx] != CELL_FREE) {continue;}
        // covered_ doubles as a visit counter: 0 = never, 1 = once,
        // 2 = more than once and already counted as overlap. Saturating at 2
        // keeps each cell's contribution to overlap_events at one.
        if (covered_[idx] == 0) {
          covered_[idx] = 1;
          stats_.covered_cells++;
          fresh++;
          mark_cx_[idx] = cx;
          mark_cy_[idx] = cy;
        } else if (covered_[idx] == 1) {
          const long ex = cx - mark_cx_[idx], ey = cy - mark_cy_[idx];
          if (ex * ex + ey * ey >= omc2) {   // re-covered by a different pass
            covered_[idx] = 2;
            stats_.overlap_events++;
          }
          mark_cx_[idx] = cx;
          mark_cy_[idx] = cy;
        }
      }
    }
    return fresh;
  }

  bool isCovered(double x, double y) const
  {
    int cx = 0, cy = 0;
    if (!map_.worldToMap(x, y, cx, cy)) {return true;}
    return covered_[map_.index(cx, cy)] != 0;
  }

  const std::vector<uint8_t> & coveredMask() const {return covered_;}

  /// Mark a lane as temporarily blocked (e.g. a tractor is parked in crop
  /// row 17). Blocked lanes are skipped now and retried at the end.
  void markLaneBlocked(int lane)
  {
    if (std::find(blocked_lanes_.begin(), blocked_lanes_.end(), lane) == blocked_lanes_.end()) {
      blocked_lanes_.push_back(lane);
    }
  }

  void clearLaneBlocked(int lane)
  {
    blocked_lanes_.erase(
      std::remove(blocked_lanes_.begin(), blocked_lanes_.end(), lane), blocked_lanes_.end());
  }

  bool isLaneBlocked(int lane) const
  {
    return std::find(blocked_lanes_.begin(), blocked_lanes_.end(), lane) != blocked_lanes_.end();
  }

  const std::vector<int> & blockedLanes() const {return blocked_lanes_;}

  /// Index of the next waypoint at or after `from` that is not in a blocked
  /// lane. Returns waypoints().size() when the pass is finished.
  size_t nextUnblockedIndex(size_t from) const
  {
    size_t i = from;
    while (i < waypoints_.size() && isLaneBlocked(waypoints_[i].lane)) {++i;}
    return i;
  }

  /// After the main pass, produce the index of the first waypoint belonging
  /// to a retry (previously blocked) lane, or size() if there is nothing left.
  size_t firstRetryIndex() const
  {
    for (size_t i = 0; i < waypoints_.size(); ++i) {
      if (isLaneBlocked(waypoints_[i].lane)) {return i;}
    }
    return waypoints_.size();
  }

private:
  CoverageConfig cfg_;
  GridMap map_;
  GridMap inflated_;
  GridMap route_inflated_;
  std::vector<Waypoint> waypoints_;
  std::vector<uint8_t> covered_;
  std::vector<int32_t> mark_cx_;  ///< robot cell-x that last marked each cell
  std::vector<int32_t> mark_cy_;  ///< robot cell-y that last marked each cell
  std::vector<int> blocked_lanes_;
  CoverageStats stats_;
  int lane_count_{0};
};

}  // namespace ira_core

#endif  // IRA_CORE__COVERAGE_HPP_
