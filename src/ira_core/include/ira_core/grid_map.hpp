// Copyright 2026 Harshavardhan Sekar. Apache-2.0
#ifndef IRA_CORE__GRID_MAP_HPP_
#define IRA_CORE__GRID_MAP_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace ira_core
{

/// Cell occupancy convention: -1 unknown, 0 free, 100 occupied (ROS compatible).
constexpr int8_t CELL_UNKNOWN = -1;
constexpr int8_t CELL_FREE = 0;
constexpr int8_t CELL_OCCUPIED = 100;

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};

  Pose2D() = default;
  Pose2D(double x_in, double y_in, double t_in)
  : x(x_in), y(y_in), theta(t_in) {}
};

inline double normalizeAngle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

inline double angleDiff(double a, double b) {return normalizeAngle(a - b);}

/// Dense 2D occupancy grid with world<->cell helpers.
class GridMap
{
public:
  GridMap() = default;

  GridMap(int width, int height, double resolution, double origin_x, double origin_y)
  {
    reset(width, height, resolution, origin_x, origin_y);
  }

  void reset(int width, int height, double resolution, double origin_x, double origin_y)
  {
    width_ = std::max(1, width);
    height_ = std::max(1, height);
    resolution_ = resolution > 1e-6 ? resolution : 0.05;
    origin_x_ = origin_x;
    origin_y_ = origin_y;
    data_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), CELL_UNKNOWN);
  }

  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}
  const std::vector<int8_t> & data() const {return data_;}
  std::vector<int8_t> & mutableData() {return data_;}

  bool inBounds(int mx, int my) const
  {
    return mx >= 0 && my >= 0 && mx < width_ && my < height_;
  }

  size_t index(int mx, int my) const
  {
    return static_cast<size_t>(my) * static_cast<size_t>(width_) + static_cast<size_t>(mx);
  }

  int8_t at(int mx, int my) const
  {
    if (!inBounds(mx, my)) {return CELL_OCCUPIED;}  // outside map behaves like a wall
    return data_[index(mx, my)];
  }

  void set(int mx, int my, int8_t v)
  {
    if (inBounds(mx, my)) {data_[index(mx, my)] = v;}
  }

  bool worldToMap(double wx, double wy, int & mx, int & my) const
  {
    mx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    my = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    return inBounds(mx, my);
  }

  void mapToWorld(int mx, int my, double & wx, double & wy) const
  {
    wx = origin_x_ + (static_cast<double>(mx) + 0.5) * resolution_;
    wy = origin_y_ + (static_cast<double>(my) + 0.5) * resolution_;
  }

  bool isOccupied(double wx, double wy) const
  {
    int mx = 0, my = 0;
    if (!worldToMap(wx, wy, mx, my)) {return true;}
    return data_[index(mx, my)] >= 50;
  }

  bool isFree(double wx, double wy) const
  {
    int mx = 0, my = 0;
    if (!worldToMap(wx, wy, mx, my)) {return false;}
    return data_[index(mx, my)] == CELL_FREE;
  }

  /// Bresenham ray cast returning the range at which an occupied cell is hit.
  /// Returns max_range when nothing is hit.
  double castRay(double ox, double oy, double angle, double max_range) const
  {
    const double step = resolution_ * 0.5;
    const double ca = std::cos(angle), sa = std::sin(angle);
    for (double r = step; r <= max_range; r += step) {
      const double wx = ox + ca * r;
      const double wy = oy + sa * r;
      int mx = 0, my = 0;
      if (!worldToMap(wx, wy, mx, my)) {return r;}
      if (data_[index(mx, my)] >= 50) {return r;}
    }
    return max_range;
  }

  /// Inflate occupied cells by `radius` metres (used for planning clearance).
  GridMap inflated(double radius) const
  {
    GridMap out = *this;
    const int cells = static_cast<int>(std::ceil(radius / resolution_));
    if (cells <= 0) {return out;}
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (data_[index(x, y)] < 50) {continue;}
        for (int dy = -cells; dy <= cells; ++dy) {
          for (int dx = -cells; dx <= cells; ++dx) {
            if (dx * dx + dy * dy > cells * cells) {continue;}
            const int nx = x + dx, ny = y + dy;
            if (inBounds(nx, ny)) {out.data_[index(nx, ny)] = CELL_OCCUPIED;}
          }
        }
      }
    }
    return out;
  }

private:
  int width_{1};
  int height_{1};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::vector<int8_t> data_{CELL_UNKNOWN};
};

/// Euclidean distance transform of the occupied cells, used both as a
/// scan-matching likelihood field and as a planning clearance cost.
class LikelihoodField
{
public:
  LikelihoodField() = default;

  explicit LikelihoodField(const GridMap & map, double sigma = 0.2)
  {
    build(map, sigma);
  }

  void build(const GridMap & map, double sigma = 0.2)
  {
    width_ = map.width();
    height_ = map.height();
    resolution_ = map.resolution();
    origin_x_ = map.originX();
    origin_y_ = map.originY();
    sigma_ = std::max(1e-3, sigma);

    const double big = std::numeric_limits<double>::max() / 4.0;
    dist_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), big);

    // Multi-source BFS on a 8-connected grid (approximate EDT, plenty accurate here).
    std::queue<std::pair<int, int>> q;
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (map.at(x, y) >= 50) {
          dist_[idx(x, y)] = 0.0;
          q.emplace(x, y);
        }
      }
    }
    const int dxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dys[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!q.empty()) {
      const auto [cx, cy] = q.front();
      q.pop();
      const double d = dist_[idx(cx, cy)];
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dxs[k], ny = cy + dys[k];
        if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) {continue;}
        const double step = (k < 4) ? resolution_ : resolution_ * 1.41421356;
        if (dist_[idx(nx, ny)] > d + step + 1e-9) {
          dist_[idx(nx, ny)] = d + step;
          q.emplace(nx, ny);
        }
      }
    }
    max_dist_ = 0.0;
    for (double d : dist_) {
      if (d < big * 0.5) {max_dist_ = std::max(max_dist_, d);}
    }
    if (max_dist_ <= 0.0) {max_dist_ = 1.0;}
    for (double & d : dist_) {
      if (d > big * 0.5) {d = max_dist_;}
    }
  }

  bool valid() const {return !dist_.empty();}

  double distanceAt(double wx, double wy) const
  {
    if (dist_.empty()) {return max_dist_;}
    const int mx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    const int my = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    if (mx < 0 || my < 0 || mx >= width_ || my >= height_) {return max_dist_;}
    return dist_[idx(mx, my)];
  }

  /// Gaussian likelihood that an endpoint at (wx,wy) came from a mapped obstacle.
  double likelihoodAt(double wx, double wy) const
  {
    const double d = distanceAt(wx, wy);
    return std::exp(-(d * d) / (2.0 * sigma_ * sigma_));
  }

private:
  size_t idx(int x, int y) const
  {
    return static_cast<size_t>(y) * static_cast<size_t>(width_) + static_cast<size_t>(x);
  }

  int width_{0};
  int height_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double sigma_{0.2};
  double max_dist_{1.0};
  std::vector<double> dist_;
};

}  // namespace ira_core

#endif  // IRA_CORE__GRID_MAP_HPP_
