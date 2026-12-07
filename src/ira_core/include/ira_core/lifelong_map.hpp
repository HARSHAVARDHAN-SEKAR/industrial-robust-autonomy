// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Lifelong mapping with separated static / dynamic layers.
//
// The rule the whole cleaning profile depends on: a person walking past the
// robot must never be welded into the map, but a shelf that was moved
// yesterday and is still there today must eventually become static.

#ifndef IRA_CORE__LIFELONG_MAP_HPP_
#define IRA_CORE__LIFELONG_MAP_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "ira_core/estimator.hpp"
#include "ira_core/grid_map.hpp"

namespace ira_core
{

enum class ObjectClass : uint8_t
{
  STATIC_STRUCTURE = 0,   ///< wall, pillar -> KEEP in map
  FURNITURE = 1,          ///< shelf, table -> KEEP (persistent layer)
  CART = 2,               ///< temporary object -> dynamic layer
  PERSON = 3,             ///< REMOVE from map entirely
  UNKNOWN = 4
};

inline const char * objectClassName(ObjectClass c)
{
  switch (c) {
    case ObjectClass::STATIC_STRUCTURE: return "structure";
    case ObjectClass::FURNITURE: return "furniture";
    case ObjectClass::CART: return "cart";
    case ObjectClass::PERSON: return "person";
    case ObjectClass::UNKNOWN: return "unknown";
  }
  return "unknown";
}

struct DetectedObject
{
  Eigen::Vector2d centroid{Eigen::Vector2d::Zero()};
  double radius{0.0};
  size_t point_count{0};
  ObjectClass cls{ObjectClass::UNKNOWN};
  double speed{0.0};
  int track_id{-1};
  bool matches_static_map{false};
};

/// Euclidean clustering of laser endpoints + size/motion based classification.
class DynamicObjectDetector
{
public:
  struct Config
  {
    double cluster_tolerance{0.35};   ///< max gap inside one cluster [m]
    size_t min_points{3};
    double person_max_radius{0.45};
    double cart_max_radius{0.95};
    double static_map_tolerance{0.30};///< endpoint-to-mapped-obstacle distance [m]
    double association_radius{0.9};   ///< track matching gate [m]
    double person_min_speed{0.12};    ///< m/s above which a blob is "moving"
  };

  DynamicObjectDetector() = default;
  explicit DynamicObjectDetector(const Config & cfg)
  : cfg_(cfg) {}

  void setConfig(const Config & cfg) {cfg_ = cfg;}

  /// `field` is the likelihood field of the *static* map.
  std::vector<DetectedObject> detect(
    const LaserScan2D & scan, const Pose2D & pose,
    const LikelihoodField & field, double dt)
  {
    std::vector<DetectedObject> objects;
    const auto pts = scanToPoints(scan, pose, 1);
    if (pts.empty()) {
      tracks_.clear();
      return objects;
    }

    // --- sequential clustering (laser points arrive angle-ordered) ---------
    std::vector<Eigen::Vector2d> cluster;
    auto flush = [&]() {
        if (cluster.size() < cfg_.min_points) {
          cluster.clear();
          return;
        }
        DetectedObject obj;
        Eigen::Vector2d c = Eigen::Vector2d::Zero();
        for (const auto & p : cluster) {c += p;}
        c /= static_cast<double>(cluster.size());
        double r = 0.0;
        size_t on_map = 0;
        for (const auto & p : cluster) {
          r = std::max(r, (p - c).norm());
          if (field.valid() && field.distanceAt(p.x(), p.y()) < cfg_.static_map_tolerance) {
            ++on_map;
          }
        }
        obj.centroid = c;
        obj.radius = r;
        obj.point_count = cluster.size();
        obj.matches_static_map =
          field.valid() && (static_cast<double>(on_map) / cluster.size() > 0.6);
        objects.push_back(obj);
        cluster.clear();
      };

    cluster.push_back(pts[0]);
    for (size_t i = 1; i < pts.size(); ++i) {
      if ((pts[i] - pts[i - 1]).norm() > cfg_.cluster_tolerance) {flush();}
      cluster.push_back(pts[i]);
    }
    flush();

    // --- track association for velocity ------------------------------------
    std::vector<Track> new_tracks;
    for (auto & obj : objects) {
      double best_d = cfg_.association_radius;
      const Track * best = nullptr;
      for (const auto & t : tracks_) {
        const double d = (t.centroid - obj.centroid).norm();
        if (d < best_d) {
          best_d = d;
          best = &t;
        }
      }
      Track t;
      t.centroid = obj.centroid;
      if (best != nullptr && dt > 1e-3) {
        t.id = best->id;
        const double raw_speed = (obj.centroid - best->centroid).norm() / dt;
        t.speed = 0.6 * best->speed + 0.4 * std::min(raw_speed, 3.0);
        t.age = best->age + 1;
      } else {
        t.id = next_id_++;
        t.speed = 0.0;
        t.age = 0;
      }
      obj.track_id = t.id;
      obj.speed = t.speed;
      obj.cls = classify(obj);
      new_tracks.push_back(t);
    }
    tracks_.swap(new_tracks);
    return objects;
  }

  void reset()
  {
    tracks_.clear();
    next_id_ = 0;
  }

private:
  struct Track
  {
    int id{0};
    Eigen::Vector2d centroid{Eigen::Vector2d::Zero()};
    double speed{0.0};
    int age{0};
  };

  ObjectClass classify(const DetectedObject & obj) const
  {
    if (obj.matches_static_map) {
      return obj.radius > 1.2 ? ObjectClass::STATIC_STRUCTURE : ObjectClass::FURNITURE;
    }
    if (obj.speed > cfg_.person_min_speed && obj.radius < cfg_.person_max_radius) {
      return ObjectClass::PERSON;
    }
    if (obj.radius < cfg_.person_max_radius) {
      // Small, unmapped, currently still: could be a stopped person.
      return ObjectClass::PERSON;
    }
    if (obj.radius < cfg_.cart_max_radius) {return ObjectClass::CART;}
    return ObjectClass::FURNITURE;
  }

  Config cfg_;
  std::vector<Track> tracks_;
  int next_id_{0};
};

/// Two-layer occupancy map with per-cell persistence.
///
///   observation -> already in static map?
///        yes -> reinforce
///        no  -> dynamic layer, accumulate persistence
///               persistence high enough -> promote to static
///               not seen for long enough -> decay and remove
class LifelongMap
{
public:
  struct Config
  {
    double hit_gain{0.12};
    double miss_gain{0.06};
    double promote_threshold{0.85};   ///< persistence at which a cell becomes static
    double demote_threshold{0.15};    ///< persistence at which a static cell is dropped
    bool reject_person_returns{true};  ///< never integrate PERSON returns
  };

  LifelongMap() = default;

  void initialize(const GridMap & prior)
  {
    static_map_ = prior;
    dynamic_map_ = GridMap(
      prior.width(), prior.height(), prior.resolution(),
      prior.originX(), prior.originY());
    for (auto & c : dynamic_map_.mutableData()) {c = CELL_FREE;}
    persistence_.assign(prior.data().size(), 0.0);
    for (size_t i = 0; i < prior.data().size(); ++i) {
      persistence_[i] = (prior.data()[i] >= 50) ? 1.0 : 0.0;
    }
    field_.build(static_map_, 0.2);
  }

  void setConfig(const Config & cfg) {cfg_ = cfg;}

  bool initialized() const {return !persistence_.empty();}
  const GridMap & staticMap() const {return static_map_;}
  const GridMap & dynamicMap() const {return dynamic_map_;}
  const LikelihoodField & field() const {return field_;}
  size_t promotions() const {return promotions_;}
  size_t demotions() const {return demotions_;}

  /// Integrate one scan. Endpoints belonging to objects classified as PERSON
  /// are dropped before they ever touch the map.
  void integrate(
    const LaserScan2D & scan, const Pose2D & pose,
    const std::vector<DetectedObject> & objects)
  {
    if (!initialized()) {return;}

    // Build a rejection list of person centroids.
    std::vector<Eigen::Vector2d> reject;
    std::vector<double> reject_r;
    for (const auto & o : objects) {
      if (o.cls == ObjectClass::PERSON) {
        reject.push_back(o.centroid);
        reject_r.push_back(o.radius + 0.25);
      }
    }

    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    for (size_t i = 0; i < scan.size(); ++i) {
      if (!scan.valid(i)) {continue;}
      const double a = scan.angleAt(i);
      const double lx = scan.ranges[i] * std::cos(a);
      const double ly = scan.ranges[i] * std::sin(a);
      const double wx = pose.x + c * lx - s * ly;
      const double wy = pose.y + s * lx + c * ly;

      bool rejected = false;
      for (size_t k = 0; k < reject.size(); ++k) {
        const double dx = wx - reject[k].x(), dy = wy - reject[k].y();
        if (dx * dx + dy * dy < reject_r[k] * reject_r[k]) {
          rejected = true;
          break;
        }
      }
      if (rejected) {continue;}

      // Free space along the beam.
      const double step = static_map_.resolution();
      for (double r = step; r < scan.ranges[i] - step; r += step) {
        const double fx = pose.x + std::cos(pose.theta + a) * r;
        const double fy = pose.y + std::sin(pose.theta + a) * r;
        int mx = 0, my = 0;
        if (!static_map_.worldToMap(fx, fy, mx, my)) {break;}
        bumpPersistence(static_map_.index(mx, my), -cfg_.miss_gain);
      }

      int mx = 0, my = 0;
      if (static_map_.worldToMap(wx, wy, mx, my)) {
        bumpPersistence(static_map_.index(mx, my), cfg_.hit_gain);
      }
    }

    applyLayers();
  }

  /// Fraction of scan endpoints that agree with the current static map.
  /// Feeds the health supervisor's map-consistency signal.
  double mapConsistency(const LaserScan2D & scan, const Pose2D & pose) const
  {
    if (!field_.valid()) {return 1.0;}
    const auto pts = scanToPoints(scan, pose, 3);
    if (pts.empty()) {return 0.0;}
    size_t agree = 0;
    for (const auto & p : pts) {
      if (field_.distanceAt(p.x(), p.y()) < 0.35) {++agree;}
    }
    return static_cast<double>(agree) / static_cast<double>(pts.size());
  }

  /// Rebuild the likelihood field. Cheap enough at ~1 Hz; call after
  /// promotions/demotions have changed the static layer.
  void refreshField() {field_.build(static_map_, 0.2);}

private:
  void bumpPersistence(size_t idx, double delta)
  {
    if (idx >= persistence_.size()) {return;}
    persistence_[idx] = std::max(0.0, std::min(1.0, persistence_[idx] + delta));
  }

  void applyLayers()
  {
    auto & sdata = static_map_.mutableData();
    auto & ddata = dynamic_map_.mutableData();
    for (size_t i = 0; i < persistence_.size(); ++i) {
      const double p = persistence_[i];
      const bool was_static = sdata[i] >= 50;
      if (p >= cfg_.promote_threshold) {
        if (!was_static) {
          ++promotions_;
          dirty_ = true;
        }
        sdata[i] = CELL_OCCUPIED;
        ddata[i] = CELL_FREE;
      } else if (p <= cfg_.demote_threshold) {
        if (was_static) {
          ++demotions_;
          dirty_ = true;
        }
        sdata[i] = CELL_FREE;
        ddata[i] = CELL_FREE;
      } else {
        // Middle band: an object we have seen but do not yet trust.
        ddata[i] = static_cast<int8_t>(std::round(p * 100.0));
        if (was_static) {sdata[i] = CELL_OCCUPIED;}
      }
    }
  }

  Config cfg_;
  GridMap static_map_;
  GridMap dynamic_map_;
  LikelihoodField field_;
  std::vector<double> persistence_;
  size_t promotions_{0};
  size_t demotions_{0};
  bool dirty_{false};
};

}  // namespace ira_core

#endif  // IRA_CORE__LIFELONG_MAP_HPP_
