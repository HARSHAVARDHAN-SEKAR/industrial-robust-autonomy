// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Reliability-Aware Localization Supervisor.
//
// Fuses per-sensor quality signals into a single scalar localization-health
// score in [0,1], maps that score onto a discrete state, and derives the
// behavioural envelope (speed limit / mission action) the robot must respect.
//
// The point is that SLAM quality is not a research curiosity here: it is an
// input to the safety and mission layer.

#ifndef IRA_CORE__LOCALIZATION_HEALTH_HPP_
#define IRA_CORE__LOCALIZATION_HEALTH_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace ira_core
{

enum class HealthState : uint8_t
{
  EXCELLENT = 0,
  HEALTHY = 1,
  DEGRADED = 2,
  CRITICAL = 3,
  LOST = 4
};

inline const char * healthStateName(HealthState s)
{
  switch (s) {
    case HealthState::EXCELLENT: return "EXCELLENT";
    case HealthState::HEALTHY: return "HEALTHY";
    case HealthState::DEGRADED: return "DEGRADED";
    case HealthState::CRITICAL: return "CRITICAL";
    case HealthState::LOST: return "LOST";
  }
  return "UNKNOWN";
}

/// Raw quality signals gathered by the localization node each cycle.
/// All fields are "as measured"; normalisation happens inside the supervisor.
struct LocalizationSignals
{
  double lidar_match_score{1.0};    ///< [0,1] likelihood-field scan match score
  double lidar_valid_ratio{1.0};    ///< [0,1] fraction of beams that returned
  double imu_innovation{0.0};       ///< normalised heading innovation (sigmas)
  double gnss_covariance{0.0};      ///< m^2, 0 when GNSS unused/unavailable
  bool gnss_expected{false};        ///< true for the outdoor profile
  bool gnss_available{false};
  double wheel_slip{0.0};           ///< [0,1] from SlipDetector
  double pose_covariance_trace{0.0};///< m^2 + rad^2 from the EKF
  double map_consistency{1.0};      ///< [0,1] agreement of scan with static map
  double loop_closure_quality{1.0}; ///< [0,1] most recent loop-closure score
  double seconds_since_correction{0.0};
};

/// Behavioural envelope produced from the health score.
struct HealthAction
{
  double speed_scale{1.0};        ///< multiplier applied to nominal speed
  bool pause_mission{false};
  bool trigger_relocalization{false};
  bool safe_stop{false};
  bool request_assistance{false};
};

struct HealthReport
{
  double score{1.0};
  HealthState state{HealthState::EXCELLENT};
  HealthAction action;
  std::string reason{"nominal"};
  // Individual normalised sub-scores, exposed for plotting and debugging.
  double s_lidar{1.0};
  double s_imu{1.0};
  double s_gnss{1.0};
  double s_slip{1.0};
  double s_cov{1.0};
  double s_map{1.0};
};

struct HealthConfig
{
  // Weights (need not sum to 1; they are normalised internally).
  double w_lidar{0.30};
  double w_imu{0.10};
  double w_gnss{0.15};
  double w_slip{0.10};
  double w_cov{0.25};
  double w_map{0.10};

  // Normalisation scales.
  double lidar_good_score{0.60};      ///< match score considered perfect
  double imu_innovation_limit{4.0};   ///< sigmas at which IMU score hits 0
  double gnss_cov_limit{4.0};         ///< m^2 at which GNSS score hits 0
  double cov_trace_limit{1.5};        ///< trace at which the EKF score hits 0
  double stale_correction_limit{8.0}; ///< seconds without any correction

  // State thresholds on the fused score.
  double th_excellent{0.85};
  double th_healthy{0.65};
  double th_degraded{0.45};
  double th_critical{0.25};

  // Temporal smoothing (seconds). Prevents chattering between states.
  double filter_tau{0.6};
  // Hysteresis applied when recovering upward.
  double hysteresis{0.05};
};

class LocalizationHealthSupervisor
{
public:
  LocalizationHealthSupervisor() = default;
  explicit LocalizationHealthSupervisor(const HealthConfig & cfg)
  : cfg_(cfg) {}

  void setConfig(const HealthConfig & cfg) {cfg_ = cfg;}
  const HealthConfig & config() const {return cfg_;}

  void reset()
  {
    filtered_ = 1.0;
    initialised_ = false;
    state_ = HealthState::EXCELLENT;
  }

  HealthReport update(const LocalizationSignals & sig, double dt)
  {
    HealthReport rep;

    // --- Normalise each signal into [0,1] ----------------------------------
    rep.s_lidar = clamp01(sig.lidar_match_score / std::max(1e-3, cfg_.lidar_good_score)) *
      clamp01(sig.lidar_valid_ratio / 0.5);
    rep.s_lidar = clamp01(rep.s_lidar);

    rep.s_imu = clamp01(1.0 - sig.imu_innovation / std::max(1e-3, cfg_.imu_innovation_limit));

    if (!sig.gnss_expected) {
      rep.s_gnss = 1.0;   // indoor profile: GNSS is simply not part of the budget
    } else if (!sig.gnss_available) {
      rep.s_gnss = 0.0;
    } else {
      rep.s_gnss = clamp01(1.0 - sig.gnss_covariance / std::max(1e-3, cfg_.gnss_cov_limit));
    }

    rep.s_slip = clamp01(1.0 - sig.wheel_slip);

    rep.s_cov = clamp01(1.0 - sig.pose_covariance_trace /
        std::max(1e-3, cfg_.cov_trace_limit));

    rep.s_map = clamp01(0.5 * sig.map_consistency + 0.5 * sig.loop_closure_quality);

    // --- Weighted fusion ----------------------------------------------------
    double w_gnss = sig.gnss_expected ? cfg_.w_gnss : 0.0;
    double wsum = cfg_.w_lidar + cfg_.w_imu + w_gnss + cfg_.w_slip + cfg_.w_cov + cfg_.w_map;
    if (wsum < 1e-6) {wsum = 1.0;}

    double raw =
      (cfg_.w_lidar * rep.s_lidar +
      cfg_.w_imu * rep.s_imu +
      w_gnss * rep.s_gnss +
      cfg_.w_slip * rep.s_slip +
      cfg_.w_cov * rep.s_cov +
      cfg_.w_map * rep.s_map) / wsum;

    // A stale estimator decays the score regardless of the instantaneous mix:
    // "no correction for N seconds" is itself evidence of trouble.
    if (sig.seconds_since_correction > cfg_.stale_correction_limit) {
      const double over = sig.seconds_since_correction - cfg_.stale_correction_limit;
      raw *= clamp01(1.0 - over / std::max(1e-3, cfg_.stale_correction_limit));
    }

    // A single catastrophic modality must be able to dominate the average --
    // otherwise good odometry masks a dead LiDAR. This is the "veto" term.
    const double veto = std::min({rep.s_lidar, rep.s_cov});
    raw = std::min(raw, 0.35 + 0.65 * veto);

    raw = clamp01(raw);

    // --- Temporal smoothing --------------------------------------------------
    if (!initialised_) {
      filtered_ = raw;
      initialised_ = true;
    } else {
      // Degradation is applied fast, recovery slow: we would rather stop
      // early and resume late than drive fast on a stale belief.
      const double tau = (raw < filtered_) ? cfg_.filter_tau * 0.35 : cfg_.filter_tau;
      const double alpha = (dt > 0.0) ? std::min(1.0, dt / std::max(1e-3, tau)) : 1.0;
      filtered_ += alpha * (raw - filtered_);
    }
    rep.score = clamp01(filtered_);

    // --- State with hysteresis -----------------------------------------------
    rep.state = classify(rep.score);
    state_ = rep.state;

    // --- Behavioural envelope ------------------------------------------------
    rep.action = actionFor(rep.state, rep.score);
    rep.reason = explain(rep, sig);
    return rep;
  }

  HealthState state() const {return state_;}
  double score() const {return filtered_;}

private:
  static double clamp01(double v) {return std::max(0.0, std::min(1.0, v));}

  HealthState classify(double score) const
  {
    // Apply hysteresis: to move to a *better* state the score must exceed the
    // threshold by cfg_.hysteresis.
    const double h = cfg_.hysteresis;
    auto up = [&](double th) {return th + h;};

    switch (state_) {
      case HealthState::EXCELLENT:
        if (score < cfg_.th_excellent) {return classifyDown(score);}
        return HealthState::EXCELLENT;
      default:
        break;
    }
    if (score >= up(cfg_.th_excellent)) {return HealthState::EXCELLENT;}
    if (score >= up(cfg_.th_healthy)) {return HealthState::HEALTHY;}
    if (score >= up(cfg_.th_degraded)) {return HealthState::DEGRADED;}
    if (score >= up(cfg_.th_critical)) {return HealthState::CRITICAL;}
    return classifyDown(score);
  }

  HealthState classifyDown(double score) const
  {
    if (score >= cfg_.th_excellent) {return HealthState::EXCELLENT;}
    if (score >= cfg_.th_healthy) {return HealthState::HEALTHY;}
    if (score >= cfg_.th_degraded) {return HealthState::DEGRADED;}
    if (score >= cfg_.th_critical) {return HealthState::CRITICAL;}
    return HealthState::LOST;
  }

  static HealthAction actionFor(HealthState s, double score)
  {
    HealthAction a;
    switch (s) {
      case HealthState::EXCELLENT:
        a.speed_scale = 1.0;
        break;
      case HealthState::HEALTHY:
        a.speed_scale = 0.85;
        break;
      case HealthState::DEGRADED:
        // Slow down proportionally; keep working.
        a.speed_scale = 0.35 + 0.30 * score;
        break;
      case HealthState::CRITICAL:
        a.speed_scale = 0.0;
        a.pause_mission = true;
        a.trigger_relocalization = true;
        break;
      case HealthState::LOST:
        a.speed_scale = 0.0;
        a.pause_mission = true;
        a.trigger_relocalization = true;
        a.safe_stop = true;
        a.request_assistance = true;
        break;
    }
    return a;
  }

  static std::string explain(const HealthReport & rep, const LocalizationSignals & sig)
  {
    struct Item {double v; const char * name;};
    const Item items[] = {
      {rep.s_lidar, "lidar registration"},
      {rep.s_imu, "imu innovation"},
      {rep.s_gnss, "gnss quality"},
      {rep.s_slip, "wheel slip"},
      {rep.s_cov, "pose covariance"},
      {rep.s_map, "map consistency"}
    };
    const Item * worst = &items[0];
    for (const auto & it : items) {
      if (it.v < worst->v) {worst = &it;}
    }
    if (worst->v > 0.85) {return "nominal";}
    std::string s = "limited by ";
    s += worst->name;
    if (sig.gnss_expected && !sig.gnss_available) {s += " (gnss outage)";}
    return s;
  }

  HealthConfig cfg_;
  double filtered_{1.0};
  bool initialised_{false};
  HealthState state_{HealthState::EXCELLENT};
};

}  // namespace ira_core

#endif  // IRA_CORE__LOCALIZATION_HEALTH_HPP_
