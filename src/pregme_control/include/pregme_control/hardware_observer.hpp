#pragma once

#include <cmath>
#include <limits>
#include "pregme_control/shadow_observer.hpp"
#include "pregme_control/source_time_guard.hpp"

namespace pregme_control
{
// A verified entry carries its own remaining age budget, independent of newer
// messages on that stream. The caller resets the whole object on gate loss.
struct ObservationClock {
  std::int64_t wall, steady;  // microseconds
  bool current(const SourceSampleTime & t) const {return t.current(wall, steady);}
};

class HardwareObserver
{
  using Vec = std::array<float, 3>;
  using Quat = std::array<float, 4>;
  template<typename T>
  struct Sample {T payload; SourceSampleTime time;};
  template<typename T>
  using History = pregme::SampleHistory<Sample<T>>;

  struct Channel {
    pregme::VariableGainEso eso;
    ShadowEstimate result{};
    SourceSampleTime measurement{}, wrench{}, rotation{};

    bool current(ObservationClock now) const
    {
      return !result.update.valid || (now.current(measurement) && now.current(wrench) &&
             (!rotation.stamp || now.current(rotation)));
    }

    bool update(
      const Vec & y, const std::optional<pregme::Vector3d> & input,
      SourceSampleTime sample, SourceSampleTime actuation, SourceSampleTime orientation = {})
    {
      if (!input) {return false;}
      const auto u = eso.update({y[0], y[1], y[2]}, *input, sample.stamp);
      if (!u.valid) {return false;}
      for (const auto & vector : {u.estimate.h, u.estimate.innovation, u.estimate.disturbance_hat}) {
        for (double x : vector) {
          if (!std::isfinite(x) || std::abs(x) > std::numeric_limits<float>::max()) {return false;}
        }
      }
      result = {u, sample.stamp, u.integrated ? (sample.stamp - measurement.stamp) * 1e-6 : 0,
        actuation.stamp, orientation.stamp};
      measurement = sample;
      wrench = actuation;
      rotation = orientation;
      return true;
    }
  };

public:
  explicit HardwareObserver(const ShadowConfig & config)
  : config_(config), position_{pregme::VariableGainEso(config.position)},
    attitude_{pregme::VariableGainEso(config.attitude)} {}

  void reset()
  {
    position_ = Channel{pregme::VariableGainEso(config_.position)};
    attitude_ = Channel{pregme::VariableGainEso(config_.attitude)};
    rotation_.clear();
    thrust_.clear();
    torque_.clear();
  }

  bool current(ObservationClock now) const
  {
    return position_.current(now) && attitude_.current(now);
  }
  const ShadowEstimate & position() const {return position_.result;}
  const ShadowEstimate & attitude() const {return attitude_.result;}

  void rotation(Quat q, SourceSampleTime t) {rotation_.record({q, t}, t.stamp);}
  void thrust(Vec v, SourceSampleTime t) {thrust_.record({v, t}, t.stamp);}
  void torque(Vec v, SourceSampleTime t) {torque_.record({v, t}, t.stamp);}

  // Check both the newly selected pair and the previous y/u held by RK4.
  // On any failure the caller must discard both channels and all histories.
  bool velocity(Vec y, SourceSampleTime t, ObservationClock now)
  {
    auto q = rotation_.aligned(t.stamp, config_.match_tolerance_us);
    auto f = thrust_.aligned(t.stamp, config_.match_tolerance_us);
    return current(now) && now.current(t) && q && f && now.current(q->value.time) &&
           now.current(f->value.time) && position_.update(y, pregme::position_known_input(
      config_.calibration, q->value.payload, f->value.payload), t, f->value.time, q->value.time);
  }

  bool omega(Vec y, SourceSampleTime t, ObservationClock now)
  {
    auto tau = torque_.aligned(t.stamp, config_.match_tolerance_us);
    return current(now) && now.current(t) && tau && now.current(tau->value.time) &&
           attitude_.update(y, pregme::attitude_known_input(
      config_.calibration, y, tau->value.payload), t, tau->value.time);
  }

private:
  ShadowConfig config_;
  Channel position_, attitude_;
  History<Quat> rotation_;
  History<Vec> thrust_, torque_;
};
}  // namespace pregme_control
