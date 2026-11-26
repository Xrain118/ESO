#include "pregme_control/shadow_observer.hpp"

namespace pregme_control
{

bool is_valid(const ShadowConfig & config) noexcept
{
  return pregme::is_valid(config.calibration) && pregme::is_valid(config.position) &&
         pregme::is_valid(config.attitude) && config.match_tolerance_us > 0 &&
         config.input_timeout_ns > 0 &&
         config.match_tolerance_us <= static_cast<std::uint64_t>(config.input_timeout_ns / 1000);
}

ShadowObserver::ShadowObserver(const ShadowConfig & config) noexcept
: config_(config), position_{pregme::VariableGainEso(config.position)},
  attitude_{pregme::VariableGainEso(config.attitude)}
{
}

void ShadowObserver::Channel::reset(pregme::EsoStatus reason) noexcept
{
  observer.reset();
  estimate = {};
  estimate.update.status = reason;
  last_observation_receipt = 0;
}

void ShadowObserver::reset() noexcept
{
  position_.reset();
  attitude_.reset();
  orientation_.clear();
  thrust_.clear();
  torque_.clear();
}

void ShadowObserver::record_attitude(
  const std::array<float, 4> & q, std::uint64_t stamp, std::int64_t received) noexcept
{
  orientation_.record(q, stamp, received);
}

void ShadowObserver::record_thrust(
  const std::array<float, 3> & thrust, std::uint64_t stamp, std::int64_t received) noexcept
{
  thrust_.record(thrust, stamp, received);
}

void ShadowObserver::record_torque(
  const std::array<float, 3> & torque, std::uint64_t stamp, std::int64_t received) noexcept
{
  torque_.record(torque, stamp, received);
}

void ShadowObserver::position_sample(
  const std::array<float, 3> & velocity, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (stamp != 0 && stamp == position_.estimate.timestamp_sample_us) {
    return;
  }
  const auto * rotation = orientation_.aligned(
    stamp, received, config_.match_tolerance_us, config_.input_timeout_ns);
  const auto * thrust = thrust_.aligned(
    stamp, received, config_.match_tolerance_us, config_.input_timeout_ns);
  if (!rotation || !thrust) {
    invalidate_position(pregme::EsoStatus::NeedsReset);
    return;
  }
  const auto input = pregme::position_known_input(config_.calibration, rotation->value, thrust->value);
  if (!input) {
    invalidate_position(pregme::EsoStatus::NonfiniteInput);
    return;
  }
  update(position_, velocity, *input, stamp, thrust->sample, rotation->sample);
  position_.last_observation_receipt = received;
}

void ShadowObserver::attitude_sample(
  const std::array<float, 3> & omega, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (stamp != 0 && stamp == attitude_.estimate.timestamp_sample_us) {
    return;
  }
  const auto * torque = torque_.aligned(
    stamp, received, config_.match_tolerance_us, config_.input_timeout_ns);
  if (!torque) {
    invalidate_attitude(pregme::EsoStatus::NeedsReset);
    return;
  }
  const auto input = pregme::attitude_known_input(config_.calibration, omega, torque->value);
  if (!input) {
    invalidate_attitude(pregme::EsoStatus::NonfiniteInput);
    return;
  }
  update(attitude_, omega, *input, stamp, torque->sample);
  attitude_.last_observation_receipt = received;
}

void ShadowObserver::update(
  Channel & channel, const std::array<float, 3> & observation,
  const pregme::Vector3d & input, std::uint64_t stamp, std::uint64_t actuation_stamp,
  std::uint64_t orientation_stamp) noexcept
{
  const auto previous = channel.estimate.timestamp_sample_us;
  const auto update_result = channel.observer.update(
    {observation[0], observation[1], observation[2]}, input, stamp);
  if (update_result.status == pregme::EsoStatus::Duplicate) {
    return;
  }
  if (!update_result.valid) {
    invalidate(channel, update_result.status);
    return;
  }
  channel.estimate = {
    update_result, stamp, update_result.integrated ? (stamp - previous) * 1e-6 : 0.0,
    actuation_stamp, orientation_stamp};
  if (update_result.integrated) {
    ++update_count_;
  }
}

void ShadowObserver::invalidate(Channel & channel, pregme::EsoStatus reason) noexcept
{
  if (channel.estimate.update.valid ||
    (reason != pregme::EsoStatus::NeedsReset && channel.estimate.update.status != reason))
  {
    ++fault_count_;
  } else if (reason == pregme::EsoStatus::NeedsReset && !channel.estimate.update.valid) {
    // Keep the original cause visible until a new sample initializes the channel.
    return;
  }
  channel.reset(reason);
}

void ShadowObserver::invalidate_position(pregme::EsoStatus reason) noexcept
{
  invalidate(position_, reason);
}

void ShadowObserver::invalidate_attitude(pregme::EsoStatus reason) noexcept
{
  invalidate(attitude_, reason);
}

void ShadowObserver::clear_orientation(pregme::EsoStatus reason) noexcept
{
  orientation_.clear();
  invalidate_position(reason);
}

void ShadowObserver::clear_thrust(pregme::EsoStatus reason) noexcept
{
  thrust_.clear();
  invalidate_position(reason);
}

void ShadowObserver::clear_torque(pregme::EsoStatus reason) noexcept
{
  torque_.clear();
  invalidate_attitude(reason);
}

void ShadowObserver::expire(std::int64_t now) noexcept
{
  const auto stale = [this, now](std::int64_t receipt) {
      return receipt <= 0 || now - receipt > config_.input_timeout_ns;
    };
  if (stale(position_.last_observation_receipt) ||
    stale(orientation_.latest_receipt()) || stale(thrust_.latest_receipt()))
  {
    invalidate_position(pregme::EsoStatus::NeedsReset);
  }
  if (stale(attitude_.last_observation_receipt) || stale(torque_.latest_receipt())) {
    invalidate_attitude(pregme::EsoStatus::NeedsReset);
  }
}

}  // namespace pregme_control
