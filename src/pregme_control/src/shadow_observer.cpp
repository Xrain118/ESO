#include "pregme_control/shadow_observer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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
: config_(config), config_valid_(is_valid(config)),
  position_{pregme::VariableGainEso(config.position)},
  attitude_{pregme::VariableGainEso(config.attitude)}
{
  if (config.tri_position) {segments_.emplace(*config.tri_position);}
}

void ShadowObserver::Channel::reset(pregme::EsoStatus reason) noexcept
{
  observer.reset();
  estimate = {};
  estimate.update.status = reason;
  last_observation_receipt = 0;
  oldest_input_receipt = 0;
}

void ShadowObserver::reset() noexcept
{
  // 只有完整重置才清除两个采样时钟的高水位。单通道失效后不能重放旧测量。
  if (segments_) {segments_->reset();}
  references_.clear();
  tracking_.reset();
  consumed_reference_ = 0;
  position_.samples.reset();
  attitude_.samples.reset();
  position_.reset();
  attitude_.reset();
  orientation_.clear();
  thrust_.clear();
  torque_.clear();
}

template<std::size_t N>
void ShadowObserver::record(
  History<std::array<float, N>> & history, Channel & channel,
  const std::array<float, N> & value, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (stamp != 0 && stamp == history.latest_sample()) {
    return;
  }
  if (stamp == 0 || stamp < history.latest_sample()) {
    history.clear();
    invalidate(channel, stamp == 0 ? pregme::EsoStatus::InvalidZeroTimestamp :
      pregme::EsoStatus::TimestampRegression);
    return;
  }
  if (received <= 0 || received < history.latest_receipt()) {
    history.clear();
    invalidate(channel, pregme::EsoStatus::NeedsReset);
    return;
  }
  for (const auto component : value) {
    if (!std::isfinite(component)) {
      history.clear();
      invalidate(channel, pregme::EsoStatus::NonfiniteInput);
      return;
    }
  }
  history.record(value, stamp, received);
}

void ShadowObserver::record_attitude(
  const std::array<float, 4> & q, std::uint64_t stamp, std::int64_t received) noexcept
{
  record(orientation_, position_, q, stamp, received);
}

void ShadowObserver::record_thrust(
  const std::array<float, 3> & thrust, std::uint64_t stamp, std::int64_t received) noexcept
{
  record(thrust_, position_, thrust, stamp, received);
}

void ShadowObserver::record_torque(
  const std::array<float, 3> & torque, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (segments_) {
    record(torque_, position_, torque, stamp, received);
    return;
  }
  record(torque_, attitude_, torque, stamp, received);
}

bool ShadowObserver::accept(
  Channel & channel, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (!config_valid_) {
    invalidate(channel, pregme::EsoStatus::InvalidConfiguration);
    return false;
  }
  const auto result = channel.samples.observe(stamp);
  if (result == pregme::TimestampResult::Duplicate) {
    return false;
  }
  if (!pregme::timestamp_is_new(result)) {
    invalidate(channel, stamp == 0 ? pregme::EsoStatus::InvalidZeroTimestamp :
      pregme::EsoStatus::TimestampRegression);
    return false;
  }
  if (received <= 0 || received < channel.last_observation_receipt) {
    invalidate(channel, pregme::EsoStatus::NeedsReset);
    return false;
  }
  // 定时器两次检查之间也可能发生断流。过期后本次测量只能重新初始化。
  expire(channel, received);
  return true;
}

namespace
{
pregme::Vector3d widen(const std::array<float, 3> & v) noexcept
{
  return {v[0], v[1], v[2]};
}

bool fits_status(const pregme::Vector3d & v) noexcept
{
  return std::all_of(v.begin(), v.end(), [](double x) {
    return std::abs(x) <= std::numeric_limits<float>::max();
  });
}
}  // namespace

void ShadowObserver::record_reference(const pregme::InputState & state, std::int64_t received) noexcept
{
  if (!segments_) {return;}
  const pregme::PositionReference ref{
    widen(state.reference_position_ned), widen(state.reference_velocity_ned),
    widen(state.reference_acceleration_ned), state.reference_yaw_ned, state.reference_yawspeed_ned,
    state.reference_timestamp_us};
  references_.record(ref, ref.timestamp_us, received);
}

std::uint32_t ShadowObserver::observe_position(
  const pregme::InputState & state, std::int64_t received) noexcept
{
  using pregme::EsoStatus;
  using pregme::TriSegmentStatus;
  const auto s = state.local_position_timestamp_sample_us;
  if (!segments_) {
    position_sample(state.velocity_ned, s, received);
    return pregme::FaultNone;
  }
  if (!accept(position_, s, received)) {
    return position_.estimate.update.valid ? pregme::FaultNone : pregme::FaultObserverTiming;
  }
  // 三路分别向过去匹配，绝不以未来值补齐。重复 T 不刷新缓存寿命。
  const auto aligned = [&](const auto & history) {
      return history.aligned(s, received, config_.match_tolerance_us, config_.input_timeout_ns);
    };
  const auto * ref = aligned(references_);
  const auto * thrust = aligned(thrust_);
  const auto * torque = aligned(torque_);
  if (!ref || !thrust || !torque) {
    invalidate_position(EsoStatus::NeedsReset);
    return pregme::FaultObserverTiming;
  }
  if (ref->sample <= consumed_reference_) {return pregme::FaultNone;}
  consumed_reference_ = ref->sample;
  const auto result = segments_->update({s, ref->value, widen(state.position_ned),
      widen(state.velocity_ned), widen(thrust->value), widen(torque->value)});
  if (!result.values) {
    const bool dt = result.status == TriSegmentStatus::DtOutOfRange;
    invalidate_position(dt ? EsoStatus::DtOutOfRange : EsoStatus::NeedsReset);
    if (dt) {return pregme::FaultObserverTiming;}
    if (result.status == TriSegmentStatus::OutsideEnvelope) {return pregme::FaultPositionEnvelope;}
    return pregme::FaultControlComputation;
  }
  const auto & v = *result.values;
  const auto & estimate = v.estimate;
  if (!fits_status(estimate.h) || !fits_status(estimate.innovation) ||
    !fits_status(estimate.disturbance_hat) || !fits_status(v.tracking.t_ned_n))
  {
    invalidate_position(EsoStatus::NonfiniteInput);
    return pregme::FaultNonFinite;
  }
  const bool integrated = result.status == TriSegmentStatus::Integrated;
  const auto previous = position_.estimate.timestamp_sample_us;
  position_.estimate = {
    {integrated ? EsoStatus::Integrated : EsoStatus::Initialized, estimate, true, integrated},
    s, integrated ? static_cast<double>(s - previous) / 1e6 : 0.0, thrust->sample, 0};
  position_.last_observation_receipt = received;
  position_.oldest_input_receipt = std::min({ref->receipt, thrust->receipt, torque->receipt});
  tracking_ = v;
  if (integrated) {++update_count_;}
  return pregme::FaultNone;
}

void ShadowObserver::position_sample(
  const std::array<float, 3> & velocity, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (segments_ || !accept(position_, stamp, received)) {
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
  update(position_, velocity, *input, stamp, received,
    std::min(rotation->receipt, thrust->receipt), thrust->sample, rotation->sample);
}

void ShadowObserver::attitude_sample(
  const std::array<float, 3> & omega, std::uint64_t stamp, std::int64_t received) noexcept
{
  if (segments_) {return;}
  if (!accept(attitude_, stamp, received)) {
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
  update(attitude_, omega, *input, stamp, received, torque->receipt, torque->sample);
}

void ShadowObserver::update(
  Channel & channel, const std::array<float, 3> & observation,
  const pregme::Vector3d & input, std::uint64_t stamp, std::int64_t received,
  std::int64_t oldest_input_receipt, std::uint64_t actuation_stamp,
  std::uint64_t orientation_stamp) noexcept
{
  const auto previous = channel.estimate.timestamp_sample_us;
  const auto update_result = channel.observer.update(
    {observation[0], observation[1], observation[2]}, input, stamp);
  if (!update_result.valid) {
    invalidate(channel, update_result.status);
    return;
  }
  // 内核使用 double，状态接口使用 float32。转换前拒绝溢出的估计。
  const auto & value = update_result.estimate;
  if (!fits_status(value.h) || !fits_status(value.innovation) || !fits_status(value.disturbance_hat)) {
    invalidate(channel, pregme::EsoStatus::NonfiniteInput);
    return;
  }
  channel.last_observation_receipt = received;
  channel.oldest_input_receipt = oldest_input_receipt;
  channel.estimate = {
    update_result, stamp,
    update_result.integrated ? static_cast<double>(stamp - previous) / 1000000.0 : 0.0,
    actuation_stamp, orientation_stamp};
  if (update_result.integrated) {
    ++update_count_;
  }
}

void ShadowObserver::invalidate(Channel & channel, pregme::EsoStatus reason) noexcept
{
  if (&channel == &position_ && segments_) {
    segments_->reset();
    tracking_.reset();
  }
  if (channel.estimate.update.valid ||
    (reason != pregme::EsoStatus::NeedsReset && channel.estimate.update.status != reason))
  {
    ++fault_count_;
  } else if (reason == pregme::EsoStatus::NeedsReset && !channel.estimate.update.valid) {
    // 链路持续无效时保留首次故障原因，直至下一次初始化。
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

void ShadowObserver::expire(Channel & channel, std::int64_t now) noexcept
{
  // 只检查本拍实际采用的输入，不能用后续或未来指令的接收时间延长旧估计寿命。
  if (channel.estimate.update.valid &&
    (now < channel.last_observation_receipt ||
    now - channel.oldest_input_receipt > config_.input_timeout_ns))
  {
    invalidate(channel, pregme::EsoStatus::NeedsReset);
  }
}

void ShadowObserver::expire(std::int64_t now) noexcept
{
  expire(position_, now);
  expire(attitude_, now);
}

}  // namespace pregme_control
