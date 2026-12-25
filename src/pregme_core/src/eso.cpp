#include "pregme_core/eso.hpp"

#include <cmath>

#include "pregme_core/variable_gain.hpp"

namespace pregme
{
namespace
{

[[nodiscard]] bool finite_vector(const Vector3d & value) noexcept
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

[[nodiscard]] double derivative(
  const double state, const double held_y, const double held_u,
  const double alpha, const double epsilon, const double w, const double d) noexcept
{
  // 冻结运算顺序：先乘 alpha，再除 epsilon，最后加已知输入。
  return alpha * variable_gain(held_y - state, w, d) / epsilon + held_u;
}

}  // namespace

const char * to_string(const EsoStatus status) noexcept
{
  switch (status) {
    case EsoStatus::Initialized: return "initialized";
    case EsoStatus::Integrated: return "integrated";
    case EsoStatus::Duplicate: return "duplicate";
    case EsoStatus::InvalidZeroTimestamp: return "invalid_zero_timestamp";
    case EsoStatus::TimestampRegression: return "timestamp_regression";
    case EsoStatus::DtOutOfRange: return "dt_out_of_range";
    case EsoStatus::NonfiniteInput: return "nonfinite_input";
    case EsoStatus::NeedsReset: return "needs_reset";
    case EsoStatus::InvalidConfiguration: return "invalid_configuration";
  }
  return "invalid_configuration";
}

bool is_valid(const EsoConfig & config) noexcept
{
  if (!finite_vector(config.alpha) || !finite_vector(config.epsilon) ||
    !std::isfinite(config.w) || !std::isfinite(config.d) ||
    !std::isfinite(config.minimum_period_s) || !std::isfinite(config.maximum_period_s) ||
    config.w <= 0.0 || config.d < 0.0 || config.minimum_period_s <= 0.0 ||
    config.maximum_period_s <= config.minimum_period_s)
  {
    return false;
  }
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    if (config.alpha[axis] <= 0.0 || config.epsilon[axis] <= 0.0 ||
      config.epsilon[axis] >= 1.0)
    {
      return false;
    }
  }
  return true;
}

bool variable_gain_eso_rk4_step(
  const EsoConfig & config, const Vector3d & h, const Vector3d & held_y,
  const Vector3d & held_u, const double dt, Vector3d & next_h) noexcept
{
  if (!is_valid(config) || !finite_vector(h) || !finite_vector(held_y) ||
    !finite_vector(held_u) || !std::isfinite(dt) || dt <= 0.0)
  {
    return false;
  }

  Vector3d candidate{};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    const double k1 = derivative(
      h[axis], held_y[axis], held_u[axis], config.alpha[axis], config.epsilon[axis],
      config.w, config.d);
    const double k2 = derivative(
      h[axis] + 0.5 * dt * k1, held_y[axis], held_u[axis], config.alpha[axis],
      config.epsilon[axis], config.w, config.d);
    const double k3 = derivative(
      h[axis] + 0.5 * dt * k2, held_y[axis], held_u[axis], config.alpha[axis],
      config.epsilon[axis], config.w, config.d);
    const double k4 = derivative(
      h[axis] + dt * k3, held_y[axis], held_u[axis], config.alpha[axis],
      config.epsilon[axis], config.w, config.d);
    candidate[axis] = h[axis] + dt * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
  }
  if (!finite_vector(candidate)) {
    return false;
  }
  next_h = candidate;
  return true;
}

bool variable_gain_eso_estimate(
  const EsoConfig & config, const Vector3d & h, const Vector3d & y,
  EsoEstimate & estimate) noexcept
{
  if (!is_valid(config) || !finite_vector(h) || !finite_vector(y)) {
    return false;
  }

  EsoEstimate candidate{};
  candidate.h = h;
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    candidate.innovation[axis] = y[axis] - h[axis];
    candidate.disturbance_hat[axis] =
      config.alpha[axis] * variable_gain(candidate.innovation[axis], config.w, config.d) /
      config.epsilon[axis];
  }
  if (!finite_vector(candidate.innovation) || !finite_vector(candidate.disturbance_hat)) {
    return false;
  }
  estimate = candidate;
  return true;
}

VariableGainEso::VariableGainEso(const EsoConfig & config) noexcept
: config_(config), configuration_valid_(is_valid(config))
{
  reset();
}

void VariableGainEso::reset() noexcept
{
  cached_estimate_ = {};
  held_y_ = {};
  held_u_ = {};
  last_timestamp_us_ = 0;
  initialized_ = false;
  needs_reset_ = false;
}

EsoUpdate VariableGainEso::fault(const EsoStatus status) noexcept
{
  cached_estimate_ = {};
  held_y_ = {};
  held_u_ = {};
  last_timestamp_us_ = 0;
  initialized_ = false;
  needs_reset_ = true;
  return EsoUpdate{status, {}, false, false};
}

EsoUpdate VariableGainEso::update(
  const Vector3d & y, const Vector3d & u, const std::uint64_t timestamp_us,
  const bool input_for_elapsed_interval) noexcept
{
  if (!configuration_valid_) {
    return EsoUpdate{EsoStatus::InvalidConfiguration, {}, false, false};
  }
  if (needs_reset_) {
    return EsoUpdate{EsoStatus::NeedsReset, {}, false, false};
  }
  if (timestamp_us == 0) {
    return fault(EsoStatus::InvalidZeroTimestamp);
  }

  double dt = 0.0;
  if (initialized_) {
    if (timestamp_us < last_timestamp_us_) {
      return fault(EsoStatus::TimestampRegression);
    }
    // 重复时间戳不消费载荷，因此必须在载荷有限性检查之前返回。
    if (timestamp_us == last_timestamp_us_) {
      return EsoUpdate{EsoStatus::Duplicate, cached_estimate_, true, false};
    }
    dt = static_cast<double>(timestamp_us - last_timestamp_us_) / 1000000.0;
    if (dt < config_.minimum_period_s || dt > config_.maximum_period_s) {
      return fault(EsoStatus::DtOutOfRange);
    }
  }

  if (!finite_vector(y) || !finite_vector(u)) {
    return fault(EsoStatus::NonfiniteInput);
  }

  if (!initialized_) {
    cached_estimate_.h = y;
    cached_estimate_.innovation = {};
    cached_estimate_.disturbance_hat = {};
    held_y_ = y;
    held_u_ = u;
    last_timestamp_us_ = timestamp_us;
    initialized_ = true;
    return EsoUpdate{EsoStatus::Initialized, cached_estimate_, true, false};
  }

  Vector3d next_h{};
  EsoEstimate next_estimate{};
  if (!variable_gain_eso_rk4_step(
      config_, cached_estimate_.h, held_y_, input_for_elapsed_interval ? u : held_u_, dt, next_h) ||
    !variable_gain_eso_estimate(config_, next_h, y, next_estimate))
  {
    return fault(EsoStatus::NonfiniteInput);
  }

  cached_estimate_ = next_estimate;
  held_y_ = y;
  held_u_ = u;
  last_timestamp_us_ = timestamp_us;
  return EsoUpdate{EsoStatus::Integrated, cached_estimate_, true, true};
}

EsoUpdate VariableGainEso::update_interval(
  const Vector3d & y, const std::uint64_t timestamp_us,
  const EsoInputSegment * segments, const std::size_t count) noexcept
{
  // 锁存、零时间戳、倒退和重复的判定与普通更新一致，不消费区间载荷。
  if (!configuration_valid_ || needs_reset_ || timestamp_us <= last_timestamp_us_) {
    return update(y, {}, timestamp_us);
  }
  if (!segments || count == 0) {
    return fault(EsoStatus::NonfiniteInput);
  }
  if (!initialized_) {
    if (count != 1 || segments[0].end_us != timestamp_us) {
      return fault(EsoStatus::NonfiniteInput);
    }
    return update(y, segments[0].input, timestamp_us);
  }
  const double dt = static_cast<double>(timestamp_us - last_timestamp_us_) / 1000000.0;
  if (dt < config_.minimum_period_s || dt > config_.maximum_period_s) {
    return fault(EsoStatus::DtOutOfRange);
  }
  if (!finite_vector(y) || count > timestamp_us - last_timestamp_us_) {
    return fault(EsoStatus::NonfiniteInput);
  }
  auto cursor = last_timestamp_us_;
  auto h = cached_estimate_.h;
  for (std::size_t i = 0; i < count; ++i) {
    const auto & s = segments[i];
    if (s.end_us <= cursor || s.end_us > timestamp_us) {
      return fault(EsoStatus::NonfiniteInput);
    }
    const double segment_dt = static_cast<double>(s.end_us - cursor) / 1000000.0;
    if (!variable_gain_eso_rk4_step(config_, h, held_y_, s.input, segment_dt, h)) {
      return fault(EsoStatus::NonfiniteInput);
    }
    cursor = s.end_us;
  }
  if (cursor != timestamp_us || !variable_gain_eso_estimate(config_, h, y, cached_estimate_)) {
    return fault(EsoStatus::NonfiniteInput);
  }
  held_y_ = y;
  held_u_ = segments[count - 1].input;
  last_timestamp_us_ = timestamp_us;
  return EsoUpdate{EsoStatus::Integrated, cached_estimate_, true, true};
}

}  // namespace pregme
