#include "pregme_core/tri_math.hpp"
#include "pregme_core/tri_scales.hpp"

#include <cmath>

namespace pregme
{
namespace
{
bool finite(const Vector3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool positive(const Vector3d & v)
{
  return finite(v) && v[0] > 0 && v[1] > 0 && v[2] > 0;
}

Vector3d difference(const Vector3d & a, const Vector3d & b)
{
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
}  // namespace

std::optional<PerformanceSample> evaluate_performance(
  const EnvelopeParameters & limits, const Vector3d & c, const Vector3d & error0,
  const Vector3d & rate0, double elapsed_s) noexcept
{
  const PresetTrajectoryParameters params{error0, rate0, limits.l, c};
  PerformanceSample result{};
  if (!envelope(limits, elapsed_s, result.rho) ||
    !preset_trajectory(params, elapsed_s, result.preset.beta) ||
    !preset_trajectory_dot(params, elapsed_s, result.preset.beta_dot) ||
    !preset_trajectory_ddot(params, elapsed_s, result.preset.beta_ddot))
  {
    return std::nullopt;
  }
  return result;
}

std::optional<TriKnownInput> tri_native_inputs(
  const Vector3d & thrust_ned, const Vector3d & torque_frd) noexcept
{
  if (!finite(thrust_ned) || !finite(torque_frd)) {return std::nullopt;}
  TriKnownInput result{};
  for (std::size_t i = 0; i < 3; ++i) {
    if (std::abs(thrust_ned[i]) > 1 || std::abs(torque_frd[i]) > 1) {return std::nullopt;}
    result.acceleration_ned_m_s2[i] = tri::accel_scale * thrust_ned[i];
    result.torque_frd_nm[i] = tri::torque_scale[i] * torque_frd[i];
  }
  auto & down = result.acceleration_ned_m_s2[2];
  down = 9.80665 + (down > 0.0 ? 0.0 : down);
  return result;
}

TriPositionSegments::TriPositionSegments(const TriPositionConfig & config) noexcept
: config_(config), eso_(config.eso) {}

void TriPositionSegments::reset() noexcept
{
  last_s_ = last_t_ = start_ = 0;
  error0_ = rate0_ = {};
  eso_.reset();
}

TriPositionUpdate TriPositionSegments::stop(TriSegmentStatus status) noexcept
{
  eso_.reset();
  start_ = 0;
  error0_ = rate0_ = {};
  return {status, std::nullopt};
}

TriPositionUpdate TriPositionSegments::update(const TriPositionSample & sample) noexcept
{
  using Status = TriSegmentStatus;
  const auto & ref = sample.reference;
  const auto s = sample.timestamp_sample_us;
  const auto t = ref.timestamp_us;
  if (!eso_.configuration_valid() || !is_valid(config_.envelope) || !positive(config_.c) ||
    !positive(config_.gains.gain) || !positive(config_.gains.lambda) ||
    !std::isfinite(config_.mass_kg) || config_.mass_kg <= 0)
  {
    return stop(Status::InvalidConfiguration);
  }
  if (!s || !t) {return stop(Status::InvalidTimestamp);}
  if (s < last_s_ || t < last_t_) {return stop(Status::TimestampRegression);}
  if (s == last_s_ || t == last_t_) {return {Status::Duplicate, std::nullopt};}
  last_s_ = s;
  last_t_ = t;
  const auto kind = classify_tri_reference(ref);
  if (kind == TriReferenceKind::HorizontalPositionUnset) {
    return stop(Status::HorizontalPositionUnset);
  }
  if (kind != TriReferenceKind::Complete) {return stop(Status::InvalidReference);}

  const auto input = tri_native_inputs(sample.thrust_ned, sample.torque_frd);
  if (!input || !finite(sample.position_ned_m) || !finite(sample.velocity_ned_m_s)) {
    return stop(Status::InvalidInput);
  }
  const auto update = eso_.update(sample.velocity_ned_m_s, input->acceleration_ned_m_s2, s);
  if (!update.valid) {
    return stop(update.status == EsoStatus::DtOutOfRange ? Status::DtOutOfRange : Status::InvalidInput);
  }
  DirectControlSample x{};
  x.position_error_ned_m = difference(sample.position_ned_m, ref.position_ned_m);
  x.velocity_error_ned_m_s = difference(sample.velocity_ned_m_s, ref.velocity_ned_m_s);
  if (!finite(x.position_error_ned_m) || !finite(x.velocity_error_ned_m_s)) {
    return stop(Status::InvalidInput);
  }
  if (start_ == 0) {
    start_ = s;
    error0_ = x.position_error_ned_m;
    rate0_ = x.velocity_error_ned_m_s;
  }
  const double elapsed = static_cast<double>(s - start_) / 1e6;
  const auto perf = evaluate_performance(config_.envelope, config_.c, error0_, rate0_, elapsed);
  if (!perf) {return stop(Status::InvalidInput);}
  for (std::size_t i = 0; i < 3; ++i) {
    if (std::abs(x.position_error_ned_m[i]) >= perf->rho[i]) {
      return stop(Status::OutsideEnvelope);
    }
  }
  x.desired_acceleration_ned_m_s2 = ref.acceleration_ned_m_s2;
  x.disturbance_ned_m_s2 = update.estimate.disturbance_hat;
  x.position_preset = perf->preset;
  const auto result = evaluate_position(config_.mass_kg, config_.gains, x);
  if (!result) {return stop(Status::InvalidInput);}
  return {update.integrated ? Status::Integrated : Status::Initialized,
    TriPositionValues{elapsed, *input, update.estimate, x.position_error_ned_m, *perf, *result}};
}

}  // namespace pregme
