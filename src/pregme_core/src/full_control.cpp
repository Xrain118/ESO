#include "pregme_core/full_control.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>

namespace pregme
{
namespace
{

using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

constexpr double gravity = 9.80665;
constexpr double two_pi = 6.283185307179586;

Vec vec(const Vector3d & values)
{
  return Eigen::Map<const Vec>(values.data());
}

Vec vec(const std::array<float, 3> & values)
{
  return Eigen::Map<const Eigen::Vector3f>(values.data()).cast<double>();
}

Vector3d array(const Vec & values)
{
  return {values.x(), values.y(), values.z()};
}

Mat mat(const Matrix3dRowMajor & values)
{
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(values.data());
}

Matrix3dRowMajor array(const Mat & values)
{
  Matrix3dRowMajor result{};
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(result.data()) = values;
  return result;
}

Mat skew(const Vec & v)
{
  Mat result;
  result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return result;
}

bool positive(double x)
{
  return std::isfinite(x) && x > 0.0;
}

bool positive(const Vector3d & values)
{
  return std::all_of(values.begin(), values.end(), [](double x) {return positive(x);});
}

bool valid_tracking(const TrackingConfig & config)
{
  return is_valid(config.envelope) && is_valid(config.eso) && positive(config.preset_c) &&
         positive(config.lambda) && positive(config.gain);
}

bool desired_rotation(const Vec & force, double yaw, Mat & result)
{
  const Vec heading(std::cos(yaw), std::sin(yaw), 0.0);
  if (!force.allFinite() || force.z() <= 1e-12 || force.norm() <= 1e-12) {
    return false;
  }
  const Vec b3 = force.normalized();
  const Vec cross = b3.cross(heading);
  if (!cross.allFinite() || cross.norm() <= 1e-12) {
    return false;
  }
  const Vec b2 = cross.normalized();
  result.col(0) = b2.cross(b3);
  result.col(1) = b2;
  result.col(2) = b3;
  return true;
}

struct AttitudeTerms {
  Quat error;
  Vec reference_rate_in_body;
  Vec omega_error;
  Mat q;
  Vec qv_dot;
};

bool attitude_terms(
  const Mat & rotation, const Mat & desired, const Vec & omega, const Vec & omega_d,
  AttitudeTerms & terms)
{
  if (!rotation.allFinite() || !desired.allFinite() ||
    !omega.allFinite() || !omega_d.allFinite())
  {
    return false;
  }
  const Mat error = desired.transpose() * rotation;
  terms.error = Quat(error).normalized();
  if (terms.error.w() < 0.0) {
    terms.error.coeffs() *= -1.0;
  }
  if (!terms.error.coeffs().allFinite() || terms.error.w() <= 1e-8) {
    return false;
  }
  terms.reference_rate_in_body = error.transpose() * omega_d;
  terms.omega_error = omega - terms.reference_rate_in_body;
  terms.q = terms.error.w() * Mat::Identity() + skew(terms.error.vec());
  terms.qv_dot = 0.5 * terms.q * terms.omega_error;
  return terms.qv_dot.allFinite();
}

bool preset_and_margin(
  const TrackingConfig & config, const PresetTrajectoryParameters & preset, double elapsed,
  const Vector3d & error, Vector3d & bound, Vector3d & beta, Vector3d & beta_dot,
  Vector3d & beta_ddot, Vector3d & margin)
{
  bound = {};
  if (!envelope(config.envelope, elapsed, bound) ||
    !preset_trajectory(preset, elapsed, beta) ||
    !preset_trajectory_dot(preset, elapsed, beta_dot) ||
    !preset_trajectory_ddot(preset, elapsed, beta_ddot))
  {
    return false;
  }
  for (std::size_t axis = 0; axis < 3; ++axis) {
    margin[axis] = bound[axis] - std::abs(error[axis]);
  }
  return positive(margin);
}

struct Blend {
  double position;
  double velocity;
  double acceleration;
};

Blend quintic(double elapsed, double duration)
{
  const double t = std::clamp(elapsed / duration, 0.0, 1.0);
  const double t2 = t * t;
  const double remaining = 1.0 - t;
  return {
    t * t2 * (10.0 + t * (-15.0 + 6.0 * t)),
    30.0 * t2 * remaining * remaining / duration,
    60.0 * t * remaining * (1.0 - 2.0 * t) / (duration * duration)};
}

PositionReference reference(
  const FullControlConfig & config, const Vector3d & origin, double yaw_origin,
  double elapsed, std::uint64_t timestamp)
{
  const auto takeoff = quintic(elapsed, config.takeoff_time_s);
  const auto move = quintic(
    elapsed - config.takeoff_time_s - config.hover_time_s, config.maneuver_time_s);
  const Vec up(0.0, 0.0, -config.takeoff_height_m);
  const Vec displacement = vec(config.translation_ned_m);
  return {
    array(Vec(vec(origin) + up * takeoff.position + displacement * move.position)),
    array(Vec(up * takeoff.velocity + displacement * move.velocity)),
    array(Vec(up * takeoff.acceleration + displacement * move.acceleration)),
    std::remainder(yaw_origin + config.yaw_change_rad * move.position, two_pi),
    config.yaw_change_rad * move.velocity,
    timestamp};
}

}  // namespace

bool is_valid(const FullControlConfig & config) noexcept
{
  return is_valid(ActuationCalibration{
           config.mass_kg, config.inertia_frd_kg_m2, config.thrust_n_per_unit,
           config.torque_nm_per_unit}) &&
         valid_tracking(config.position) && valid_tracking(config.attitude) &&
         config.input_match_tolerance_us > 0 && config.input_match_tolerance_us <= 150000 &&
         config.clip_duration_ms > 0 &&
         static_cast<std::uint64_t>(config.clip_duration_ms) <= UINT64_MAX / 1000 &&
         positive(config.derivative_cutoff_hz) && positive(config.thrust_limit) &&
         config.thrust_limit <= 1.0 &&
         config.mass_kg * gravity < config.thrust_limit * config.thrust_n_per_unit &&
         positive(config.torque_limit) && vec(config.torque_limit).maxCoeff() <= 1.0 &&
         positive(config.thrust_rate_per_s) && positive(config.torque_rate_per_s) &&
         positive(config.takeoff_height_m) && positive(config.takeoff_time_s) &&
         std::isfinite(config.hover_time_s) && config.hover_time_s >= 0.0 &&
         vec(config.translation_ned_m).allFinite() && std::isfinite(config.yaw_change_rad) &&
         positive(config.maneuver_time_s);
}

ForceResult position_force(
  double mass_kg, const TrackingConfig & config, const Vector3d & error,
  const Vector3d & error_dot, const Vector3d & beta, const Vector3d & beta_dot,
  const Vector3d & beta_ddot, const Vector3d & desired_acceleration,
  const Vector3d & disturbance) noexcept
{
  const Vec z = vec(error) - vec(beta);
  const Vec z_dot = vec(error_dot) - vec(beta_dot);
  const Vec sliding = z_dot + vec(config.lambda).cwiseProduct(z);
  const Vec force = mass_kg * (
    gravity * Vec::UnitZ() + vec(disturbance) - vec(desired_acceleration) -
    vec(beta_ddot) + vec(config.lambda).cwiseProduct(z_dot) +
    vec(config.gain).cwiseProduct(sliding));
  return {array(force), array(sliding)};
}

bool attitude_error(
  const Matrix3dRowMajor & rotation, const Matrix3dRowMajor & desired,
  const Vector3d & omega, const Vector3d & desired_omega, AttitudeError & output) noexcept
{
  AttitudeTerms terms{};
  if (!attitude_terms(mat(rotation), mat(desired), vec(omega), vec(desired_omega), terms)) {
    return false;
  }
  output = {array(Vec(terms.error.vec())), array(terms.qv_dot), array(terms.omega_error)};
  return true;
}

bool attitude_torque(
  const Matrix3dRowMajor & rotation, const Matrix3dRowMajor & desired,
  const Matrix3dRowMajor & inertia, const TrackingConfig & config,
  const Vector3d & omega, const Vector3d & desired_omega, const Vector3d & desired_omega_dot,
  const Vector3d & beta, const Vector3d & beta_dot, const Vector3d & beta_ddot,
  const Vector3d & disturbance, Vector3d & torque_nm) noexcept
{
  const Mat actual = mat(rotation);
  const Mat reference = mat(desired);
  const Mat inertia_matrix = mat(inertia);
  const Vec body_rate = vec(omega);
  AttitudeTerms terms{};
  if (!attitude_terms(actual, reference, body_rate, vec(desired_omega), terms)) {
    return false;
  }
  const Eigen::LLT<Mat> inertia_factor(inertia_matrix);
  const Eigen::FullPivLU<Mat> q_factor(terms.q);
  if (inertia_factor.info() != Eigen::Success || !q_factor.isInvertible()) {
    return false;
  }
  const double q0_dot = -0.5 * terms.error.vec().dot(terms.omega_error);
  const Mat q_dot = q0_dot * Mat::Identity() + skew(terms.qv_dot);
  const Vec gyro = inertia_factor.solve(body_rate.cross(inertia_matrix * body_rate));
  // d(E^T)/dt * omega_d = -omega x (E^T omega_d).
  const Vec reference_rate_dot = -body_rate.cross(terms.reference_rate_in_body) +
    actual.transpose() * reference * vec(desired_omega_dot);
  const Vec f_q = 0.5 * (q_dot * terms.omega_error - terms.q * (gyro + reference_rate_dot));
  const Vec z = terms.error.vec() - vec(beta);
  const Vec z_dot = terms.qv_dot - vec(beta_dot);
  const Vec sliding = z_dot + vec(config.lambda).cwiseProduct(z);
  const Vec rhs = -f_q - 0.5 * terms.q * vec(disturbance) + vec(beta_ddot) -
    vec(config.lambda).cwiseProduct(z_dot) - vec(config.gain).cwiseProduct(sliding);
  const Vec torque = 2.0 * inertia_matrix * q_factor.solve(rhs);
  if (!torque.allFinite()) {
    return false;
  }
  torque_nm = array(torque);
  return true;
}

std::uint8_t ClippingMonitor::update(
  std::uint64_t sample_us, std::uint8_t flags, std::uint64_t duration_us) noexcept
{
  if (sample_us <= last_us_) {
    return sustained_;
  }
  last_us_ = sample_us;
  sustained_ = 0;
  for (std::size_t i = 0; i < since_us_.size(); ++i) {
    const auto bit = 1U << i;
    if (!(flags & bit)) {
      since_us_[i] = 0;
      continue;
    }
    if (since_us_[i] == 0) {
      since_us_[i] = sample_us;
    }
    if (sample_us - since_us_[i] >= duration_us) {
      sustained_ |= bit;
    }
  }
  return sustained_;
}

ControlOutput normalized_command(
  const FullControlConfig & config, double thrust_n, const Vector3d & torque_nm,
  const ControlOutput & previous, double dt, ControlLimits * diagnostics) noexcept
{
  ControlLimits local{};
  auto & limits = diagnostics ? *diagnostics : local;
  limits = {};
  ControlOutput output{};
  if (!std::isfinite(thrust_n) || thrust_n < 0.0 || !vec(torque_nm).allFinite() ||
    !positive(dt) || !is_valid(config) || !vec(previous.thrust_frd).allFinite() ||
    !vec(previous.torque_frd).allFinite())
  {
    return output;
  }
  limits.raw[3] = thrust_n / config.thrust_n_per_unit;
  const double thrust = std::min(limits.raw[3], config.thrust_limit);
  if (limits.raw[3] > config.thrust_limit) {
    limits.flags |= LimitCollective;
  }
  Vec torque = vec(torque_nm).cwiseQuotient(vec(config.torque_nm_per_unit));
  const Vec limit = vec(config.torque_limit);
  for (std::size_t i = 0; i < 3; ++i) {
    limits.raw[i] = torque[i];
    if (std::abs(torque[i]) > limit[i]) {
      limits.flags |= 1U << i;
    }
  }
  torque = torque.cwiseMax(-limit).cwiseMin(limit);

  // PX4 normalizes mixer coefficients to unit magnitude or less. Reserve enough
  // collective headroom for all three axes together without computing motor outputs.
  const double torque_sum = torque.lpNorm<1>();
  const double headroom = std::min(thrust, 1.0 - thrust);
  if (torque_sum > headroom) {
    limits.flags |= LimitHeadroom;
    torque *= headroom / torque_sum;
  }
  const double thrust_change = -thrust - previous.thrust_frd[2];
  const Vec torque_change = torque - vec(previous.torque_frd);
  const double seconds_needed = std::max(
    std::abs(thrust_change) / config.thrust_rate_per_s,
    torque_change.cwiseAbs().cwiseQuotient(vec(config.torque_rate_per_s)).maxCoeff());
  // A common interpolation fraction keeps the whole wrench inside the convex limit.
  const double fraction = seconds_needed > dt ? dt / seconds_needed : 1.0;
  if (fraction < 1.0) {
    limits.flags |= LimitSlew;
  }
  output.thrust_frd[2] = static_cast<float>(previous.thrust_frd[2] + fraction * thrust_change);
  for (std::size_t axis = 0; axis < 3; ++axis) {
    output.torque_frd[axis] = static_cast<float>(
      previous.torque_frd[axis] + fraction * torque_change[axis]);
  }
  output.valid = true;
  return output;
}

FullController::FullController(const FullControlConfig & config) noexcept
: config_(config),
  calibration_{config.mass_kg, config.inertia_frd_kg_m2, config.thrust_n_per_unit,
    config.torque_nm_per_unit},
  position_eso_(config.position.eso), attitude_eso_(config.attitude.eso),
  configured_(is_valid(config))
{
}

void FullController::reset_tracking() noexcept
{
  start_us_ = 0;
  last_us_ = 0;
  origin_ = {};
  yaw_origin_ = 0.0;
  position_preset_ = {};
  attitude_preset_ = {};
  desired_quaternion_ = {1.0, 0.0, 0.0, 0.0};
  desired_omega_ = {};
  desired_omega_dot_ = {};
  previous_ = {};
  clipping_ = {};
}

void FullController::reset() noexcept
{
  reset_observers();
  reset_tracking();
  position_history_.clear();
  orientation_history_.clear();
  input_history_.clear();
  omega_history_.clear();
  was_landed_ = true;
  hover_reference_ = {};
  native_publication_us_ = 0;
  hover_session_ = false;
}

bool FullController::update_observers(const InputState & state, FullControlResult & result) noexcept
{
  const auto tolerance = config_.input_match_tolerance_us;
  const auto update = [&](bool position, std::uint64_t stamp, const std::array<float, 3> & y,
      VariableGainEso & eso, ObserverPairing & pairing) {
      if (stamp == 0 || stamp > state.angular_velocity_timestamp_sample_us ||
        state.angular_velocity_timestamp_sample_us - stamp > tolerance) {return false;}
      if (stamp == pairing.measurement_us) {
        pairing.estimate.integrated = false;
        pairing.estimate.status = EsoStatus::Duplicate;
        pairing.dt_s = 0.0;
        return pairing.estimate.valid;
      }
      if (stamp < pairing.measurement_us) {return false;}
      const auto * rotation = orientation_history_.aligned(stamp, tolerance);
      const auto * latest_input = input_history_.aligned(stamp, tolerance);
      if (!latest_input || (position && !rotation)) {return false;}
      const auto previous_stamp = pairing.measurement_us;
      auto cursor = previous_stamp ? previous_stamp : stamp;
      std::array<EsoInputSegment, 193> segments{};
      std::size_t count = 0;
      std::uint64_t first_input = 0, last_input = 0;
      do {
        const auto * input = input_history_.aligned(cursor, tolerance);
        const auto * q = position ? orientation_history_.aligned(cursor, tolerance) : nullptr;
        const auto * omega = position ? nullptr : omega_history_.aligned(cursor, tolerance);
        if (!input || (position ? !q : !omega)) {return false;}
        auto end = input_history_.next_after(cursor, stamp);
        end = position ? orientation_history_.next_after(cursor, end) : omega_history_.next_after(cursor, end);
        if (end - input->sample > tolerance ||
          end - (position ? q->sample : omega->sample) > tolerance || count == segments.size()) {return false;}
        const auto known = position ? position_known_input(calibration_, q->value, input->value.thrust_frd) :
          attitude_known_input(calibration_, omega->value, input->value.torque_frd);
        if (!known) {return false;}
        segments[count++] = {end, *known};
        if (!first_input) {first_input = input->sample;}
        last_input = input->sample;
        cursor = end;
      } while (cursor < stamp);
      const auto estimate = eso.update_interval(array(vec(y)), stamp, segments.data(), count);
      pairing = {estimate, stamp, position ? rotation->sample : 0, first_input, last_input,
        estimate.integrated ? (stamp - previous_stamp) * 1e-6 : 0.0};
      return estimate.valid;
    };
  const bool position_ok = update(true, state.local_position_timestamp_sample_us,
    state.velocity_ned, position_eso_, position_pairing_);
  const bool attitude_ok = update(false, state.angular_velocity_timestamp_sample_us,
    state.angular_velocity_frd, attitude_eso_, attitude_pairing_);
  position_pairing_.estimate.valid = position_ok;
  attitude_pairing_.estimate.valid = attitude_ok;
  result.position_pairing = position_pairing_;
  result.attitude_pairing = attitude_pairing_;
  return position_ok && attitude_ok;
}

void FullController::reset_observers() noexcept
{
  position_eso_.reset();
  attitude_eso_.reset();
  position_pairing_ = {};
  attitude_pairing_ = {};
}

bool FullController::align_state(InputState & state) noexcept
{
  const auto stamp = state.angular_velocity_timestamp_sample_us;
  record_position(state.position_ned, state.velocity_ned, state.local_position_timestamp_sample_us);
  const auto * position = position_history_.aligned(stamp, config_.input_match_tolerance_us);
  if (!position) {
    return false;
  }
  state.position_ned = position->value.position;
  state.velocity_ned = position->value.velocity;
  state.local_position_timestamp_sample_us = position->sample;
  record_attitude(state.attitude_wxyz, state.attitude_timestamp_sample_us);
  const auto * orientation = orientation_history_.aligned(stamp, config_.input_match_tolerance_us);
  if (!orientation) {
    return false;
  }
  state.attitude_wxyz = orientation->value;
  state.attitude_timestamp_sample_us = orientation->sample;
  return true;
}

bool FullController::observe(const InputState & source, FullControlResult & result) noexcept
{
  result = {};
  auto state = source;
  if (!configured_ || !align_state(state)) {return false;}
  omega_history_.record(state.angular_velocity_frd, state.angular_velocity_timestamp_sample_us);
  return update_observers(state, result);
}

bool FullController::initialize_hover(const PositionReference & ref, const ControlOutput & native,
  std::uint64_t native_publication_us, std::uint64_t now_us) noexcept
{
  const auto fresh = [&](std::uint64_t t) {
      return t && t <= now_us && now_us - t <= config_.input_match_tolerance_us;
    };
  if (!configured_ || start_us_ || !native.valid ||
    !vec(native.thrust_frd).allFinite() || !vec(native.torque_frd).allFinite() ||
    std::abs(native.thrust_frd[0]) > 1e-6 || std::abs(native.thrust_frd[1]) > 1e-6 ||
    native.thrust_frd[2] >= 0 || -native.thrust_frd[2] > config_.thrust_limit ||
    (vec(native.torque_frd).cwiseAbs().array() > vec(config_.torque_limit).array()).any() ||
    vec(native.torque_frd).lpNorm<1>() >
      std::min(-double(native.thrust_frd[2]), 1.0 + native.thrust_frd[2]) + 1e-6 ||
    !vec(ref.position_ned_m).allFinite() || !std::isfinite(ref.yaw_ned_rad) ||
    !vec(ref.velocity_ned_m_s).isZero() || !vec(ref.acceleration_ned_m_s2).isZero() ||
    ref.yawspeed_ned_rad_s != 0 ||
    !position_pairing_.estimate.valid || !attitude_pairing_.estimate.valid ||
    !fresh(position_pairing_.measurement_us) || !fresh(attitude_pairing_.measurement_us) ||
    !fresh(native_publication_us) || now_us <= native_publication_us) {return false;}
  hover_reference_ = ref;
  previous_ = native;
  native_publication_us_ = native_publication_us;
  hover_session_ = true;
  was_landed_ = false;
  return true;
}

bool FullController::compute_control_law(
  const InputState & state, const Matrix3dRowMajor & actual_array,
  const Vector3d & body_omega, std::uint64_t stamp, bool first, double dt,
  double elapsed, FullControlResult & result) noexcept
{
  const auto & v_estimate = result.position_pairing.estimate;
  const auto & w_estimate = result.attitude_pairing.estimate;

  const Vec position_error = vec(state.position_ned) - vec(result.reference.position_ned_m);
  const Vec velocity_error = vec(state.velocity_ned) - vec(result.reference.velocity_ned_m_s);
  result.position_error = array(position_error);
  result.velocity_error = array(velocity_error);
  if (first) {
    position_preset_ = {
      result.position_error, result.velocity_error,
      config_.position.envelope.l, config_.position.preset_c};
    desired_omega_ = {};
    desired_omega_dot_ = {};
  }
  result.position_beta0 = position_preset_.beta_0;
  result.position_beta_dot0 = position_preset_.beta_dot_0;
  result.failure_stage = "position envelope";
  if (!preset_and_margin(
      config_.position, position_preset_, elapsed, result.position_error,
      result.position_envelope, result.position_beta, result.position_beta_dot,
      result.position_beta_ddot, result.position_margin))
  {
    return false;
  }
  const auto force = position_force(
    config_.mass_kg, config_.position, result.position_error, result.velocity_error,
    result.position_beta, result.position_beta_dot, result.position_beta_ddot,
    result.reference.acceleration_ned_m_s2, v_estimate.estimate.disturbance_hat);
  result.force_ned_n = force.force_ned_n;
  result.position_sliding = force.sliding;
  result.position_disturbance = v_estimate.estimate.disturbance_hat;
  result.attitude_disturbance = w_estimate.estimate.disturbance_hat;

  result.failure_stage = "desired thrust direction";
  Mat desired;
  if (!desired_rotation(vec(result.force_ned_n), result.reference.yaw_ned_rad, desired)) {
    return false;
  }
  Quat q_desired(desired);
  if (!first) {
    const Quat previous(
      desired_quaternion_[0], desired_quaternion_[1], desired_quaternion_[2],
      desired_quaternion_[3]);
    if (q_desired.dot(previous) < 0.0) {
      q_desired.coeffs() *= -1.0;
    }
    const Quat difference = previous.conjugate() * q_desired;
    const Eigen::AngleAxisd log(difference);
    const Vec previous_rate = difference.conjugate() * vec(desired_omega_);
    const Vec previous_accel = difference.conjugate() * vec(desired_omega_dot_);
    const Vec raw_rate = log.axis() * (log.angle() / dt);
    const double alpha = -std::expm1(-two_pi * config_.derivative_cutoff_hz * dt);
    const Vec rate = previous_rate + alpha * (raw_rate - previous_rate);
    desired_omega_ = array(rate);
    desired_omega_dot_ = array(Vec(
      previous_accel + alpha * ((rate - previous_rate) / dt - previous_accel)));
  }
  desired_quaternion_ = {q_desired.w(), q_desired.x(), q_desired.y(), q_desired.z()};
  result.desired_quaternion_wxyz = desired_quaternion_;
  result.desired_omega = desired_omega_;
  result.desired_omega_dot = desired_omega_dot_;

  const auto desired_array = array(desired);
  result.failure_stage = "attitude error kinematics";
  AttitudeError error{};
  if (!attitude_error(actual_array, desired_array, body_omega, desired_omega_, error)) {
    return false;
  }
  result.attitude_error_qv = error.quaternion_vector;
  result.attitude_error_qv_dot = error.quaternion_vector_dot;
  if (first) {
    attitude_preset_ = {
      error.quaternion_vector, error.quaternion_vector_dot,
      config_.attitude.envelope.l, config_.attitude.preset_c};
  }
  result.attitude_beta0 = attitude_preset_.beta_0;
  result.attitude_beta_dot0 = attitude_preset_.beta_dot_0;
  result.failure_stage = "attitude envelope";
  if (!preset_and_margin(
      config_.attitude, attitude_preset_, elapsed, error.quaternion_vector,
      result.attitude_envelope, result.attitude_beta, result.attitude_beta_dot,
      result.attitude_beta_ddot, result.attitude_margin))
  {
    result.failure_fault |= FaultAttitudeEnvelope;
    return false;
  }
  result.failure_stage = "attitude torque solve";
  if (!attitude_torque(
      actual_array, desired_array, config_.inertia_frd_kg_m2, config_.attitude,
      body_omega, desired_omega_, desired_omega_dot_, result.attitude_beta,
      result.attitude_beta_dot, result.attitude_beta_ddot,
      w_estimate.estimate.disturbance_hat, result.torque_frd_nm))
  {
    result.failure_fault |= FaultTorqueSolve;
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    result.attitude_sliding[i] = error.quaternion_vector_dot[i] - result.attitude_beta_dot[i] +
      config_.attitude.lambda[i] * (error.quaternion_vector[i] - result.attitude_beta[i]);
  }
  result.failure_stage = "normalization";
  result.previous_command = previous_;
  result.command = normalized_command(
    config_, vec(result.force_ned_n).norm(), result.torque_frd_nm, previous_, dt, &result.limits);
  last_us_ = stamp;
  if (result.command.valid) {
    result.limits.sustained = clipping_.update(
      stamp, result.limits.flags, static_cast<std::uint64_t>(config_.clip_duration_ms) * 1000);
    if (result.limits.sustained != 0) {
      result.command.valid = false;
      result.failure_stage = "sustained control clipping";
      result.failure_fault = FaultSustainedControlClipping;
      return false;
    }
    result.failure_stage = nullptr;
    result.failure_fault = FaultNone;
  }
  return result.command.valid;
}

bool FullController::evaluate_candidate(
  const InputState & source, const PositionReference & ref,
  const ObserverPairing & position_obs, const ObserverPairing & attitude_obs,
  FullControlResult & result) noexcept
{
  result = {};
  result.position_pairing = position_obs;
  result.attitude_pairing = attitude_obs;
  result.reference = ref;
  result.failure_fault = FaultControlComputation;
  result.failure_stage = "sample time or calibration";
  if (!configured_) {
    return false;
  }
  if (!position_obs.estimate.valid || !attitude_obs.estimate.valid ||
    !vec(position_obs.estimate.estimate.disturbance_hat).allFinite() ||
    !vec(attitude_obs.estimate.estimate.disturbance_hat).allFinite())
  {
    result.failure_fault = FaultObserverTiming;
    result.failure_stage = "observer input timing";
    reset_tracking();
    return false;
  }
  if (ref.timestamp_us == 0 || !vec(ref.position_ned_m).allFinite() ||
    !vec(ref.velocity_ned_m_s).allFinite() || !vec(ref.acceleration_ned_m_s2).allFinite() ||
    !std::isfinite(ref.yaw_ned_rad) || !std::isfinite(ref.yawspeed_ned_rad_s))
  {
    result.failure_fault = FaultReference;
    result.failure_stage = "reference";
    reset_tracking();
    return false;
  }
  auto state = source;
  const auto stamp = state.angular_velocity_timestamp_sample_us;
  if (stamp == 0 || stamp <= last_us_ || !vec(state.angular_velocity_frd).allFinite()) {
    if (stamp == 0 || !vec(state.angular_velocity_frd).allFinite()) {
      reset_tracking();
    }
    return false;
  }
  const bool first = start_us_ == 0;
  const double dt = first ? config_.attitude.eso.minimum_period_s :
    static_cast<double>(stamp - last_us_) * 1e-6;
  if (dt < config_.attitude.eso.minimum_period_s || dt > config_.attitude.eso.maximum_period_s) {
    reset_tracking();
    return false;
  }
  if (!align_state(state) || !vec(state.position_ned).allFinite() ||
    !vec(state.velocity_ned).allFinite())
  {
    result.failure_stage = "observer input timing";
    result.failure_fault |= FaultObserverTiming;
    reset_tracking();
    return false;
  }
  result.failure_stage = "vehicle attitude";
  const auto & wxyz = state.attitude_wxyz;
  Quat q(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
  if (!q.coeffs().allFinite() || q.squaredNorm() < 0.81 || q.squaredNorm() > 1.21) {
    reset_tracking();
    return false;
  }
  const Mat rotation = q.normalized().toRotationMatrix();
  const Vec omega = vec(state.angular_velocity_frd);
  if (first) {
    start_us_ = stamp;
    origin_ = array(vec(state.position_ned));
    yaw_origin_ = std::atan2(rotation(1, 0), rotation(0, 0));
  }
  const double elapsed = static_cast<double>(stamp - start_us_) * 1e-6;
  result.aligned_state = state;
  result.dt_s = dt;
  result.elapsed_s = elapsed;
  if (!compute_control_law(state, array(rotation), array(omega), stamp, first, dt, elapsed, result)) {
    reset_tracking();
    return false;
  }
  commit(result.command);
  return true;
}

bool FullController::step(const FullControlSample & sample, FullControlResult & result) noexcept
{
  result = {};
  result.failure_fault = FaultControlComputation;
  result.failure_stage = "sample time or calibration";
  auto state = sample.state;
  const auto stamp = state.angular_velocity_timestamp_sample_us;
  if (!configured_ || stamp <= last_us_) {
    return false;
  }
  const bool first = start_us_ == 0;
  const double dt = first ? (hover_session_ ?
    (sample.publication_us > native_publication_us_ ?
    (sample.publication_us - native_publication_us_) * 1e-6 : 0.0) :
    config_.attitude.eso.minimum_period_s) :
    static_cast<double>(stamp - last_us_) * 1e-6;
  if (dt < config_.attitude.eso.minimum_period_s || dt > config_.attitude.eso.maximum_period_s) {
    return false;
  }
  if (!align_state(state)) {
    result.failure_stage = "observer input timing";
    result.failure_fault |= FaultObserverTiming;
    return false;
  }
  result.aligned_state = state;
  result.dt_s = dt;
  result.failure_stage = "vehicle attitude";
  const auto & wxyz = state.attitude_wxyz;
  Quat q(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
  if (!q.coeffs().allFinite() || q.squaredNorm() < 0.81 || q.squaredNorm() > 1.21) {
    return false;
  }
  const Mat rotation = q.normalized().toRotationMatrix();
  const Vec omega = vec(state.angular_velocity_frd);
  if (first) {
    start_us_ = stamp;
    origin_ = array(vec(state.position_ned));
    yaw_origin_ = std::atan2(rotation(1, 0), rotation(0, 0));
  }
  const double elapsed = static_cast<double>(stamp - start_us_) * 1e-6;
  result.elapsed_s = elapsed;
  result.reference = hover_session_ ? hover_reference_ :
    reference(config_, origin_, yaw_origin_, elapsed, stamp);
  result.reference.timestamp_us = stamp;

  // Contact forces violate the flight model. Start both observers at liftoff.
  if (sample.landed || was_landed_) {
    position_eso_.reset();
    attitude_eso_.reset();
    position_pairing_ = {};
    attitude_pairing_ = {};
  }
  was_landed_ = sample.landed;
  result.failure_stage = "observer input timing";
  record_attitude(state.attitude_wxyz, state.attitude_timestamp_sample_us);
  omega_history_.record(state.angular_velocity_frd, stamp);
  // Ground-only bootstrap: no flight-model integration before the first allocation.
  if (first && sample.landed && !input_history_.aligned(stamp, config_.input_match_tolerance_us)) {
    input_history_.record(ControlOutput{}, std::min(stamp, state.local_position_timestamp_sample_us));
  }
  if (!update_observers(state, result)) {
    result.failure_fault |= FaultObserverTiming;
    return false;
  }
  return compute_control_law(state, array(rotation), array(omega), stamp, first, dt, elapsed, result);
}

}  // namespace pregme
