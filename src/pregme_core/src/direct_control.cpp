#include "pregme_core/direct_control.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/LU>

namespace pregme
{
namespace
{

using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;

Vec vec(const Vector3d & values)
{
  return Eigen::Map<const Vec>(values.data());
}

Vector3d array(const Vec & values)
{
  return {values.x(), values.y(), values.z()};
}

Mat mat(const Matrix3dRowMajor & values)
{
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(values.data());
}

Mat skew(const Vec & v)
{
  Mat result;
  result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return result;
}

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool valid_gains(const TrackingGains & gains)
{
  return std::all_of(gains.lambda.begin(), gains.lambda.end(), positive) &&
         std::all_of(gains.gain.begin(), gains.gain.end(), positive);
}

bool proper_rotation(const Mat & rotation)
{
  constexpr double tolerance = 1.0e-10;
  return rotation.allFinite() &&
         (rotation.transpose() * rotation - Mat::Identity()).isZero(tolerance) &&
         std::abs(rotation.determinant() - 1.0) <= tolerance;
}

SixAxes axes(const Vec & force, const Vec & torque)
{
  return {force.x(), force.y(), force.z(), torque.x(), torque.y(), torque.z()};
}

// 式 (8)、(9)。向量 T_vec 沿论文约定取正号，转换为实际力时再取负号。
Vec position_force(
  double mass_kg, const TrackingGains & gains, const DirectControlSample & sample,
  DirectControlDiagnostic & result)
{
  const auto & preset = sample.position_preset;
  const Vec z = vec(sample.position_error_ned_m) - vec(preset.beta);
  const Vec z_dot = vec(sample.velocity_error_ned_m_s) - vec(preset.beta_dot);
  const Vec sliding = z_dot + vec(gains.lambda).cwiseProduct(z);
  result.position_sliding = array(sliding);
  return mass_kg * (
    9.80665 * Vec::UnitZ() + vec(sample.disturbance_ned_m_s2) -
    vec(sample.desired_acceleration_ned_m_s2) - vec(preset.beta_ddot) +
    vec(gains.lambda).cwiseProduct(z_dot) + vec(gains.gain).cwiseProduct(sliding));
}

struct AttitudeTerms {
  Eigen::Quaterniond error;
  Vec reference_rate_in_body;
  Vec omega_error;
  Mat q;
  Vec qv_dot;
};

bool attitude_error(
  const Mat & error, const Vec & omega, const Vec & omega_d, AttitudeTerms & terms)
{
  terms.error = Eigen::Quaterniond(error).normalized();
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

bool attitude_torque(
  const Mat & error, const Mat & inertia, const Eigen::LLT<Mat> & inertia_factor,
  const TrackingGains & gains, const DirectControlSample & sample, DirectControlDiagnostic & result)
{
  const Vec body_rate = vec(sample.omega_frd_rad_s);
  AttitudeTerms terms{};
  if (!attitude_error(error, body_rate, vec(sample.desired_omega_rad_s), terms)) {
    return false;
  }
  const Eigen::FullPivLU<Mat> q_factor(terms.q);
  if (!q_factor.isInvertible()) {return false;}
  const double q0_dot = -0.5 * terms.error.vec().dot(terms.omega_error);
  const Mat q_dot = q0_dot * Mat::Identity() + skew(terms.qv_dot);
  const Vec gyro = inertia_factor.solve(body_rate.cross(inertia * body_rate));
  // E = R_d^T R。期望 FRD 的角速度及导数均须转换到实际 FRD。
  const Vec reference_rate_dot = -body_rate.cross(terms.reference_rate_in_body) +
    error.transpose() * vec(sample.desired_omega_dot_rad_s2);
  const Vec f_q = 0.5 * (q_dot * terms.omega_error - terms.q * (gyro + reference_rate_dot));
  const auto & preset = sample.attitude_preset;
  const Vec z = terms.error.vec() - vec(preset.beta);
  const Vec z_dot = terms.qv_dot - vec(preset.beta_dot);
  const Vec sliding = z_dot + vec(gains.lambda).cwiseProduct(z);
  const Vec rhs = -f_q - 0.5 * terms.q * vec(sample.disturbance_frd_rad_s2) +
    vec(preset.beta_ddot) - vec(gains.lambda).cwiseProduct(z_dot) -
    vec(gains.gain).cwiseProduct(sliding);
  if (!rhs.allFinite()) {return false;}
  const Vec torque = 2.0 * inertia * q_factor.solve(rhs);
  if (!torque.allFinite()) {return false;}
  result.quaternion_vector = array(terms.error.vec());
  result.quaternion_vector_dot = array(terms.qv_dot);
  result.attitude_sliding = array(sliding);
  result.torque_frd_nm = array(torque);
  return true;
}

}  // namespace

std::optional<DirectControlDiagnostic> evaluate_direct_control(
  const DirectControlConfig & config, const DirectControlSample & sample) noexcept
{
  const auto & calibration = config.calibration;
  const Mat rotation = mat(sample.rotation_ned_from_frd);
  const Mat desired = mat(sample.desired_rotation_ned_from_frd);
  const double force_scale = calibration.mass_kg * calibration.accel_scale_m_s2;
  if (!is_valid(calibration) || !positive(force_scale) || !valid_gains(config.position) ||
    !valid_gains(config.attitude) || !proper_rotation(rotation) || !proper_rotation(desired))
  {
    return std::nullopt;
  }

  DirectControlDiagnostic result{};
  const Vec t = position_force(calibration.mass_kg, config.position, sample, result);
  const Vec force = -rotation.transpose() * t;
  const Mat inertia = mat(calibration.inertia_frd_kg_m2);
  const Eigen::LLT<Mat> factor(inertia);
  if (!force.allFinite() || !attitude_torque(
      desired.transpose() * rotation, inertia, factor, config.attitude, sample, result))
  {
    return std::nullopt;
  }

  result.t_ned_n = array(t);
  result.force_frd_n = array(force);
  // 与 known_input 互逆。质心偏移、可行域和执行器约束由 PX4 处理。
  result.normalized_unclipped = axes(
    force / force_scale, factor.solve(vec(result.torque_frd_nm)) / calibration.rate_scale_rad_s2);
  for (std::size_t i = 0; i < result.normalized_unclipped.size(); ++i) {
    const double value = result.normalized_unclipped[i];
    if (!std::isfinite(value)) {return std::nullopt;}
    result.outside_unit_range[i] = std::abs(value) > 1.0;
  }
  return result;
}

std::optional<CorrectionDiagnostic> bounded_disturbance_delta(
  const ActuationCalibration & calibration, const Matrix3dRowMajor & rotation_ned_from_frd,
  const Vector3d & disturbance_ned_m_s2, const Vector3d & disturbance_frd_rad_s2,
  const CorrectionLimits & limits, const SixAxes & previous, double fraction, double dt_s) noexcept
{
  const Mat rotation = mat(rotation_ned_from_frd);
  if (!is_valid(calibration) || !proper_rotation(rotation) ||
    !std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0 ||
    !positive(limits.minimum_dt_s) || !positive(limits.maximum_dt_s) ||
    !positive(dt_s) || dt_s < limits.minimum_dt_s || dt_s > limits.maximum_dt_s)
  {
    return std::nullopt;
  }
  CorrectionDiagnostic result{};
  result.requested = axes(
    -fraction * rotation.transpose() * vec(disturbance_ned_m_s2) / calibration.accel_scale_m_s2,
    -fraction * vec(disturbance_frd_rad_s2) / calibration.rate_scale_rad_s2);
  for (std::size_t i = 0; i < previous.size(); ++i) {
    const double request = result.requested[i];
    const double cap = limits.magnitude[i];
    const double step = limits.slew_per_s[i] * dt_s;
    if (!std::isfinite(request) || !positive(cap) || cap > 1.0 || !positive(step) ||
      !std::isfinite(previous[i]) || std::abs(previous[i]) > cap)
    {
      return std::nullopt;
    }
    const double target = std::clamp(request, -cap, cap);
    result.limited[i] = std::clamp(target, previous[i] - step, previous[i] + step);
    result.amplitude_limited[i] = request != target;
    result.slew_limited[i] = result.limited[i] != target;
  }
  return result;
}

}  // namespace pregme
