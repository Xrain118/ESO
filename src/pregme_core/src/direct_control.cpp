#include "pregme_core/tri_math.hpp"
#include "pregme_core/tri_scales.hpp"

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
  return rotation.allFinite() && rotation.cwiseAbs().maxCoeff() <= 1.0 + tolerance &&
         (rotation.transpose() * rotation - Mat::Identity()).isZero(tolerance) &&
         std::abs(rotation.determinant() - 1.0) <= tolerance;
}

SixAxes axes(const Vec & force, const Vec & torque)
{
  return {force.x(), force.y(), force.z(), torque.x(), torque.y(), torque.z()};
}

bool finite(const Vector3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool finite(const PresetSample & p)
{
  return finite(p.beta) && finite(p.beta_dot) && finite(p.beta_ddot);
}

bool valid_inertia(const Mat & inertia)
{
  return inertia.allFinite() &&
         (inertia - inertia.transpose()).cwiseAbs().maxCoeff() <= 1e-12;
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

}  // namespace

std::optional<PositionTracking> evaluate_position(
  double mass_kg, const TrackingGains & gains, const DirectControlSample & sample) noexcept
{
  const auto & preset = sample.position_preset;
  if (!positive(mass_kg) || !valid_gains(gains) || !finite(preset) ||
    !finite(sample.position_error_ned_m) || !finite(sample.velocity_error_ned_m_s) ||
    !finite(sample.disturbance_ned_m_s2) || !finite(sample.desired_acceleration_ned_m_s2))
  {
    return std::nullopt;
  }
  const Vec z = vec(sample.position_error_ned_m) - vec(preset.beta);
  const Vec z_dot = vec(sample.velocity_error_ned_m_s) - vec(preset.beta_dot);
  const Vec sliding = z_dot + vec(gains.lambda).cwiseProduct(z);
  if (!z.allFinite() || !z_dot.allFinite() || !sliding.allFinite()) {return std::nullopt;}
  // 式 (8)、(9)。T_vec 的反向才是物理推力。
  const Vec t = mass_kg * (
    9.80665 * Vec::UnitZ() + vec(sample.disturbance_ned_m_s2) -
    vec(sample.desired_acceleration_ned_m_s2) - vec(preset.beta_ddot) +
    vec(gains.lambda).cwiseProduct(z_dot) + vec(gains.gain).cwiseProduct(sliding));
  if (!t.allFinite()) {return std::nullopt;}
  const Vec u = 9.80665 * Vec::UnitZ() - t / mass_kg;
  if (!u.allFinite()) {return std::nullopt;}
  return PositionTracking{array(z), array(z_dot), array(sliding), array(t), array(u)};
}

std::optional<Vector3d> rigid_body_acceleration(
  const Matrix3dRowMajor & inertia_frd, const Vector3d & omega_frd,
  const Vector3d & torque_frd_nm) noexcept
{
  const Mat inertia = mat(inertia_frd);
  if (!valid_inertia(inertia) || !finite(omega_frd) || !finite(torque_frd_nm)) {
    return std::nullopt;
  }
  const Eigen::LLT<Mat> factor(inertia);
  if (factor.info() != Eigen::Success) {return std::nullopt;}
  const Vec w = vec(omega_frd);
  const Vec result = factor.solve(vec(torque_frd_nm) - w.cross(inertia * w));
  if (!result.allFinite()) {return std::nullopt;}
  return array(result);
}

std::optional<Matrix3dRowMajor> paper_desired_attitude(
  const Vector3d & t_ned_n, double yaw_rad) noexcept
{
  if (!finite(t_ned_n) || !std::isfinite(yaw_rad)) {return std::nullopt;}
  const Vec t = vec(t_ned_n);
  const double norm = t.stableNorm();
  if (!positive(norm) || norm <= 1e-12) {return std::nullopt;}
  const Vec b3 = t / norm;
  const Vec lateral = b3.cross(Vec(std::cos(yaw_rad), std::sin(yaw_rad), 0.0));
  if (lateral.norm() <= 1e-12) {return std::nullopt;}
  const Vec b2 = lateral.normalized();
  const Vec b1 = b2.cross(b3);
  return Matrix3dRowMajor{
    b1.x(), b2.x(), b3.x(), b1.y(), b2.y(), b3.y(), b1.z(), b2.z(), b3.z()};
}

std::optional<AttitudeTracking> evaluate_attitude(
  const Matrix3dRowMajor & inertia_frd, const TrackingGains & gains,
  const DirectControlSample & sample) noexcept
{
  const Mat rotation = mat(sample.rotation_ned_from_frd);
  const Mat desired = mat(sample.desired_rotation_ned_from_frd);
  const Mat inertia = mat(inertia_frd);
  if (!valid_inertia(inertia) || !valid_gains(gains) || !proper_rotation(rotation) ||
    !proper_rotation(desired) || !finite(sample.attitude_preset) ||
    !finite(sample.omega_frd_rad_s) || !finite(sample.desired_omega_rad_s) ||
    !finite(sample.desired_omega_dot_rad_s2) || !finite(sample.disturbance_frd_rad_s2))
  {
    return std::nullopt;
  }
  const Eigen::LLT<Mat> inertia_factor(inertia);
  if (inertia_factor.info() != Eigen::Success) {return std::nullopt;}
  const Mat error = desired.transpose() * rotation;
  const Vec body_rate = vec(sample.omega_frd_rad_s);
  AttitudeTerms terms{};
  if (!attitude_error(error, body_rate, vec(sample.desired_omega_rad_s), terms)) {
    return std::nullopt;
  }
  // 单位四元数给出 det(Q)=q0。已排除 q0≤1e-8，固定阶部分主元求解避免动态块。
  const Eigen::PartialPivLU<Mat> q_factor(terms.q);
  const double q0_dot = -0.5 * terms.error.vec().dot(terms.omega_error);
  const Mat q_dot = q0_dot * Mat::Identity() + skew(terms.qv_dot);
  const Vec gyroscopic_torque = body_rate.cross(inertia * body_rate);
  const Vec gyro = inertia_factor.solve(gyroscopic_torque);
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
  if (!rhs.allFinite() || !z.allFinite() || !z_dot.allFinite()) {return std::nullopt;}
  const Vec torque = 2.0 * inertia * q_factor.solve(rhs);
  if (!torque.allFinite()) {return std::nullopt;}
  const Vec u = inertia_factor.solve(torque - gyroscopic_torque);
  if (!u.allFinite() || !sliding.allFinite() || !f_q.allFinite()) {return std::nullopt;}
  return AttitudeTracking{
    terms.error.w(), array(terms.error.vec()), array(terms.qv_dot), array(z), array(z_dot),
    array(sliding), array(f_q), array(torque), array(u)};
}

std::optional<TriProjection> project_tri(
  const Vector3d & t_ned_n, const Vector3d & torque_frd_nm,
  const Matrix3dRowMajor & rotation_ned_from_frd) noexcept
{
  const Mat rotation = mat(rotation_ned_from_frd);
  if (!proper_rotation(rotation) || !finite(t_ned_n) || !finite(torque_frd_nm)) {
    return std::nullopt;
  }
  TriProjection result{};
  // 只旋转机体物理力诊断。推力指令沿用 NED，正下向需求保留原值并标记。
  result.force_frd_n = array(-rotation.transpose() * vec(t_ned_n));
  if (!finite(result.force_frd_n)) {return std::nullopt;}
  for (std::size_t i = 0; i < 3; ++i) {
    result.thrust_ned[i] = -t_ned_n[i] / tri::force_scale;
    result.torque_frd[i] = torque_frd_nm[i] / tri::torque_scale[i];
    result.outside_unit_range[i] = std::abs(result.thrust_ned[i]) > 1.0;
    result.outside_unit_range[i + 3] = std::abs(result.torque_frd[i]) > 1.0;
  }
  result.positive_down = result.thrust_ned[2] > 0.0;
  return result;
}

std::optional<DirectControlDiagnostic> evaluate_direct_control(
  const DirectControlConfig & config, const DirectControlSample & sample) noexcept
{
  const auto & calibration = config.calibration;
  const Mat rotation = mat(sample.rotation_ned_from_frd);
  if (!is_valid(calibration)) {return std::nullopt;}
  const double force_scale = calibration.mass_kg * calibration.accel_scale_m_s2;
  if (!positive(force_scale)) {return std::nullopt;}
  const auto p = evaluate_position(calibration.mass_kg, config.position, sample);
  const auto q = evaluate_attitude(calibration.inertia_frd_kg_m2, config.attitude, sample);
  if (!p || !q) {return std::nullopt;}
  const Vec t = vec(p->t_ned_n);
  const Vec force = -rotation.transpose() * t;
  if (!force.allFinite()) {return std::nullopt;}
  const Eigen::LLT<Mat> factor(mat(calibration.inertia_frd_kg_m2));
  DirectControlDiagnostic result{};
  result.position_sliding = p->sliding;
  result.quaternion_vector = q->qv;
  result.quaternion_vector_dot = q->qv_dot;
  result.attitude_sliding = q->sliding;
  result.torque_frd_nm = q->torque_frd_nm;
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
