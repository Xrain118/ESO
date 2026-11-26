#include "pregme_core/known_input.hpp"

#include <cmath>
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace pregme
{
namespace
{

constexpr double gravity = 9.80665;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;

Vec vec(const std::array<float, 3> & values)
{
  return Eigen::Map<const Eigen::Vector3f>(values.data()).cast<double>();
}

Mat inertia_matrix(const ActuationCalibration & calibration)
{
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
    calibration.inertia_frd_kg_m2.data());
}

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

std::optional<Vector3d> finite_result(const Vec & value)
{
  if (!value.allFinite()) {
    return std::nullopt;
  }
  return Vector3d{value.x(), value.y(), value.z()};
}

}  // namespace

bool is_valid(const ActuationCalibration & calibration) noexcept
{
  const auto inertia = inertia_matrix(calibration);
  const auto scales = Eigen::Map<const Vec>(calibration.torque_nm_per_unit.data());
  return positive(calibration.mass_kg) && positive(calibration.thrust_n_per_unit) &&
         scales.allFinite() && (scales.array() > 0.0).all() &&
         inertia.allFinite() && inertia.isApprox(inertia.transpose()) &&
         Eigen::LLT<Mat>(inertia).info() == Eigen::Success;
}

std::optional<std::array<float, 4>> bounded_correction(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const Vector3d & disturbance_ned, const Vector3d & angular_disturbance_frd,
  double gain) noexcept
{
  const Eigen::Quaterniond q(attitude_wxyz[0], attitude_wxyz[1], attitude_wxyz[2], attitude_wxyz[3]);
  if (!is_valid(calibration) || !std::isfinite(gain) || gain < 0.0 || gain > 1.0 ||
    !q.coeffs().allFinite() || q.squaredNorm() < 0.81 || q.squaredNorm() > 1.21)
  {
    return std::nullopt;
  }
  const Vec torque = (-gain * inertia_matrix(calibration) *
    Eigen::Map<const Vec>(angular_disturbance_frd.data())).cwiseQuotient(
    Eigen::Map<const Vec>(calibration.torque_nm_per_unit.data()));
  const double thrust = -gain * calibration.mass_kg / calibration.thrust_n_per_unit *
    (q.normalized() * Vec::UnitZ()).dot(Eigen::Map<const Vec>(disturbance_ned.data()));
  std::array<float, 4> result{static_cast<float>(torque.x()), static_cast<float>(torque.y()),
    static_cast<float>(torque.z()), static_cast<float>(thrust)};
  for (const float value : result) {
    if (!std::isfinite(value)) {return std::nullopt;}
  }
  return result;
}

std::optional<Vector3d> position_known_input(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const std::array<float, 3> & thrust_frd) noexcept
{
  const Eigen::Quaterniond q(
    attitude_wxyz[0], attitude_wxyz[1], attitude_wxyz[2], attitude_wxyz[3]);
  if (!positive(calibration.mass_kg) || !positive(calibration.thrust_n_per_unit) ||
    !q.coeffs().allFinite() || q.squaredNorm() < 0.81 || q.squaredNorm() > 1.21)
  {
    return std::nullopt;
  }
  const Vec force = (calibration.thrust_n_per_unit / calibration.mass_kg) * vec(thrust_frd);
  return finite_result(gravity * Vec::UnitZ() + q.normalized() * force);
}

std::optional<Vector3d> attitude_known_input(
  const ActuationCalibration & calibration, const std::array<float, 3> & omega_frd,
  const std::array<float, 3> & torque_frd) noexcept
{
  const auto inertia = inertia_matrix(calibration);
  const auto scales = Eigen::Map<const Vec>(calibration.torque_nm_per_unit.data());
  if (!inertia.allFinite() || !inertia.isApprox(inertia.transpose()) ||
    !scales.allFinite() || (scales.array() <= 0.0).any())
  {
    return std::nullopt;
  }
  const Eigen::LLT<Mat> factor(inertia);
  if (factor.info() != Eigen::Success) {
    return std::nullopt;
  }
  const Vec omega = vec(omega_frd);
  const Vec torque = vec(torque_frd).cwiseProduct(scales);
  return finite_result(factor.solve(torque - omega.cross(inertia * omega)));
}

}  // namespace pregme
