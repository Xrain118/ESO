#include "pregme_core/known_input.hpp"

#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

namespace pregme
{
namespace
{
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
  if (!value.allFinite()) {return std::nullopt;}
  return Vector3d{value.x(), value.y(), value.z()};
}
}  // namespace

bool is_valid(const ActuationCalibration & calibration) noexcept
{
  const Mat inertia = inertia_matrix(calibration);
  return positive(calibration.mass_kg) && positive(calibration.accel_scale_m_s2) &&
         positive(calibration.rate_scale_rad_s2) && inertia.allFinite() &&
         inertia.isApprox(inertia.transpose()) && Eigen::LLT<Mat>(inertia).info() == Eigen::Success;
}

std::optional<Vector3d> position_known_input(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const std::array<float, 3> & thrust_frd) noexcept
{
  const Eigen::Quaterniond q(
    attitude_wxyz[0], attitude_wxyz[1], attitude_wxyz[2], attitude_wxyz[3]);
  if (!is_valid(calibration) || !q.coeffs().allFinite() ||
    q.squaredNorm() < 0.81 || q.squaredNorm() > 1.21)
  {
    return std::nullopt;
  }
  // PX4 的 DF_ACC 已经是比力尺度。保留三轴，且只把 FRD 转到 NED 一次。
  const Vec specific_force = calibration.accel_scale_m_s2 * vec(thrust_frd);
  return finite_result(9.80665 * Vec::UnitZ() + q.normalized() * specific_force);
}

std::optional<Vector3d> attitude_known_input(
  const ActuationCalibration & calibration, const std::array<float, 3> & omega_frd,
  const std::array<float, 3> & torque_frd) noexcept
{
  if (!is_valid(calibration)) {return std::nullopt;}
  const Mat inertia = inertia_matrix(calibration);
  const Vec omega = vec(omega_frd);
  // 质心力矩为 I * DF_RATE * u，质心平移在飞控分配器内部处理。
  const Vec gyro = inertia.llt().solve(omega.cross(inertia * omega));
  return finite_result(calibration.rate_scale_rad_s2 * vec(torque_frd) - gyro);
}

}  // namespace pregme
