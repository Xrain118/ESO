#pragma once

#include <array>
#include <optional>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

struct ActuationCalibration {
  double mass_kg{};
  Matrix3dRowMajor inertia_frd_kg_m2{};
  double thrust_n_per_unit{};
  Vector3d torque_nm_per_unit{};
};

[[nodiscard]] bool is_valid(const ActuationCalibration & calibration) noexcept;

// Reject the estimated disturbance along the thrust axis and around all body axes.
// Return normalized FRD [torque x, torque y, torque z, thrust z], before clipping.
[[nodiscard]] std::optional<std::array<float, 4>> bounded_correction(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const Vector3d & disturbance_ned, const Vector3d & angular_disturbance_frd,
  double gain) noexcept;

// PX4 normalized wrench, in FRD. Its negative Z component produces upward force.
[[nodiscard]] std::optional<Vector3d> position_known_input(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const std::array<float, 3> & thrust_frd) noexcept;

[[nodiscard]] std::optional<Vector3d> attitude_known_input(
  const ActuationCalibration & calibration, const std::array<float, 3> & omega_frd,
  const std::array<float, 3> & torque_frd) noexcept;

}  // namespace pregme
