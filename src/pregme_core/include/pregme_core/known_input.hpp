#pragma once

#include <array>
#include <optional>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

// 仅匹配 ControlAllocationDragonfly 的 FRD 尺度。惯量在质心处，按行展开。
struct ActuationCalibration {
  double mass_kg{};
  Matrix3dRowMajor inertia_frd_kg_m2{};
  double accel_scale_m_s2{};
  double rate_scale_rad_s2{};
};

[[nodiscard]] bool is_valid(const ActuationCalibration & calibration) noexcept;

// 分配前指令对应的模型输入，不能作为实测加速度或实际执行量。
[[nodiscard]] std::optional<Vector3d> position_known_input(
  const ActuationCalibration & calibration, const std::array<float, 4> & attitude_wxyz,
  const std::array<float, 3> & thrust_frd) noexcept;

[[nodiscard]] std::optional<Vector3d> attitude_known_input(
  const ActuationCalibration & calibration, const std::array<float, 3> & omega_frd,
  const std::array<float, 3> & torque_frd) noexcept;

}  // namespace pregme
