#pragma once

#include "pregme_core/direct_control.hpp"
#include "pregme_core/envelope.hpp"
#include "pregme_core/preset_trajectory.hpp"

namespace pregme
{

// M2 的逐轴量。位置用 NED，姿态误差为 RdᵀR 的正标量四元数向量部。
struct PerformanceSample {
  Vector3d rho{};
  PresetSample preset{};
};

[[nodiscard]] std::optional<PerformanceSample> evaluate_performance(
  const EnvelopeParameters & limits, const Vector3d & c, const Vector3d & error0,
  const Vector3d & rate0, double elapsed_s) noexcept;

struct PositionTracking {
  Vector3d z{}, z_dot{}, sliding{};
  Vector3d t_ned_n{}, known_ned_m_s2{};
};

struct AttitudeTracking {
  double q0{};
  Vector3d qv{}, qv_dot{}, z{}, z_dot{}, sliding{};
  Vector3d nonlinear_f{}, torque_frd_nm{}, known_frd_rad_s2{};
};

// 两路独立求值，质量与惯量显式传入。无原生指令归一化或限幅。
[[nodiscard]] std::optional<PositionTracking> evaluate_position(
  double mass_kg, const TrackingGains & gains, const DirectControlSample & sample) noexcept;

[[nodiscard]] std::optional<AttitudeTracking> evaluate_attitude(
  const Matrix3dRowMajor & inertia_frd, const TrackingGains & gains,
  const DirectControlSample & sample) noexcept;

[[nodiscard]] std::optional<Vector3d> rigid_body_acceleration(
  const Matrix3dRowMajor & inertia_frd, const Vector3d & omega_frd,
  const Vector3d & torque_frd_nm) noexcept;

// 仅供核对单推力轴论文式 (15)。Tri 姿态必须独立给出，禁止调用此函数生成。
[[nodiscard]] std::optional<Matrix3dRowMajor> paper_desired_attitude(
  const Vector3d & t_ned_n, double yaw_rad) noexcept;

}  // namespace pregme
