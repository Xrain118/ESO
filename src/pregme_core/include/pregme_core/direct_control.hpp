#pragma once

#include <array>
#include <optional>

#include "pregme_core/known_input.hpp"

namespace pregme
{

// 仅用于离线求值。六轴顺序固定为 FRD 的 Fx、Fy、Fz、τx、τy、τz。
using SixAxes = std::array<double, 6>;

struct TrackingGains {
  Vector3d lambda{};
  Vector3d gain{};
};

struct DirectControlConfig {
  ActuationCalibration calibration{};
  TrackingGains position{};
  TrackingGains attitude{};
};

// 由调用方按对应通道的预设误差轨迹和样本时间计算。
struct PresetSample {
  Vector3d beta{};
  Vector3d beta_dot{};
  Vector3d beta_ddot{};
};

struct DirectControlSample {
  Vector3d position_error_ned_m{};     // p - p_d
  Vector3d velocity_error_ned_m_s{};  // v - v_d
  Vector3d desired_acceleration_ned_m_s2{};
  Matrix3dRowMajor rotation_ned_from_frd{};
  Matrix3dRowMajor desired_rotation_ned_from_frd{};
  Vector3d omega_frd_rad_s{};
  Vector3d desired_omega_rad_s{};       // 期望 FRD
  Vector3d desired_omega_dot_rad_s2{};  // 期望 FRD
  PresetSample position_preset{};
  PresetSample attitude_preset{};
  Vector3d disturbance_ned_m_s2{};
  Vector3d disturbance_frd_rad_s2{};
};

struct DirectControlDiagnostic {
  Vector3d position_sliding{};
  Vector3d attitude_sliding{};
  Vector3d quaternion_vector{};
  Vector3d quaternion_vector_dot{};
  Vector3d t_ned_n{};             // 论文式 (9) 的 T_vec
  Vector3d force_frd_n{};         // 实际机体系中的物理力
  Vector3d torque_frd_nm{};       // 关于质心的物理力矩
  SixAxes normalized_unclipped{};
  std::array<bool, 6> outside_unit_range{};  // 仅检查各轴绝对值，未验证分配可行性
};

// 期望姿态由独立参考给出。无状态，异常不返回部分结果，不产生飞行指令。
[[nodiscard]] std::optional<DirectControlDiagnostic> evaluate_direct_control(
  const DirectControlConfig & config, const DirectControlSample & sample) noexcept;

struct CorrectionLimits {
  SixAxes magnitude{};
  SixAxes slew_per_s{};
  double minimum_dt_s{};
  double maximum_dt_s{};
};

struct CorrectionDiagnostic {
  SixAxes requested{};
  SixAxes limited{};
  std::array<bool, 6> amplitude_limited{};
  std::array<bool, 6> slew_limited{};
};

// 仅估算扰动抵消增量，绝不与原生量合成。fraction 是本拍显式给定的补偿比例。
[[nodiscard]] std::optional<CorrectionDiagnostic> bounded_disturbance_delta(
  const ActuationCalibration & calibration, const Matrix3dRowMajor & rotation_ned_from_frd,
  const Vector3d & disturbance_ned_m_s2, const Vector3d & disturbance_frd_rad_s2,
  const CorrectionLimits & limits, const SixAxes & previous, double fraction, double dt_s) noexcept;

}  // namespace pregme
