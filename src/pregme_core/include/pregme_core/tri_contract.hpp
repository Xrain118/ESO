#pragma once

#include <cmath>
#include <cstdint>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

// Tri 原生输入快照。推力与力矩异步到达，分配残差还有独立的发布时间。
// 不兼容 NativeControlObservation 的 FRD 推力，禁止用零时间戳表示有效样本。
struct TriNativeControlObservation {
  Vector3d thrust_ned_normalized{};
  Vector3d torque_frd_normalized{};
  Vector3d unallocated_thrust_ned_normalized{};
  Vector3d unallocated_torque_frd_normalized{};
  std::uint64_t thrust_timestamp_sample_us{};
  std::uint64_t torque_timestamp_sample_us{};
  std::uint64_t allocator_timestamp_us{};
};

enum class TriReferenceKind : std::uint8_t {
  Invalid,
  HorizontalPositionUnset,
  Complete,
};

// 仅区分 POSCTL 参考字段形态。双 NaN 不能证明飞行意图，也不授予跟踪或影子许可。
// 消息先通过时间、模式及新鲜度检查。缺失位置不能用测量、零或前值代填。
[[nodiscard]] inline TriReferenceKind classify_tri_reference(
  const PositionReference & reference) noexcept
{
  const auto & p = reference.position_ned_m;
  if (reference.timestamp_us == 0 || !std::isfinite(p[2]) ||
    !std::isfinite(reference.yaw_ned_rad) || !std::isfinite(reference.yawspeed_ned_rad_s))
  {
    return TriReferenceKind::Invalid;
  }
  for (const auto v : reference.velocity_ned_m_s) {
    if (!std::isfinite(v)) {return TriReferenceKind::Invalid;}
  }
  for (const auto a : reference.acceleration_ned_m_s2) {
    if (!std::isfinite(a)) {return TriReferenceKind::Invalid;}
  }
  if (std::isfinite(p[0]) && std::isfinite(p[1])) {return TriReferenceKind::Complete;}
  if (std::isnan(p[0]) && std::isnan(p[1])) {return TriReferenceKind::HorizontalPositionUnset;}
  return TriReferenceKind::Invalid;
}

}  // namespace pregme
