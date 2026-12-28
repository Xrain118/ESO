#pragma once

#include "pregme_core/algorithm_contract.hpp"

namespace pregme::tri
{
// 取自 TriVectorConfig.hpp 与 ControlAllocationTriVector.cpp，仅描述分配器尺度。
inline constexpr double accel_scale = 24.5;
inline constexpr double force_scale = 8.0 * accel_scale;
inline constexpr Vector3d torque_scale{38.0, 38.0, 25.0};
}  // namespace pregme::tri
