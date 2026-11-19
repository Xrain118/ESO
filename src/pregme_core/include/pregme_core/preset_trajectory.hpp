#pragma once

#include <cmath>
#include <cstdint>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

struct PresetTrajectoryParameters {
  Vector3d beta_0{};
  Vector3d beta_dot_0{};
  Vector3d l{};
  Vector3d c{};
};

[[nodiscard]] inline bool is_valid(const PresetTrajectoryParameters & parameters) noexcept
{
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(parameters.beta_0[axis]) ||
      !std::isfinite(parameters.beta_dot_0[axis]) || !std::isfinite(parameters.l[axis]) ||
      !std::isfinite(parameters.c[axis]) || parameters.l[axis] <= 0.0 ||
      parameters.c[axis] <= 0.0)
    {
      return false;
    }
  }
  return true;
}

[[nodiscard]] inline bool preset_trajectory_b(
  const PresetTrajectoryParameters & parameters, Vector3d & value) noexcept
{
  if (!is_valid(parameters)) {
    return false;
  }
  Vector3d candidate{};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    candidate[axis] =
      parameters.l[axis] * parameters.beta_0[axis] + parameters.beta_dot_0[axis];
    if (!std::isfinite(candidate[axis])) {
      return false;
    }
  }
  value = candidate;
  return true;
}

namespace detail
{

enum class PresetDerivative : std::uint8_t {Value = 0, First = 1, Second = 2};

[[nodiscard]] inline bool evaluate_preset_trajectory(
  const PresetTrajectoryParameters & parameters, const double time_s,
  const PresetDerivative derivative, Vector3d & value) noexcept
{
  Vector3d b{};
  if (!std::isfinite(time_s) || time_s < 0.0 || !preset_trajectory_b(parameters, b)) {
    return false;
  }

  constexpr double c_limit_threshold = 1.0e-6;
  Vector3d candidate{};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    const double beta_0 = parameters.beta_0[axis];
    const double l = parameters.l[axis];
    const double c = parameters.c[axis];
    const double decay_l = std::exp(-l * time_s);

    if (c < c_limit_threshold) {
      const double linear = beta_0 + b[axis] * time_s;
      if (derivative == PresetDerivative::Value) {
        candidate[axis] = linear * decay_l;
      } else if (derivative == PresetDerivative::First) {
        candidate[axis] = (b[axis] - l * linear) * decay_l;
      } else {
        candidate[axis] = (l * l * linear - 2.0 * l * b[axis]) * decay_l;
      }
    } else {
      const double decay_lc = std::exp(-(l + c) * time_s);
      const double one_minus_decay_c = -std::expm1(-c * time_s);
      if (derivative == PresetDerivative::Value) {
        candidate[axis] =
          (beta_0 + b[axis] * one_minus_decay_c / c) * decay_l;
      } else if (derivative == PresetDerivative::First) {
        candidate[axis] = -l * beta_0 * decay_l + b[axis] * decay_lc -
          b[axis] * l * one_minus_decay_c * decay_l / c;
      } else {
        candidate[axis] = l * l * beta_0 * decay_l -
          b[axis] * (2.0 * l + c) * decay_lc +
          b[axis] * l * l * one_minus_decay_c * decay_l / c;
      }
    }
    if (!std::isfinite(candidate[axis])) {
      return false;
    }
  }
  value = candidate;
  return true;
}

}  // namespace detail

[[nodiscard]] inline bool preset_trajectory(
  const PresetTrajectoryParameters & parameters, const double time_s,
  Vector3d & value) noexcept
{
  return detail::evaluate_preset_trajectory(
    parameters, time_s, detail::PresetDerivative::Value, value);
}

[[nodiscard]] inline bool preset_trajectory_dot(
  const PresetTrajectoryParameters & parameters, const double time_s,
  Vector3d & value) noexcept
{
  return detail::evaluate_preset_trajectory(
    parameters, time_s, detail::PresetDerivative::First, value);
}

[[nodiscard]] inline bool preset_trajectory_ddot(
  const PresetTrajectoryParameters & parameters, const double time_s,
  Vector3d & value) noexcept
{
  return detail::evaluate_preset_trajectory(
    parameters, time_s, detail::PresetDerivative::Second, value);
}

}  // namespace pregme
