#pragma once

#include <cmath>
#include <cstdint>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

struct EnvelopeParameters {
  Vector3d rho_0{};
  Vector3d rho_inf{};
  Vector3d l{};
};

[[nodiscard]] inline bool is_valid(const EnvelopeParameters & parameters) noexcept
{
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(parameters.rho_0[axis]) ||
      !std::isfinite(parameters.rho_inf[axis]) || !std::isfinite(parameters.l[axis]) ||
      parameters.rho_inf[axis] <= 0.0 ||
      parameters.rho_0[axis] <= parameters.rho_inf[axis] || parameters.l[axis] <= 0.0)
    {
      return false;
    }
  }
  return true;
}

[[nodiscard]] inline bool envelope(
  const EnvelopeParameters & parameters, const double time_s, Vector3d & value) noexcept
{
  if (!is_valid(parameters) || !std::isfinite(time_s) || time_s < 0.0) {
    return false;
  }
  Vector3d candidate{};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    const double decay = std::exp(-parameters.l[axis] * time_s);
    candidate[axis] =
      (parameters.rho_0[axis] - parameters.rho_inf[axis]) * decay +
      parameters.rho_inf[axis];
    if (!std::isfinite(candidate[axis])) {
      return false;
    }
  }
  value = candidate;
  return true;
}

[[nodiscard]] inline bool envelope_dot(
  const EnvelopeParameters & parameters, const double time_s, Vector3d & value) noexcept
{
  if (!is_valid(parameters) || !std::isfinite(time_s) || time_s < 0.0) {
    return false;
  }
  Vector3d candidate{};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    candidate[axis] = -parameters.l[axis] *
      (parameters.rho_0[axis] - parameters.rho_inf[axis]) *
      std::exp(-parameters.l[axis] * time_s);
    if (!std::isfinite(candidate[axis])) {
      return false;
    }
  }
  value = candidate;
  return true;
}

}  // namespace pregme
