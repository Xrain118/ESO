#pragma once

#include <cmath>

namespace pregme
{

// 仅使用负指数计算 sech，避免论文式 (4) 在大误差下计算 exp(+e) 溢出。
[[nodiscard]] inline double sech_from_negative_exp(const double error) noexcept
{
  // exp(-746) 已小于最小双精度次正规数的一半，避免极大创新触发下溢标志。
  if (std::abs(error) >= 746.0) {return 0.0;}
  const double exp_negative = std::exp(-std::abs(error));
  return 2.0 * exp_negative / (1.0 + exp_negative * exp_negative);
}

// 论文式 (4) 的稳定等价形式；A-01 约定直接代入带单位误差的 SI 数值。
[[nodiscard]] inline double variable_gain(
  const double error, const double w, const double d) noexcept
{
  return error / (w + 0.5 * d * sech_from_negative_exp(error));
}

[[nodiscard]] inline double variable_gain_small_error_slope(
  const double w, const double d) noexcept
{
  return 1.0 / (w + 0.5 * d);
}

}  // namespace pregme
