#pragma once

#include <cstdint>
#include <cstddef>

#include "pregme_core/algorithm_contract.hpp"

namespace pregme
{

// 数值顺序与 M2 黄金数据契约一致；InvalidConfiguration 为 C++ 独有状态。
enum class EsoStatus : std::uint8_t {
  Initialized = 0,
  Integrated = 1,
  Duplicate = 2,
  InvalidZeroTimestamp = 3,
  TimestampRegression = 4,
  DtOutOfRange = 5,
  NonfiniteInput = 6,
  NeedsReset = 7,
  InvalidConfiguration = 8,
};

[[nodiscard]] const char * to_string(EsoStatus status) noexcept;

struct EsoConfig {
  Vector3d alpha{};
  Vector3d epsilon{};
  double w{0.0};
  double d{0.0};
  double minimum_period_s{0.0};
  double maximum_period_s{0.0};
};

[[nodiscard]] bool is_valid(const EsoConfig & config) noexcept;

struct EsoEstimate {
  Vector3d h{};
  Vector3d innovation{};
  Vector3d disturbance_hat{};
};

struct EsoUpdate {
  EsoStatus status{EsoStatus::NeedsReset};
  EsoEstimate estimate{};
  bool valid{false};
  bool integrated{false};
};

struct EsoInputSegment {
  std::uint64_t end_us{};
  Vector3d input{};
};

// 论文式 (3)(4) 的两个无状态内核。失败时不修改输出参数。
[[nodiscard]] bool variable_gain_eso_rk4_step(
  const EsoConfig & config, const Vector3d & h, const Vector3d & held_y,
  const Vector3d & held_u, double dt, Vector3d & next_h) noexcept;

[[nodiscard]] bool variable_gain_eso_estimate(
  const EsoConfig & config, const Vector3d & h, const Vector3d & y,
  EsoEstimate & estimate) noexcept;

// 位置式 (7) 与姿态式 (14) 共用此状态机，通道差异只来自配置和字段命名。
class VariableGainEso
{
public:
  explicit VariableGainEso(const EsoConfig & config) noexcept;

  // By default u is held from this sample forward. A caller with actuator history
  // can instead supply the input that was applied over the elapsed interval.
  [[nodiscard]] EsoUpdate update(
    const Vector3d & y, const Vector3d & u, std::uint64_t timestamp_us,
    bool input_for_elapsed_interval = false) noexcept;
  void reset() noexcept;
  // Piecewise effective input over (previous measurement, timestamp_us].
  // All segments are validated before advancing any observer state.
  [[nodiscard]] EsoUpdate update_interval(
    const Vector3d & y, std::uint64_t timestamp_us,
    const EsoInputSegment * segments, std::size_t count) noexcept;

  [[nodiscard]] bool initialized() const noexcept {return initialized_;}
  [[nodiscard]] bool needs_reset() const noexcept {return needs_reset_;}
  [[nodiscard]] bool configuration_valid() const noexcept {return configuration_valid_;}

private:
  [[nodiscard]] EsoUpdate fault(EsoStatus status) noexcept;

  EsoConfig config_{};
  EsoEstimate cached_estimate_{};
  Vector3d held_y_{};
  Vector3d held_u_{};
  std::uint64_t last_timestamp_us_{0};
  bool configuration_valid_{false};
  bool initialized_{false};
  bool needs_reset_{false};
};

static_assert(sizeof(VariableGainEso) <= 256, "ESO 状态不得超过 256 字节");

}  // namespace pregme
