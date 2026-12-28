#pragma once

#include "pregme_core/eso.hpp"
#include "pregme_core/tracking.hpp"
#include "pregme_core/tri_contract.hpp"

namespace pregme
{

// M2 双精度物理量与 Tri 11002 归一化量之间的离线诊断，不含分配逻辑。
struct TriProjection {
  Vector3d thrust_ned{}, torque_frd{}, force_frd_n{};
  std::array<bool, 6> outside_unit_range{};
  bool positive_down{};
};

struct TriKnownInput {
  Vector3d acceleration_ned_m_s2{}, torque_frd_nm{};
};

[[nodiscard]] std::optional<TriProjection> project_tri(
  const Vector3d & t_ned_n, const Vector3d & torque_frd_nm,
  const Matrix3dRowMajor & rotation_ned_from_frd) noexcept;

[[nodiscard]] std::optional<TriKnownInput> tri_native_inputs(
  const Vector3d & thrust_ned, const Vector3d & torque_frd) noexcept;

struct TriPositionConfig {
  EsoConfig eso{};
  EnvelopeParameters envelope{};
  Vector3d c{};
  TrackingGains gains{};
  double mass_kg{};  // 模型质量，绝不由分配器常量填充
};

struct TriPositionSample {
  std::uint64_t timestamp_sample_us{};
  PositionReference reference{};
  Vector3d position_ned_m{}, velocity_ned_m_s{};
  Vector3d thrust_ned{}, torque_frd{};
};

enum class TriSegmentStatus {
  Initialized, Integrated, Duplicate, HorizontalPositionUnset, InvalidReference,
  InvalidTimestamp, TimestampRegression, InvalidInput, InvalidConfiguration,
  DtOutOfRange, OutsideEnvelope
};

struct TriPositionValues {
  double elapsed_s{};
  TriKnownInput known{};
  EsoEstimate estimate{};
  Vector3d error_m{};
  PerformanceSample performance{};
  PositionTracking tracking{};
};

struct TriPositionUpdate {
  TriSegmentStatus status;
  std::optional<TriPositionValues> values;
};

// 每拍已配对一个新 S 和一个新 T。身份、时钟纪元、新鲜度及分配健康属于上游。
// 未锁定或失效时结束当前段，保留去重时间戳。显式 reset 才允许新纪元。
class TriPositionSegments
{
public:
  explicit TriPositionSegments(const TriPositionConfig & config) noexcept;
  void reset() noexcept;
  [[nodiscard]] TriPositionUpdate update(const TriPositionSample & sample) noexcept;

private:
  TriPositionUpdate stop(TriSegmentStatus status) noexcept;
  TriPositionConfig config_;
  VariableGainEso eso_;
  std::uint64_t last_s_{}, last_t_{}, start_{};
  Vector3d error0_{}, rate0_{};
};

}  // namespace pregme
