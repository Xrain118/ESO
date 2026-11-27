#pragma once

#include <cmath>
#include <cstdint>

namespace pregme
{
struct HoverAdmissionConfig {
  bool enabled{false};
  std::uint64_t duration_us{1000000};
  std::uint64_t max_age_us{60000};
  double position_innovation_m_s{0.05};
  double attitude_innovation_rad_s{0.05};
  double speed_m_s{0.2};
  double rate_rad_s{0.2};
  double tilt_rad{0.2};
  double reference_error_m{0.15};
};

enum HoverDenial : std::uint32_t {
  HoverDisabled = 1U, HoverNativeControl = 2U, HoverStaleInput = 4U,
  HoverNativePair = 8U, HoverReference = 16U, HoverObserver = 32U,
  HoverMotion = 64U, HoverSettling = 128U
};

struct HoverAdmissionInputs {
  bool native_control{}, fresh{}, paired{}, reference_valid{}, observers_valid{};
  double position_innovation{}, attitude_innovation{}, speed{}, rate{}, tilt{}, reference_error{};
  std::uint64_t sample_us{};
};

inline bool is_valid(const HoverAdmissionConfig & c) noexcept
{
  return c.duration_us >= 500000 && c.duration_us <= 10000000 &&
    c.max_age_us >= 10000 && c.max_age_us <= 150000 &&
    std::isfinite(c.position_innovation_m_s) && c.position_innovation_m_s > 0 && c.position_innovation_m_s <= 0.2 &&
    std::isfinite(c.attitude_innovation_rad_s) && c.attitude_innovation_rad_s > 0 && c.attitude_innovation_rad_s <= 0.2 &&
    std::isfinite(c.speed_m_s) && c.speed_m_s > 0 && c.speed_m_s <= 0.5 &&
    std::isfinite(c.rate_rad_s) && c.rate_rad_s > 0 && c.rate_rad_s <= 0.5 &&
    std::isfinite(c.tilt_rad) && c.tilt_rad > 0 && c.tilt_rad <= 0.35 &&
    std::isfinite(c.reference_error_m) && c.reference_error_m > 0 && c.reference_error_m <= 0.3;
}

class HoverAdmission
{
public:
  explicit HoverAdmission(const HoverAdmissionConfig & config = {}) : config_(config) {}
  std::uint32_t update(const HoverAdmissionInputs & s) noexcept
  {
    std::uint32_t reasons = 0;
    const auto within = [](double value, double bound) {
        return std::isfinite(value) && value >= 0 && value <= bound;
      };
    if (!config_.enabled || !is_valid(config_)) {reasons |= HoverDisabled;}
    if (!s.native_control) {reasons |= HoverNativeControl;}
    if (!s.fresh) {reasons |= HoverStaleInput;}
    if (!s.paired) {reasons |= HoverNativePair;}
    if (!s.reference_valid || !within(s.reference_error, config_.reference_error_m)) {reasons |= HoverReference;}
    if (!s.observers_valid || !within(s.position_innovation, config_.position_innovation_m_s) ||
      !within(s.attitude_innovation, config_.attitude_innovation_rad_s)) {reasons |= HoverObserver;}
    if (!within(s.speed, config_.speed_m_s) || !within(s.rate, config_.rate_rad_s) ||
      !within(s.tilt, config_.tilt_rad)) {reasons |= HoverMotion;}
    if (s.sample_us == 0 || s.sample_us < last_us_ ||
      (last_us_ && s.sample_us - last_us_ > config_.max_age_us)) {reasons |= HoverStaleInput;}
    if (reasons) {since_us_ = 0;}
    else if (!since_us_) {since_us_ = s.sample_us;}
    last_us_ = s.sample_us;
    if (!reasons && s.sample_us - since_us_ < config_.duration_us) {reasons |= HoverSettling;}
    return reasons;
  }
  void reset() noexcept {since_us_ = last_us_ = 0;}
  std::uint64_t since_us() const noexcept {return since_us_;}
private:
  HoverAdmissionConfig config_;
  std::uint64_t since_us_{}, last_us_{};
};
}  // namespace pregme
