#pragma once

#include "pregme_core/sample_history.hpp"

#include <array>
#include <cstdint>

#include "pregme_core/envelope.hpp"
#include "pregme_core/eso.hpp"
#include "pregme_core/known_input.hpp"
#include "pregme_core/preset_trajectory.hpp"
#include "pregme_core/types.hpp"

namespace pregme
{

struct TrackingConfig {
  EnvelopeParameters envelope{};
  Vector3d preset_c{};
  Vector3d lambda{};
  Vector3d gain{};
  EsoConfig eso{};
};

struct FullControlConfig {
  double mass_kg{};
  Matrix3dRowMajor inertia_frd_kg_m2{};
  TrackingConfig position{};
  TrackingConfig attitude{};
  double derivative_cutoff_hz{20.0};
  double thrust_n_per_unit{};
  Vector3d torque_nm_per_unit{};
  std::int64_t clip_duration_ms{500};
  std::uint64_t input_match_tolerance_us{60000};
  double thrust_limit{};
  Vector3d torque_limit{};
  double thrust_rate_per_s{};
  Vector3d torque_rate_per_s{};
  double takeoff_height_m{1.0};
  double takeoff_time_s{5.0};
  double hover_time_s{4.0};
  Vector3d translation_ned_m{0.35, 0.0, 0.0};
  double yaw_change_rad{0.25};
  double maneuver_time_s{5.0};
};

struct ForceResult {
  Vector3d force_ned_n{};
  Vector3d sliding{};
};

struct AttitudeError {
  Vector3d quaternion_vector{};
  Vector3d quaternion_vector_dot{};
  Vector3d omega_error{};
};

struct FullControlSample {
  InputState state{};
  bool landed{};
  std::uint64_t publication_us{};
};

enum ControlLimit : std::uint8_t {
  LimitRoll = 1U, LimitPitch = 2U, LimitYaw = 4U, LimitCollective = 8U,
  LimitHeadroom = 16U, LimitSlew = 32U
};

struct ControlLimits {
  // FRD torque xyz, then positive collective.
  std::array<double, 4> raw{};
  std::uint8_t flags{};
  std::uint8_t sustained{};
};

class ClippingMonitor
{
public:
  std::uint8_t update(std::uint64_t sample_us, std::uint8_t flags, std::uint64_t duration_us) noexcept;
private:
  std::array<std::uint64_t, 5> since_us_{};
  std::uint64_t last_us_{};
  std::uint8_t sustained_{};
};

struct ObserverPairing {
  EsoUpdate estimate{};
  std::uint64_t measurement_us{}, orientation_us{}, input_first_us{}, input_last_us{};
  double dt_s{};
};

struct FullControlResult {
  ObserverPairing position_pairing{}, attitude_pairing{};
  std::uint32_t failure_fault{};
  ControlLimits limits{};
  const char * failure_stage{};
  ControlOutput previous_command{};
  ControlOutput command{};
  PositionReference reference{};
  InputState aligned_state{};
  double dt_s{};
  double elapsed_s{};
  Vector3d position_error{};
  Vector3d velocity_error{};
  Vector3d position_envelope{};
  Vector3d position_beta0{};
  Vector3d position_beta_dot0{};
  Vector3d position_beta{};
  Vector3d position_beta_dot{};
  Vector3d position_beta_ddot{};
  std::array<double, 4> desired_quaternion_wxyz{1.0, 0.0, 0.0, 0.0};
  Vector3d desired_omega{};
  Vector3d desired_omega_dot{};
  Vector3d attitude_error_qv{};
  Vector3d attitude_error_qv_dot{};
  Vector3d attitude_envelope{};
  Vector3d attitude_beta0{};
  Vector3d attitude_beta_dot0{};
  Vector3d attitude_beta{};
  Vector3d attitude_beta_dot{};
  Vector3d attitude_beta_ddot{};
  Vector3d force_ned_n{};
  Vector3d torque_frd_nm{};
  Vector3d position_margin{};
  Vector3d attitude_margin{};
  Vector3d position_sliding{};
  Vector3d attitude_sliding{};
  Vector3d position_disturbance{};
  Vector3d attitude_disturbance{};
};

[[nodiscard]] bool is_valid(const FullControlConfig & config) noexcept;
[[nodiscard]] inline bool algorithm_ready(const FullControlConfig & config) noexcept
{
  return is_valid(config);
}

[[nodiscard]] ForceResult position_force(
  double mass_kg, const TrackingConfig & config, const Vector3d & error,
  const Vector3d & error_dot, const Vector3d & beta, const Vector3d & beta_dot,
  const Vector3d & beta_ddot, const Vector3d & desired_acceleration,
  const Vector3d & disturbance) noexcept;

// Rotations are row-major FRD-to-NED matrices. The reference rates are in desired FRD.
[[nodiscard]] bool attitude_error(
  const Matrix3dRowMajor & rotation, const Matrix3dRowMajor & desired,
  const Vector3d & omega, const Vector3d & desired_omega, AttitudeError & output) noexcept;

[[nodiscard]] bool attitude_torque(
  const Matrix3dRowMajor & rotation, const Matrix3dRowMajor & desired,
  const Matrix3dRowMajor & inertia, const TrackingConfig & config,
  const Vector3d & omega, const Vector3d & desired_omega, const Vector3d & desired_omega_dot,
  const Vector3d & beta, const Vector3d & beta_dot, const Vector3d & beta_ddot,
  const Vector3d & disturbance, Vector3d & torque_nm) noexcept;

[[nodiscard]] ControlOutput normalized_command(
  const FullControlConfig & config, double thrust_n, const Vector3d & torque_nm,
  const ControlOutput & previous, double dt, ControlLimits * limits = nullptr) noexcept;

class FullController
{
public:
  explicit FullController(const FullControlConfig & config) noexcept;
  void reset() noexcept;
  void reset_tracking() noexcept;
  // Passive observer warmup never produces a candidate or changes the output limiter.
  [[nodiscard]] bool observe(const InputState & state, FullControlResult & result) noexcept;
  // Read-only candidate evaluation using an external reference and external observer estimates.
  [[nodiscard]] bool evaluate_candidate(
    const InputState & state, const PositionReference & reference,
    const ObserverPairing & position_obs, const ObserverPairing & attitude_obs,
    FullControlResult & result) noexcept;
  void reset_observers() noexcept;
  [[nodiscard]] bool initialize_hover(
    const PositionReference & reference, const ControlOutput & native,
    std::uint64_t native_publication_us, std::uint64_t now_us) noexcept;
  [[nodiscard]] bool step(
    const FullControlSample & sample, FullControlResult & result) noexcept;
  void commit(const ControlOutput & command) noexcept {previous_ = command;}
  void record_attitude(const std::array<float, 4> & q, std::uint64_t stamp) noexcept
  {orientation_history_.record(q, stamp);}
  void record_position(const std::array<float, 3> & position,
    const std::array<float, 3> & velocity, std::uint64_t stamp) noexcept
  {position_history_.record({position, velocity}, stamp);}
  void record_applied(const ControlOutput & command, std::uint64_t effective_us) noexcept
  {input_history_.record(command, effective_us);}


private:
  struct PositionObservation {
    std::array<float, 3> position{}, velocity{};
  };
  bool update_observers(const InputState & state, FullControlResult & result) noexcept;
  bool align_state(InputState & state) noexcept;
  bool compute_control_law(
    const InputState & state, const Matrix3dRowMajor & actual_rotation,
    const Vector3d & body_omega, std::uint64_t stamp, bool first, double dt,
    double elapsed, FullControlResult & result) noexcept;
  SampleHistory<PositionObservation> position_history_;
  SampleHistory<std::array<float, 4>> orientation_history_;
  SampleHistory<ControlOutput> input_history_;
  SampleHistory<std::array<float, 3>> omega_history_;
  ObserverPairing position_pairing_{}, attitude_pairing_{};
  FullControlConfig config_{};
  ActuationCalibration calibration_{};
  VariableGainEso position_eso_;
  VariableGainEso attitude_eso_;
  PresetTrajectoryParameters position_preset_{};
  PresetTrajectoryParameters attitude_preset_{};
  Vector3d origin_{};
  double yaw_origin_{};
  std::uint64_t start_us_{};
  std::uint64_t last_us_{};
  std::array<double, 4> desired_quaternion_{1.0, 0.0, 0.0, 0.0};
  Vector3d desired_omega_{};
  Vector3d desired_omega_dot_{};
  ClippingMonitor clipping_{};
  ControlOutput previous_{};
  PositionReference hover_reference_{};
  std::uint64_t native_publication_us_{};
  bool hover_session_{};
  bool was_landed_{true};
  bool configured_{};
};

}  // namespace pregme
