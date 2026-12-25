#include "pregme_core/safety_gate.hpp"

namespace pregme
{

bool SafetyGate::fresh(
  const std::int64_t now_ns, const std::int64_t received_ns,
  const std::int64_t timeout_ns) const noexcept
{
  return received_ns > 0 && now_ns >= received_ns && now_ns - received_ns <= timeout_ns;
}

SafetyDecision SafetyGate::evaluate(
  const std::int64_t requested_mode, const bool enable_control_output,
  const bool core_algorithm_ready, const SafetyInputs & inputs) const noexcept
{
  SafetyDecision decision{};

  if (requested_mode < static_cast<std::int64_t>(Mode::Native) ||
    requested_mode > static_cast<std::int64_t>(Mode::FullControl))
  {
    decision.fault_flags |= FaultInvalidMode;
    return decision;
  }

  decision.requested_mode = static_cast<Mode>(requested_mode);
  const bool shadow_or_active = decision.requested_mode != Mode::Native;
  const bool active_requested = decision.requested_mode == Mode::BoundedCompensation ||
    decision.requested_mode == Mode::FullControl;

  if (!inputs.local_position_valid ||
    !fresh(inputs.now_ns, inputs.local_position_received_ns, config_.state_timeout_ns))
  {
    decision.fault_flags |= FaultLocalPosition;
  }
  if (!inputs.attitude_valid ||
    !fresh(inputs.now_ns, inputs.attitude_received_ns, config_.state_timeout_ns))
  {
    decision.fault_flags |= FaultAttitude;
  }
  if (!inputs.angular_velocity_valid ||
    !fresh(inputs.now_ns, inputs.angular_velocity_received_ns, config_.state_timeout_ns))
  {
    decision.fault_flags |= FaultAngularVelocity;
  }
  auto status_timeout = config_.state_timeout_ns;
  if (decision.requested_mode == Mode::Native && config_.native_vehicle_status_timeout_ns > 0) {
    status_timeout = config_.native_vehicle_status_timeout_ns;
  } else if (decision.requested_mode == Mode::Shadow && config_.shadow_vehicle_status_timeout_ns > 0) {
    status_timeout = config_.shadow_vehicle_status_timeout_ns;
  }
  if (!inputs.vehicle_status_valid ||
    !fresh(inputs.now_ns, inputs.vehicle_status_received_ns, status_timeout))
  {
    decision.fault_flags |= FaultVehicleStatus;
  }
  if (!inputs.allocator_status_valid ||
    !fresh(inputs.now_ns, inputs.allocator_status_received_ns, config_.allocator_timeout_ns))
  {
    decision.fault_flags |= FaultAllocatorStatus;
  }
  if (shadow_or_active &&
    (!inputs.reference_valid ||
    !fresh(inputs.now_ns, inputs.reference_received_ns, config_.reference_timeout_ns)))
  {
    decision.fault_flags |= FaultReference;
  }
  if (shadow_or_active &&
    (!inputs.native_thrust_valid ||
    !fresh(inputs.now_ns, inputs.native_thrust_received_ns, config_.native_control_timeout_ns)))
  {
    decision.fault_flags |= FaultNativeThrust;
  }
  if (shadow_or_active &&
    (!inputs.native_torque_valid ||
    !fresh(inputs.now_ns, inputs.native_torque_received_ns, config_.native_control_timeout_ns)))
  {
    decision.fault_flags |= FaultNativeTorque;
  }
  if (!inputs.timestamp_monotonic) {
    decision.fault_flags |= FaultTimestamp;
  }
  if (inputs.estimator_reset) {
    decision.fault_flags |= FaultEstimatorReset;
  }
  if (!inputs.values_finite) {
    decision.fault_flags |= FaultNonFinite;
  }
  if (!inputs.parameters_valid) {
    decision.fault_flags |= FaultParameterInvalid;
  }
  if (inputs.failsafe) {
    decision.fault_flags |= FaultFailsafe;
  }

  if (active_requested) {
    if (!inputs.armed) {
      decision.fault_flags |= FaultNotArmed;
    }
    if (!inputs.offboard) {
      decision.fault_flags |= FaultNotOffboard;
    }
    if (inputs.reentry_required) {
      decision.fault_flags |= FaultReentryRequired;
    }
    if (inputs.has_placeholder && !inputs.placeholder_allowed) {
      decision.fault_flags |= FaultPlaceholderParameters;
    }
    if (inputs.has_placeholder && inputs.placeholder_allowed && !inputs.simulation_context_valid) {
      decision.fault_flags |= FaultSimulationContext;
    }
  }

  decision.inputs_valid = decision.fault_flags == FaultNone;

  if (decision.requested_mode == Mode::Native || decision.requested_mode == Mode::Shadow) {
    decision.active_mode = decision.requested_mode;
    return decision;
  }

  if (!core_algorithm_ready) {
    decision.fault_flags |= FaultAlgorithmUnavailable;
  }
  if (!enable_control_output) {
    decision.fault_flags |= FaultOutputDisabled;
  }

  decision.inputs_valid = decision.fault_flags == FaultNone;
  if (decision.inputs_valid) {
    decision.active_mode = decision.requested_mode;
    decision.publish_control = true;
  }
  return decision;
}

}  // namespace pregme
