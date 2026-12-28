uint8 MODE_NATIVE = 0
uint8 MODE_SHADOW = 1
uint8 MODE_BOUNDED_COMPENSATION = 2
uint8 MODE_FULL_CONTROL = 3

uint32 VALID_LOCAL_POSITION = 1
uint32 VALID_ATTITUDE = 2
uint32 VALID_ANGULAR_VELOCITY = 4
uint32 VALID_VEHICLE_STATUS = 8
uint32 VALID_ALLOCATOR_STATUS = 16
uint32 VALID_REFERENCE = 32
uint32 VALID_NATIVE_THRUST = 64
uint32 VALID_NATIVE_TORQUE = 128

uint32 FAULT_INVALID_MODE = 1
uint32 FAULT_LOCAL_POSITION = 2
uint32 FAULT_ATTITUDE = 4
uint32 FAULT_ANGULAR_VELOCITY = 8
uint32 FAULT_VEHICLE_STATUS = 16
uint32 FAULT_ALLOCATOR_STATUS = 32
uint32 FAULT_TIMESTAMP = 64
uint32 FAULT_ESTIMATOR_RESET = 128
uint32 FAULT_NON_FINITE = 256
uint32 FAULT_ALGORITHM_UNAVAILABLE = 512
uint32 FAULT_OUTPUT_DISABLED = 1024
uint32 FAULT_REFERENCE = 2048
uint32 FAULT_NATIVE_THRUST = 4096
uint32 FAULT_NATIVE_TORQUE = 8192
uint32 FAULT_PARAMETER_INVALID = 16384
uint32 FAULT_PLACEHOLDER_PARAMETERS = 32768
uint32 FAULT_SIMULATION_CONTEXT = 65536
uint32 FAULT_NOT_ARMED = 131072
uint32 FAULT_NOT_OFFBOARD = 262144
uint32 FAULT_FAILSAFE = 524288
uint32 FAULT_REENTRY_REQUIRED = 1048576
uint32 FAULT_CONTROL_COMPUTATION = 2097152
uint32 FAULT_SUSTAINED_CONTROL_CLIPPING = 4194304
uint32 FAULT_ATTITUDE_ENVELOPE = 8388608
uint32 FAULT_TORQUE_SOLVE = 16777216
uint32 FAULT_GROUND_ADMISSION = 67108864
uint32 FAULT_OBSERVER_TIMING=134217728
uint32 FAULT_POSITION_ENVELOPE=268435456
uint32 FAULT_SUSTAINED_ALLOCATION_RESIDUAL = 33554432

uint64 timestamp
uint64 timestamp_sample
uint64 local_position_timestamp_sample
uint64 attitude_timestamp_sample
uint64 angular_velocity_timestamp_sample
uint64 vehicle_status_timestamp
uint64 allocator_timestamp
uint64 reference_timestamp
uint64 native_thrust_timestamp_sample
uint64 native_torque_timestamp_sample
uint8 requested_mode
uint8 active_mode
bool algorithm_ready
bool input_valid
bool output_enabled
bool has_placeholder
bool simulation_context_valid
uint32 validity_flags
uint32 fault_flags
uint32 reset_count
uint32 reset_reason_flags
string reason
string fixture_id
string parameter_set_sha256
string fixture_watermark
float32[3] position_ned
float32[3] velocity_ned
float32[4] attitude_wxyz
float32[3] angular_velocity_frd
float32[3] reference_position_ned
float32[3] reference_velocity_ned
float32[3] reference_acceleration_ned
float32 reference_yaw_ned
float32 reference_yawspeed_ned
float32[3] native_thrust_setpoint_frd
float32[3] native_torque_setpoint_frd
float32[3] thrust_setpoint_frd
float32[3] torque_setpoint_frd
bool offboard_preparing
# Tri 影子有效时为 ρ−|e|，推力需求为物理力 −T_vec，均按位置 ESO 戳解释。
float32[3] position_envelope_margin_m
float32[3] attitude_envelope_margin
float32[3] thrust_demand_ned_n
float32[3] torque_demand_frd_nm
float32[3] unallocated_thrust_frd
float32[3] unallocated_torque_frd

# Observer estimates for modes 1 and 2. Physical scales are identified by fixture_watermark.
float32[3] position_eso_h_v_ned_m_s
float32[3] position_eso_innovation_ned_m_s
float32[3] position_eso_disturbance_hat_ned_m_s2
uint8 position_eso_status
uint64 position_eso_timestamp_sample
float64 position_eso_dt_s

float32[3] attitude_eso_h_omega_frd_rad_s
float32[3] attitude_eso_innovation_frd_rad_s
float32[3] attitude_eso_disturbance_hat_frd_rad_s2
uint8 attitude_eso_status
uint64 attitude_eso_timestamp_sample
float64 attitude_eso_dt_s

uint32 eso_update_count
uint32 eso_fault_count
uint64 shadow_status_interval_ns

# PX4 samples matched to the latest valid observer updates, in microseconds.
uint64 position_eso_thrust_timestamp_sample
uint64 position_eso_attitude_timestamp_sample
uint64 attitude_eso_torque_timestamp_sample
