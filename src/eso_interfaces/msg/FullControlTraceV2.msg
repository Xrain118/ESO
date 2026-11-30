# Extended backward-compatible per-sample diagnostics for Mode 3 full control
# and Mode 1 read-only shadow candidate evaluation.
# Legacy /eso/pregme/full_trace (FullControlTrace) remains unchanged for old bags.

uint8 MODE_SHADOW = 1
uint8 MODE_FULL_CONTROL = 3

uint64 timestamp
uint64 timestamp_sample
uint8 mode
bool candidate_valid
bool sent

# Step timing and aligned state used by the control law (PX4 microseconds).
float64 dt_s
float64 elapsed_s
uint64 position_sample
uint64 attitude_sample
float64[3] position_ned_m
float64[3] velocity_ned_m_s
float64[4] attitude_wxyz
float64[3] angular_velocity_frd_rad_s

# Reference used by this step (PX4 microseconds).
uint64 reference_timestamp
float64[3] reference_position_ned_m
float64[3] reference_velocity_ned_m_s
float64[3] reference_acceleration_ned_m_s2
float64 reference_yaw_ned_rad
float64 reference_yawspeed_ned_rad_s

# Position and attitude ESO states, innovations, disturbances, and causal pairing times.
uint8 position_eso_status
bool position_eso_valid
bool position_eso_integrated
uint64 position_orientation_sample
uint64 position_input_first
uint64 position_input_last
float64 position_eso_dt_s
float64[3] position_eso_h_ned_m_s
float64[3] position_eso_innovation_ned_m_s
float64[3] position_disturbance_ned_m_s2

uint8 attitude_eso_status
bool attitude_eso_valid
bool attitude_eso_integrated
uint64 attitude_input_first
uint64 attitude_input_last
float64 attitude_eso_dt_s
float64[3] attitude_eso_h_frd_rad_s
float64[3] attitude_eso_innovation_frd_rad_s
float64[3] attitude_disturbance_frd_rad_s2

# Envelopes, margins, preset error trajectories, errors, and sliding vectors.
float64[3] position_error_ned_m
float64[3] velocity_error_ned_m_s
float64[3] position_envelope_m
float64[3] position_envelope_margin_m
float64[3] position_beta0_m
float64[3] position_beta_dot0_m_s
float64[3] position_beta_m
float64[3] position_beta_dot_m_s
float64[3] position_beta_ddot_m_s2
float64[3] position_sliding_ned_m_s

float64[4] desired_quaternion_wxyz
float64[3] desired_omega_frd_rad_s
float64[3] desired_omega_dot_frd_rad_s2
float64[3] attitude_error_qv
float64[3] attitude_error_qv_dot_per_s
float64[3] attitude_envelope
float64[3] attitude_envelope_margin
float64[3] attitude_beta0
float64[3] attitude_beta_dot0_per_s
float64[3] attitude_beta
float64[3] attitude_beta_dot_per_s
float64[3] attitude_beta_ddot_per_s2
float64[3] attitude_sliding_per_s

# Physical demands, normalized previous/raw/candidate commands ([roll, pitch, yaw, +collective]), and limit/fault flags.
float64[3] force_ned_n
float64[3] torque_frd_nm
float32[4] previous_wrench
float64[4] raw_wrench
float32[4] candidate_wrench
uint8 limit_flags
uint8 sustained_clip_flags
uint32 fault_flags

# Read-only onboard IMU specific-force diagnostic snapshot (never gates ESO or control).
bool imu_valid
uint64 imu_sample
uint32 imu_integral_dt_us
uint8 imu_clipping
float32[3] imu_specific_force_frd_m_s2
