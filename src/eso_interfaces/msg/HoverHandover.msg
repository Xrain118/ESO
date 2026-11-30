# Independent hover admission and handover audit. Phase: 0 warming, 1 ready,
# 2 admitted/waiting allocation-only, 3 active, 4 rejected, 5 latched.
uint64 timestamp
uint64 timestamp_sample
uint8 phase
uint32 denial_flags
uint64 converged_since
uint64 position_sample
uint64 attitude_sample
bool position_valid
bool attitude_valid
float64[3] position_innovation
float64[3] attitude_innovation
uint64 native_sample
uint64 native_publication
uint64 allocation_timestamp
float32[4] native_command
float64[3] reference_position
float64 reference_yaw
uint64 admission_timestamp
uint64 first_heartbeat
uint64 first_output
