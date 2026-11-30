# All timestamps use the PX4 sampling clock. Inputs are allocator-effective times.
uint64 timestamp_sample
uint64 position_sample
uint64 position_orientation_sample
uint64 position_input_first
uint64 position_input_last
uint64 attitude_sample
uint64 attitude_input_first
uint64 attitude_input_last
float64 position_dt_s
float64 attitude_dt_s
bool position_valid
bool attitude_valid
bool position_integrated
bool attitude_integrated
bool sent
