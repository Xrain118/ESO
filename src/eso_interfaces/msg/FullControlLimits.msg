# One normalized mode 3 candidate, including the sample rejected by clipping protection.
uint8 ROLL=1
uint8 PITCH=2
uint8 YAW=4
uint8 COLLECTIVE=8
uint8 HEADROOM=16
uint8 SLEW=32
uint64 timestamp_sample
float64[3] force_ned_n
float64[3] torque_frd_nm
# Both vectors use FRD torque xyz followed by positive collective.
float64[4] raw
float32[4] candidate
uint8 flags
uint8 sustained
bool sent
