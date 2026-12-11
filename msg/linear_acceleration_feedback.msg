uint64 timestamp # Publication time since system start in us

float32[3] acceleration # Measured acceleration in NED, m/s^2
float32[3] acceleration_sp # Desired acceleration in NED, m/s^2
float32[3] force_est # Equivalent inertial force in NED, N
float32[3] force_sp # Desired force excluding gravity in NED, N
float32[3] force_error # Raw force residual in NED, N
float32[3] force_error_lp # Low-pass diagnostic residual in NED, N
float32[3] force_af # Integrated force compensation in NED, N

float32 mass # kg
float32 dt # s
bool data_valid
