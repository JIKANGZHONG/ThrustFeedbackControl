uint64 timestamp # Publication time since system start in us

float32[3] angular_velocity # FRD, rad/s
float32[3] angular_acceleration # FRD, rad/s^2
float32[3] torque_sp # Desired moment in FRD, N*m
float32[3] torque_est # Estimated dynamic moment in FRD, N*m
float32[3] torque_error # Raw moment residual in FRD, N*m
float32[3] torque_error_lp # Low-pass diagnostic residual in FRD, N*m
float32[3] torque_af # Integrated moment compensation in FRD, N*m

float32 dt # s
bool data_valid
