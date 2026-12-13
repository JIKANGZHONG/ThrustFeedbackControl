uint64 timestamp # Publication time since system start in us

float32[3] acceleration # Raw measured acceleration in NED, m/s^2
float32[3] acceleration_sp # Desired acceleration in NED, m/s^2
float32[3] force_est # LPF inertial force in NED, N
float32[3] force_sp # Desired force excluding gravity in NED, N
float32[3] force_error # Selected force residual in NED, N
float32[3] force_error_lp # Low-pass diagnostic residual in NED, N
float32[3] force_af # Integrated force compensation in NED, N

float32 mass # kg
float32 dt # s
bool data_valid # Selected residual valid, independent of ground gate

# 三路诊断残差与本轮旋翼重构共用 timestamp。timestamp_sample 为运动主样本。
uint64 timestamp_sample
float32[3] acceleration_lpf # NED, m/s^2
float32[3] force_error_pwm
float32[3] force_error_sensor
float32[3] force_error_fusion
uint8 valid_mask # bit 0 PWM, bit 1 sensor, bit 2 fusion
int32 thrust_mode # AF_THRUST_MODE, never falls back
bool setpoint_valid # Legacy setpoint diagnostics only
bool integration_active # Compensation enabled and selected input valid
float32 integration_dt # s, zero at reset, first sample or inhibited
