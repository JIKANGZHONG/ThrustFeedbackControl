uint64 timestamp # Publication time since system start in us

float32[3] angular_velocity # FRD, rad/s
float32[3] angular_acceleration # KF, FRD, rad/s^2
float32[3] torque_sp # Desired moment in FRD, N*m
float32[3] torque_est # Estimated dynamic moment in FRD, N*m
float32[3] torque_error # Selected moment residual in FRD, N*m
float32[3] torque_error_lp # Low-pass diagnostic residual in FRD, N*m
float32[3] torque_af # Integrated moment compensation in FRD, N*m

float32 dt # s
bool data_valid # Selected residual valid, independent of ground gate

# 三路诊断残差与本轮旋翼重构共用 timestamp。timestamp_sample 为运动主样本。
uint64 timestamp_sample
float32[3] torque_error_pwm
float32[3] torque_error_sensor
float32[3] torque_error_fusion
uint8 valid_mask # bit 0 PWM, bit 1 sensor, bit 2 fusion
int32 thrust_mode # AF_THRUST_MODE, never falls back
bool setpoint_valid # Legacy setpoint diagnostics only
bool integration_active # Compensation enabled and selected input valid
float32 integration_dt # s, zero at reset, first sample or inhibited
