# 三种模式并行计算，四路顺序为右前、左后、左前、右后。所有时间均为开机后微秒。
uint64 timestamp
uint64 timestamp_pwm
uint64 timestamp_sensor # TFC processing time, not hardware sampling time
uint64 timestamp_attitude # vehicle_attitude.timestamp_sample
uint64 timestamp_position
uint64 timestamp_gyro
# 相对本轮发布时间的数据年龄，单位秒。-1 表示无时间戳或时间戳超前。
float32 pwm_age
float32 sensor_age
float32 attitude_age
float32 position_age
float32 gyro_age
float32[4] pwm_us
float32[4] thrust_pwm # N
float32[4] thrust_sensor # N, retains TFC manual bias
float32[4] thrust_fusion # N
float32[3] force_body_pwm # FRD, N
float32[3] force_body_sensor
float32[3] force_body_fusion
float32[3] force_pwm # NED, N
float32[3] force_sensor
float32[3] force_fusion
float32[3] torque_pwm # FRD, N*m
float32[3] torque_sensor
float32[3] torque_fusion
float32 fusion_p # N^2
float32 fusion_r # N^2
float32 fusion_gain # K, used only if fusion valid
int32 thrust_mode
int32 pwm_instance
# 有效位定义为 bit0 PWM、bit1 传感器、bit2 融合。无效时对应结果置零。
uint8 thrust_valid_mask # Includes body force
uint8 force_valid_mask # NED
uint8 torque_valid_mask # FRD
bool attitude_valid
bool ground_test
bool integration_allowed # Flight/ground gate only, see each AF topic for valid data
