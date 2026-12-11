#include "acceleration_feedback.hpp"

namespace
{
constexpr hrt_abstime schedule_interval_us = 10000;
constexpr hrt_abstime timeout_us = 100000;
// 检查时间戳是否非零、未超前于当前时钟前数据年龄不超过100ms
bool fresh(hrt_abstime timestamp, hrt_abstime now)
{
	return timestamp != 0 && timestamp <= now && now - timestamp <= timeout_us;
}
// 检查主采样是否倒退，或相邻主采样间隔超过100ms
bool discontinuous(hrt_abstime sample, hrt_abstime previous)
{
	return previous != 0 && (sample < previous || sample - previous > timeout_us);
}
// 将采样时间戳转换为秒数，若前一个采样时间戳为零，则返回零
float interval(hrt_abstime sample, hrt_abstime previous)
{
	return previous == 0 ? 0.f : (sample - previous) * 1.e-6f;
}
}
// 构造函数，读取初始参数，并注册线/角加速度反馈的 uORB 发布者
AccelerationFeedback::AccelerationFeedback() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	configure();
	_linear_pub.advertise();
	_angular_pub.advertise();
}

void AccelerationFeedback::configure()
{
	// 配置线性加速度反馈需要的质量和增益
	if (_linear.configure(_mass.get(), _linear_rate.get())) {
		_linear_sample = 0;
	}
	// 配置旋翼模型参数，包括旋翼在 x 和 y 方向的距离、最大推力和偏航系数
	const AngularAccelerationFeedback::RotorModel model{
		{{_r1_x.get(), _r2_x.get(), _r3_x.get(), _r4_x.get()}},
		{{_r1_y.get(), _r2_y.get(), _r3_y.get(), _r4_y.get()}},
		_thrust_max.get(), _yaw_k.get()
	};
	// 配置角加速度反馈需要的惯性矩阵、增益和旋翼模型参数
	if (_angular.configure({{_jxx.get(), _jyy.get(), _jzz.get()}}, _angular_rate.get(), model)) {
		_angular_sample = 0;
	}
}

void AccelerationFeedback::Run()
{
	if (should_exit()) {
		ScheduleClear();
		const hrt_abstime now = hrt_absolute_time();
		invalidateLinear(now);
		invalidateAngular(now);
		exit_and_cleanup();
		return;
	}

	parameter_update_s parameter_update{};

	if (_parameter_update.update(&parameter_update)) {
		updateParams();
		configure();
	}
	// 更新位置，加速度期望，角速度，角加速度和推力的订阅数据
	_position_sub.update(&_position);
	_accel_sp_sub.update(&_accel_sp);
	_gyro_sub.update(&_gyro);
	_gyro_deriv_sub.update(&_gyro_deriv);
	_thrust_sub.update(&_thrust);
	const hrt_abstime now = hrt_absolute_time();
	// 如果加速度反馈未启用，则使线性和角加速度反馈无效
	if (_enable.get() != 1) {
		invalidateLinear(now);
		invalidateAngular(now);
		return;
	}
	// 更新线性和角加速度反馈
	updateLinear(now);
	updateAngular(now);
}

void AccelerationFeedback::invalidateLinear(hrt_abstime now)
{
	_linear.reset();
	_linear_sample = 0;

	if (_linear_valid) {
		linear_acceleration_feedback_s message{};
		message.timestamp = now;
		_linear_pub.publish(message);
		_linear_valid = false;
	}
}

void AccelerationFeedback::invalidateAngular(hrt_abstime now)
{
	_angular.reset();
	_angular_sample = 0;

	if (_angular_valid) {
		angular_acceleration_feedback_s message{};
		message.timestamp = now;
		_angular_pub.publish(message);
		_angular_valid = false;
	}
}

void AccelerationFeedback::updateLinear(hrt_abstime now)
{
	const hrt_abstime sample = _position.timestamp_sample;
	const af::Vector3 measured{{_position.ax, _position.ay, _position.az}};
	const af::Vector3 desired{{_accel_sp.acceleration[0], _accel_sp.acceleration[1], _accel_sp.acceleration[2]}};
	// 如果线性加速度反馈数据不新鲜，或者位置和加速度期望数据不新鲜，或者测量值和期望值不是有限的，则使线性加速度反馈无效
	if (!fresh(sample, now) || !fresh(_position.timestamp, now) || !fresh(_accel_sp.timestamp, now)
	    || !_position.v_xy_valid || !_position.v_z_valid || !af::isFinite(measured) || !af::isFinite(desired)) {
		invalidateLinear(now);
		return;
	}

	if (discontinuous(sample, _linear_sample)) {
		invalidateLinear(now);
		return;
	}

	if (sample == _linear_sample) {
		return;
	}

	const LinearAccelerationFeedback::Input input{measured, desired, interval(sample, _linear_sample)};
	LinearAccelerationFeedback::Output result{};

	if (!_linear.update(input, result)) {
		invalidateLinear(now);
		return;
	}

	linear_acceleration_feedback_s message{};
	message.timestamp = now;
	measured.copyTo(message.acceleration);
	desired.copyTo(message.acceleration_sp);
	result.force_est.copyTo(message.force_est);
	result.force_sp.copyTo(message.force_sp);
	result.force_error.copyTo(message.force_error);
	result.state.low_pass.copyTo(message.force_error_lp);
	result.state.compensation.copyTo(message.force_af);
	message.mass = _mass.get();
	message.dt = input.dt;
	message.data_valid = true;
	_linear_pub.publish(message);
	_linear_sample = sample;
	_linear_valid = true;
}

void AccelerationFeedback::updateAngular(hrt_abstime now)
{
	const hrt_abstime sample = _gyro.timestamp_sample;
	const af::Vector3 velocity{{_gyro.xyz[0], _gyro.xyz[1], _gyro.xyz[2]}};
	const af::Vector3 acceleration{{_gyro_deriv.xyz[0], _gyro_deriv.xyz[1], _gyro_deriv.xyz[2]}};
	const af::RotorValues thrust{{
		_thrust.thrust_desired1, _thrust.thrust_desired2, _thrust.thrust_desired3, _thrust.thrust_desired4
	}};

	if (!fresh(sample, now) || !fresh(_gyro_deriv.timestamp_sample, now)
	    || !fresh(_gyro.timestamp, now) || !fresh(_gyro_deriv.timestamp, now) || !fresh(_thrust.timestamp, now)
	    || !af::isFinite(velocity) || !af::isFinite(acceleration) || !af::isFinite(thrust)) {
		invalidateAngular(now);
		return;
	}

	if (discontinuous(sample, _angular_sample) || (_angular_sample != 0 && !fresh(_angular_sample, now))) {
		invalidateAngular(now);
		return;
	}

	// The publisher writes the derivative first. A read between the two publications can yield a mismatched pair.
	if (sample != _gyro_deriv.timestamp_sample || sample == _angular_sample) {
		return;
	}

	const AngularAccelerationFeedback::Input input{
		velocity, acceleration, thrust, interval(sample, _angular_sample)
	};
	AngularAccelerationFeedback::Output result{};

	if (!_angular.update(input, result)) {
		invalidateAngular(now);
		return;
	}

	angular_acceleration_feedback_s message{};
	message.timestamp = now;
	velocity.copyTo(message.angular_velocity);
	acceleration.copyTo(message.angular_acceleration);
	result.torque_sp.copyTo(message.torque_sp);
	result.torque_est.copyTo(message.torque_est);
	result.torque_error.copyTo(message.torque_error);
	result.state.low_pass.copyTo(message.torque_error_lp);
	result.state.compensation.copyTo(message.torque_af);
	message.dt = input.dt;
	message.data_valid = true;
	_angular_pub.publish(message);
	_angular_sample = sample;
	_angular_valid = true;
}
// 创建实例，登记为工作队列任务，调用 `ScheduleOnInterval(10000)` 请求每 10 ms 执行一次。分配失败时返回错误。
int AccelerationFeedback::task_spawn(int argc, char *argv[])
{
	AccelerationFeedback *instance = new AccelerationFeedback();

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	_object.store(instance);
	_task_id = task_id_is_work_queue;
	instance->ScheduleOnInterval(schedule_interval_us);
	return PX4_OK;
}

int AccelerationFeedback::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int AccelerationFeedback::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION("Publish independent linear and angular acceleration feedback diagnostics.");
	PRINT_MODULE_USAGE_NAME("acceleration_feedback", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int acceleration_feedback_main(int argc, char *argv[])
{
	return AccelerationFeedback::main(argc, argv);
}
