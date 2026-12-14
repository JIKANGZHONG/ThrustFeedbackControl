/****************************************************************************
 *
 *   Copyright (c) 2013-2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
/*
 * acceleration_feedback_controller
*/
#include "acceleration_feedback.hpp"

namespace
{
constexpr hrt_abstime schedule_interval_us = 10000;
constexpr hrt_abstime timeout_us = 100000;

// 高频输入检查非零、未超前、年龄不超过 100 ms。低频状态按各自心跳单独检查。
bool fresh(hrt_abstime timestamp, hrt_abstime now, hrt_abstime limit = timeout_us)
{
	return timestamp != 0 && timestamp <= now && now - timestamp <= limit;
}

// 拒绝主采样倒退或间隔超过 100 ms，避免跨缺测段积分。
bool discontinuous(hrt_abstime sample, hrt_abstime previous)
{
	return previous != 0 && (sample < previous || sample - previous > timeout_us);
}

// 第一个样本只初始化，重复样本不推进滤波器和积分器。
float interval(hrt_abstime sample, hrt_abstime previous)
{
	return previous == 0 ? 0.f : (sample - previous) * 1.e-6f;
}

// 各源年龄之差给出时间偏差，不将 TFC 发布时间当作硬件测量时刻。
float sampleAge(hrt_abstime sample, hrt_abstime now)
{
	return sample != 0 && sample <= now ? (now - sample) * 1.e-6f : -1.f;
}

bool selectedValid(int32_t mode, uint8_t mask)
{
	return mode >= 0 && mode < static_cast<int32_t>(af::ModeCount) && (mask & (1u << mode)) != 0;
}

// 两个独立反馈实例共用门控规则。切换/恢复后第一帧 dt=0，不补积失效区间。
template<typename Controller, typename Message>
void compensate(Controller &controller, Message &msg, const af::Vector3 &error,
		bool allowed, bool new_sample, bool &active)
{
	if (!msg.data_valid || !allowed) {
		controller.reset();
		active = false;

	} else if (new_sample) {
		msg.integration_dt = active ? msg.dt : 0.f;
		active = controller.update(error, msg.integration_dt);

		if (!active) {
			msg.data_valid = false;
			msg.integration_dt = 0.f;
		}
	}

	msg.integration_active = active;
}
}

// 读取初始参数，注册两路 AF 和三种旋翼估计的发布者。
AccelerationFeedback::AccelerationFeedback() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	configure();
	_linear_pub.advertise();
	_angular_pub.advertise();
	_rotor_pub.advertise();
}

void AccelerationFeedback::configure()
{
	const int32_t mode = _mode_param.get();
	const int32_t instance = _instance_param.get();
	const bool pwm_changed = instance != _instance;
	const bool fusion_changed = af::changed(_prior, _fusion_p.get()) || af::changed(_noise, _fusion_r.get());

	// 只复位选中通道所依赖的控制状态。改变诊断来源不应干扰其他模式。
	if (mode != _mode || _test != _ground_test.get() || (pwm_changed && mode != static_cast<int32_t>(af::Sensor))
	    || (fusion_changed && mode == static_cast<int32_t>(af::Fusion))) {
		_linear.reset();
		_angular.reset();
		_linear_active = false;
		_angular_active = false;
	}

	_mode = mode;
	_test = _ground_test.get();
	_prior = _fusion_p.get();
	_noise = _fusion_r.get();

	if (pwm_changed) {
		_instance = instance;
		_pwm = {};

		// v1.13 允许以指定实例重建订阅，即使发布者尚未启动也可在 update 时重试。
		if (_instance >= 0 && _instance < actuator_outputs_s::NUM_ACTUATOR_OUTPUT_GROUPS) {
			_pwm_sub = uORB::Subscription{ORB_ID(actuator_outputs), static_cast<uint8_t>(_instance)};
		}
	}

	// 滤波参数变化时只重启对应一路。即使当前样本重复，也要用新配置重新初始化。
	if (_linear_estimator.configure(_acc_cutoff.get())) {
		_linear_sample = 0;
		_linear.reset();
		_linear_active = false;
	}

	// 地面站以 1e-7 为单位输入两项小方差，避免微调被 PX4 的浮点参数比较忽略。
	constexpr float variance_scale = 1.e-7f;

	if (_angular_estimator.configure(_kf_q_omega.get() * variance_scale, _kf_q_alpha.get(),
					 _kf_r.get() * variance_scale)) {
		_angular_sample = 0;
		_angular.reset();
		_angular_active = false;
	}

	if (_linear.configure(_mass.get(), _linear_rate.get())) {
		_linear_active = false;
	}

	// 几何参数为绝对距离，正负号由 4x 行顺序决定。
	const bool geometry_changed = _calculator.configure({
		{{_r1_x.get(), _r2_x.get(), _r3_x.get(), _r4_x.get()}},
		{{_r1_y.get(), _r2_y.get(), _r3_y.get(), _r4_y.get()}}, _yaw_k.get()
	});

	if (_angular.configure({{_jxx.get(), _jyy.get(), _jzz.get()}}, _angular_rate.get()) || geometry_changed) {
		_angular.reset();
		_angular_active = false;
	}
}

// Commander 每 500 ms、着陆检测器每 1 s 至少发布一次，状态改变时主动发布。
bool AccelerationFeedback::integrationAllowed(hrt_abstime now) const
{
	if (!fresh(_status.timestamp, now, 1000000) || !fresh(_land.timestamp, now, 2000000)
	    || _status.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING || _status.in_transition_mode) {
		return false;
	}

	// 地面测试仅开放 AF 诊断积分，不向执行器或原控制链写入任何指令。
	const bool on_ground = _land.landed || _land.maybe_landed || _land.ground_contact;
	return on_ground ? _test == 1 : _status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
}

void AccelerationFeedback::Run()
{
	if (should_exit()) {
		ScheduleClear();
		stopPublishing(hrt_absolute_time());
		exit_and_cleanup();
		return;
	}

	parameter_update_s parameter_update{};

	if (_parameter_update.update(&parameter_update)) {
		updateParams();
		configure();
	}

	if (_enable.get() != 1) {
		stopPublishing(hrt_absolute_time());
		return;
	}

	_running = true;
	_position_sub.update(&_position);
	_gyro_sub.update(&_gyro);
	_attitude_sub.update(&_attitude);
	_sensor_sub.update(&_sensor);
	_status_sub.update(&_status);
	_land_sub.update(&_land);

	if (_instance >= 0 && _instance < actuator_outputs_s::NUM_ACTUATOR_OUTPUT_GROUPS) {
		_pwm_sub.update(&_pwm);
	}

	// 期望量只用于保留旧日志字段，失效不能阻断实际动力学残差。
	_accel_sp_sub.update(&_accel_sp);
	_thrust_sub.update(&_thrust);
	const hrt_abstime now = hrt_absolute_time();
	const bool allowed = integrationAllowed(now);
	updateRotors(now, allowed);
	updateLinear(now, allowed);
	updateAngular(now, allowed);
}

// 禁用或退出时发布一次清零消息，避免下游继续沿用最后的有效补偿。
void AccelerationFeedback::stopPublishing(hrt_abstime now)
{
	if (_running) {
		invalidateLinear(now);
		invalidateAngular(now);
		af_rotor_estimation_s msg{};
		msg.timestamp = now;
		msg.thrust_mode = _mode;
		msg.pwm_instance = _instance;
		_rotor_pub.publish(msg);
		_running = false;
	}
}

void AccelerationFeedback::invalidateLinear(hrt_abstime now)
{
	_linear.reset();
	_linear_estimator.reset();
	_linear_sample = 0;
	_linear_active = false;
	linear_acceleration_feedback_s msg{};
	msg.timestamp = now;
	msg.timestamp_sample = _position.timestamp_sample;
	msg.thrust_mode = _mode;
	_linear_pub.publish(msg);
}

void AccelerationFeedback::invalidateAngular(hrt_abstime now)
{
	_angular.reset();
	_angular_estimator.reset();
	_angular_sample = 0;
	_angular_active = false;
	angular_acceleration_feedback_s msg{};
	msg.timestamp = now;
	msg.timestamp_sample = _gyro.timestamp_sample;
	msg.thrust_mode = _mode;
	_angular_pub.publish(msg);
}

// 使用PWM脉宽和TFC滤波升力输出三种模式的升力和力矩估计，供诊断和残差积分使用。
// 三路共享同一轮输入快照，不共享被模式选择覆盖的计算结果。
void AccelerationFeedback::updateRotors(hrt_abstime now, bool allowed)
{
	af_rotor_estimation_s msg{};
	msg.timestamp = now;
	msg.timestamp_pwm = _pwm.timestamp;
	msg.timestamp_sensor = _sensor.timestamp;
	msg.timestamp_attitude = _attitude.timestamp_sample;
	msg.timestamp_position = _position.timestamp_sample;
	msg.timestamp_gyro = _gyro.timestamp_sample;
	msg.pwm_age = sampleAge(msg.timestamp_pwm, now);
	msg.sensor_age = sampleAge(msg.timestamp_sensor, now);
	msg.attitude_age = sampleAge(msg.timestamp_attitude, now);
	msg.position_age = sampleAge(msg.timestamp_position, now);
	msg.gyro_age = sampleAge(msg.timestamp_gyro, now);
	msg.thrust_mode = _mode;
	msg.pwm_instance = _instance;
	msg.ground_test = _test == 1;
	msg.integration_allowed = allowed;
	msg.fusion_p = _prior;
	msg.fusion_r = _noise;

	af::RotorValues pwm{}, sensor{};

	for (unsigned i = 0; i < 4; ++i) {
		pwm[i] = _pwm.output[i]; // PX4IO 最终 PWM 脉宽，MAIN1~4，MOT_ORDERING=0
		sensor[i] = _sensor.thrust_kalman_filter_data[i];
	}

	const bool pwm_valid = fresh(_pwm.timestamp, now) && _pwm.noutputs >= 4
			       && _pwm.noutputs <= actuator_outputs_s::NUM_ACTUATOR_OUTPUTS;
	const auto result = _thrust_estimator.estimate(pwm, pwm_valid, sensor, fresh(_sensor.timestamp, now), _prior, _noise);
	msg.fusion_gain = result.gain;

	if (result.valid[af::PWM]) {
		pwm.copyTo(msg.pwm_us);
	}

	af::Vector3 body_z{};
	msg.attitude_valid = fresh(_attitude.timestamp, now) && fresh(_attitude.timestamp_sample, now)
			     && RotorWrenchCalculator::bodyZInNed(_attitude.q, body_z);

	for (unsigned i = 0; i < af::ModeCount; ++i) {
		_wrench[i] = {};

		if (!result.valid[i]) {
			continue;
		}

		const uint8_t bit = static_cast<uint8_t>(1u << i);
		msg.thrust_valid_mask |= bit;
		_wrench[i] = _calculator.calculate(result.thrust[i], body_z, msg.attitude_valid);

		if (_wrench[i].force_valid) {
			msg.force_valid_mask |= bit;

		} else {
			_wrench[i].force = {};
		}

		if (_wrench[i].torque_valid) {
			msg.torque_valid_mask |= bit;

		} else {
			_wrench[i].torque = {};
		}
	}

	result.thrust[af::PWM].copyTo(msg.thrust_pwm);
	_wrench[af::PWM].body_force.copyTo(msg.force_body_pwm);
	_wrench[af::PWM].force.copyTo(msg.force_pwm);
	_wrench[af::PWM].torque.copyTo(msg.torque_pwm);
	result.thrust[af::Sensor].copyTo(msg.thrust_sensor);
	_wrench[af::Sensor].body_force.copyTo(msg.force_body_sensor);
	_wrench[af::Sensor].force.copyTo(msg.force_sensor);
	_wrench[af::Sensor].torque.copyTo(msg.torque_sensor);
	result.thrust[af::Fusion].copyTo(msg.thrust_fusion);
	_wrench[af::Fusion].body_force.copyTo(msg.force_body_fusion);
	_wrench[af::Fusion].force.copyTo(msg.force_fusion);
	_wrench[af::Fusion].torque.copyTo(msg.torque_fusion);
	_rotor_pub.publish(msg);
}
// 使用低通后的线加速度和三种模式的升力/力矩估计，计算 NED 方向的扰动力残差，并积分输出。
void AccelerationFeedback::updateLinear(hrt_abstime now, bool allowed)
{
	const hrt_abstime sample = _position.timestamp_sample;
	const af::Vector3 measured{{_position.ax, _position.ay, _position.az}};

	if (!fresh(sample, now) || !fresh(_position.timestamp, now) || discontinuous(sample, _linear_sample)
	    || !_position.v_xy_valid || !_position.v_z_valid || !af::isFinite(measured)) {
		invalidateLinear(now);
		return;
	}

	linear_acceleration_feedback_s msg{};
	msg.timestamp = now;
	msg.timestamp_sample = sample;
	msg.thrust_mode = _mode;
	msg.dt = interval(sample, _linear_sample);
	const bool new_sample = sample != _linear_sample;

	if (new_sample && !_linear_estimator.update(measured, msg.dt, _filtered)) {
		invalidateLinear(now);
		return;
	}

	_linear_sample = sample;
	measured.copyTo(msg.acceleration);
	_filtered.copyTo(msg.acceleration_lpf);
	msg.mass = _mass.get();

	// 仅保留旧诊断字段 F_sp = m(a_sp - g e3)，不参与残差、积分或有效性门控。
	const af::Vector3 desired{{_accel_sp.acceleration[0], _accel_sp.acceleration[1], _accel_sp.acceleration[2]}};

	if (fresh(_accel_sp.timestamp, now) && af::isFinite(desired) && af::isPositive(msg.mass)) {
		const af::Vector3 sp{{desired[0] * msg.mass, desired[1] * msg.mass, (desired[2] - af::gravity) * msg.mass}};

		if (af::isFinite(sp)) {
			sp.copyTo(msg.force_sp);
			desired.copyTo(msg.acceleration_sp);
			msg.setpoint_valid = true;
		}
	}

	// 先计算全部模式，再单独选择积分输入。重复主样本只刷新诊断与失效状态。
	af::Vector3 errors[af::ModeCount]{};
	af::Vector3 dynamic{};

	for (unsigned i = 0; i < af::ModeCount; ++i) {
		if (_linear.residual(_filtered, _wrench[i], dynamic, errors[i])) {
			msg.valid_mask |= static_cast<uint8_t>(1u << i);

		} else {
			errors[i] = {};
		}
	}

	if (af::isFinite(dynamic)) {
		dynamic.copyTo(msg.force_est);
	}

	errors[af::PWM].copyTo(msg.force_error_pwm);
	errors[af::Sensor].copyTo(msg.force_error_sensor);
	errors[af::Fusion].copyTo(msg.force_error_fusion);
	msg.data_valid = selectedValid(_mode, msg.valid_mask);
	const af::Vector3 selected = msg.data_valid ? errors[_mode] : af::Vector3{};
	selected.copyTo(msg.force_error);
	compensate(_linear, msg, selected, allowed, new_sample, _linear_active);
	_linear.state().low_pass.copyTo(msg.force_error_lp);
	_linear.state().compensation.copyTo(msg.force_af);
	_linear_pub.publish(msg);
}
// 使用卡尔曼滤波后的角速度和三种模式的升力/力矩估计，计算机体坐标系下的扰动力矩残差，并积分输出。
void AccelerationFeedback::updateAngular(hrt_abstime now, bool allowed)
{
	const hrt_abstime sample = _gyro.timestamp_sample;
	const af::Vector3 velocity{{_gyro.xyz[0], _gyro.xyz[1], _gyro.xyz[2]}};

	if (!fresh(sample, now) || !fresh(_gyro.timestamp, now) || discontinuous(sample, _angular_sample)
	    || !af::isFinite(velocity)) {
		invalidateAngular(now);
		return;
	}

	angular_acceleration_feedback_s msg{};
	msg.timestamp = now;
	msg.timestamp_sample = sample;
	msg.thrust_mode = _mode;
	msg.dt = interval(sample, _angular_sample);
	const bool new_sample = sample != _angular_sample;

	if (new_sample && !_angular_estimator.update(velocity, msg.dt, _alpha)) {
		invalidateAngular(now);
		return;
	}

	_angular_sample = sample;
	velocity.copyTo(msg.angular_velocity);
	_alpha.copyTo(msg.angular_acceleration);

	// Mixer 在最终限幅前发布归一化期望，旧 torque_sp 仍按 [0,1] 限幅重构，仅供对照。
	af::RotorValues desired{{
		_thrust.thrust_desired1, _thrust.thrust_desired2, _thrust.thrust_desired3, _thrust.thrust_desired4
	}};

	if (fresh(_thrust.timestamp, now) && af::isFinite(desired) && af::isPositive(_thrust_max.get())) {
		for (float &value : desired.values) {
			value = _thrust_max.get() * fminf(1.f, fmaxf(0.f, value));
		}

		const auto sp = _calculator.calculate(desired, {}, false);

		if (sp.torque_valid) {
			sp.torque.copyTo(msg.torque_sp);
			msg.setpoint_valid = true;
		}
	}

	// 先计算全部模式，再单独选择积分输入。重复主样本只刷新诊断与失效状态。
	af::Vector3 errors[af::ModeCount]{};
	af::Vector3 dynamic{};

	for (unsigned i = 0; i < af::ModeCount; ++i) {
		if (_angular.residual(velocity, _alpha, _wrench[i], dynamic, errors[i])) {
			msg.valid_mask |= static_cast<uint8_t>(1u << i);

		} else {
			errors[i] = {};
		}
	}

	if (af::isFinite(dynamic)) {
		dynamic.copyTo(msg.torque_est);
	}

	errors[af::PWM].copyTo(msg.torque_error_pwm);
	errors[af::Sensor].copyTo(msg.torque_error_sensor);
	errors[af::Fusion].copyTo(msg.torque_error_fusion);
	msg.data_valid = selectedValid(_mode, msg.valid_mask);
	const af::Vector3 selected = msg.data_valid ? errors[_mode] : af::Vector3{};
	selected.copyTo(msg.torque_error);
	compensate(_angular, msg, selected, allowed, new_sample, _angular_active);
	_angular.state().low_pass.copyTo(msg.torque_error_lp);
	_angular.state().compensation.copyTo(msg.torque_af);
	_angular_pub.publish(msg);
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
