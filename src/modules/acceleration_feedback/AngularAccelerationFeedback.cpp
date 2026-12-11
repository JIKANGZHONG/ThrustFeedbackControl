#include "AngularAccelerationFeedback.hpp"

// 配置角加速度反馈的惯性矩阵、截止角频率和旋翼模型参数，若参数发生变化则重置状态
bool AngularAccelerationFeedback::configure(const af::Vector3 &inertia, float rate, const RotorModel &model)
{
	const bool changed = af::changed(inertia, _inertia) || af::changed(rate, _rate)
			     || af::changed(model.x_distance, _rotors.x_distance)
			     || af::changed(model.y_distance, _rotors.y_distance)
			     || af::changed(model.thrust_max, _rotors.thrust_max)
			     || af::changed(model.yaw_coefficient, _rotors.yaw_coefficient);

	if (changed) {
		reset();
	}

	_inertia = inertia;
	_rate = rate;
	_rotors = model;
	return changed;
}

void AngularAccelerationFeedback::reset()
{
	_state = {};
}

bool AngularAccelerationFeedback::update(const Input &input, Output &output)
{
	output = {};
	// 检查惯性矩阵的每个分量是否为正数，角速度和角加速度是否为有限值，若不满足则重置状态并返回 false
	if (!af::isPositive(_inertia[0]) || !af::isPositive(_inertia[1]) || !af::isPositive(_inertia[2])
	    || !af::isFinite(input.angular_velocity) || !af::isFinite(input.angular_acceleration)) {
		reset();
		return false;
	}

	Output next{};
	// 根据归一化推力重建期望力矩，若失败则重置状态并返回 false
	if (!reconstructTorque(input.normalized_thrust, next.torque_sp)) {
		reset();
		return false;
	}

	// J * angular_acceleration + angular_velocity cross (J * angular_velocity).
	for (unsigned axis = 0; axis < 3; ++axis) {
		const unsigned j = (axis + 1) % 3;
		const unsigned k = (axis + 2) % 3;
		// 根据角加速度估计值，计算受到的力矩
		next.torque_est[axis] = _inertia[axis] * input.angular_acceleration[axis]
				       + (_inertia[k] - _inertia[j]) * input.angular_velocity[j] * input.angular_velocity[k];
		// 计算力矩残差
		next.torque_error[axis] = next.torque_sp[axis] - next.torque_est[axis];
	}
	// 检查计算出的力矩是否为有限值，若不满足则重置状态并返回 false
	// advanceResidual 计算并更新残差状态和补偿值
	if (!af::isFinite(next.torque_est) || !af::advanceResidual(_state, next.torque_error, _rate, input.dt)) {
		reset();
		return false;
	}

	next.state = _state;
	output = next;
	return true;
}
// 根据归一化推力重建期望力矩，若失败则重置状态并返回 false
// 使用混控得到的归一化力期望，根据升力数据计算N为单位的升力期望，并通过旋翼位置和偏航系数计算出期望力矩
bool AngularAccelerationFeedback::reconstructTorque(const af::RotorValues &normalized_thrust,
		af::Vector3 &torque) const
{
	if (!af::isFinite(normalized_thrust) || !af::isPositive(_rotors.thrust_max)
	    || !af::isPositive(_rotors.yaw_coefficient)) {
		return false;
	}

	// In Mixer row order: front right, rear left, front left, rear right.
	// FRD Z reaction is positive for CCW rotors as viewed from above.
	constexpr float x_sign[] {1.f, -1.f, 1.f, -1.f};
	constexpr float y_sign[] {1.f, -1.f, -1.f, 1.f};
	constexpr float yaw_sign[] {1.f, 1.f, -1.f, -1.f};

	for (unsigned rotor = 0; rotor < 4; ++rotor) {
		if (!af::isPositive(_rotors.x_distance[rotor]) || !af::isPositive(_rotors.y_distance[rotor])) {
			return false;
		}

		// The mixer publishes the target before clamping the output to its achievable range.
		const float thrust = _rotors.thrust_max * fminf(1.f, fmaxf(0.f, normalized_thrust[rotor]));
		torque[0] -= y_sign[rotor] * _rotors.y_distance[rotor] * thrust;
		torque[1] += x_sign[rotor] * _rotors.x_distance[rotor] * thrust;
		torque[2] += yaw_sign[rotor] * _rotors.yaw_coefficient * thrust;
	}

	return af::isFinite(torque);
}
