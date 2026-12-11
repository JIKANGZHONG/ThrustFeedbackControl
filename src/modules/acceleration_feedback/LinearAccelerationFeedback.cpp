#include "LinearAccelerationFeedback.hpp"

// 配置线性加速度反馈的质量和截止角频率，若参数发生变化则重置状态
bool LinearAccelerationFeedback::configure(float mass, float rate)
{
	const bool changed = af::changed(mass, _mass) || af::changed(rate, _rate);

	if (changed) {
		reset();
	}

	_mass = mass;
	_rate = rate;
	return changed;
}
// 将低通残差和补偿力清零
void LinearAccelerationFeedback::reset()
{
	_state = {};
}
// 线加速反馈状态更新
bool LinearAccelerationFeedback::update(const Input &input, Output &output)
{
	output = {};
	// 检查质量是否为正数，测量加速度和期望加速度是否为有限值，若不满足则重置状态并返回 false
	if (!af::isPositive(_mass) || !af::isFinite(input.acceleration) || !af::isFinite(input.acceleration_sp)) {
		reset();
		return false;
	}
	// 重力加速度常数
	constexpr float gravity = 9.80665f;
	Output next{};

	for (unsigned axis = 0; axis < 3; ++axis) {
		const float gravity_axis = axis == 2 ? gravity : 0.f;
		next.force_est[axis] = _mass * input.acceleration[axis]; // 测量加速度对应的等效惯性力 F_est = m*a_meas
		next.force_sp[axis] = _mass * (input.acceleration_sp[axis] - gravity_axis); // 达到期望加速度所需重力以外的期望力 F_d = m*(a_sp - g*e_3)
		// NED下力的残差 F_red = F_d + m*g*e3 - F_est = m*(a_sp - a_meas), expressed in NED.
		next.force_error[axis] = _mass * (input.acceleration_sp[axis] - input.acceleration[axis]);
	}
	// 检查计算出的力是否为有限值，若不满足则重置状态并返回 false
	// advanceResidual 计算并更新残差状态和补偿值
	if (!af::isFinite(next.force_est) || !af::isFinite(next.force_sp)
	    || !af::advanceResidual(_state, next.force_error, _rate, input.dt)) {
		reset();
		return false;
	}

	next.state = _state;
	output = next;
	return true;
}
