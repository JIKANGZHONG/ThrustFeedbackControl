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

// 线 AF 的 NED 扰动力反向估计 (N)。不使用任何期望量。
bool LinearAccelerationFeedback::residual(const af::Vector3 &acceleration,
		const af::Wrench &wrench, af::Vector3 &dynamic, af::Vector3 &error) const
{
	if (!af::isPositive(_mass) || !af::isFinite(acceleration)) {
		return false;
	}

	for (unsigned i = 0; i < 3; ++i) {
		// e_F = F_rotor^N + mg e3 - m a_LPF，NED 正 Z 向下。
		dynamic[i] = _mass * acceleration[i];
		error[i] = wrench.force[i] + (i == 2 ? _mass * af::gravity : 0.f) - dynamic[i];
	}

	return wrench.force_valid && af::isFinite(dynamic) && af::isFinite(error);
}

// 对选中残差积分，同时更新独立低通诊断量。数值异常时清空状态。
bool LinearAccelerationFeedback::update(const af::Vector3 &error, float dt)
{
	if (!af::advanceResidual(_state, error, _rate, dt)) {
		reset();
		return false;
	}

	return true;
}
