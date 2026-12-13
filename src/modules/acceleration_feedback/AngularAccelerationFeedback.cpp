#include "AngularAccelerationFeedback.hpp"

// 配置惯性矩阵和截止角频率，旋翼几何变更由主模块单独触发复位。
bool AngularAccelerationFeedback::configure(const af::Vector3 &inertia, float rate)
{
	const bool changed = af::changed(inertia, _inertia) || af::changed(rate, _rate);

	if (changed) {
		reset();
	}

	_inertia = inertia;
	_rate = rate;
	return changed;
}

void AngularAccelerationFeedback::reset()
{
	_state = {};
}

// 角 AF 的 FRD 扰动力矩反向估计 (N·m)。不使用任何期望量。
bool AngularAccelerationFeedback::residual(const af::Vector3 &velocity, const af::Vector3 &acceleration,
		const af::Wrench &wrench, af::Vector3 &dynamic, af::Vector3 &error) const
{
	if (!af::isPositive(_inertia[0]) || !af::isPositive(_inertia[1]) || !af::isPositive(_inertia[2])
	    || !af::isFinite(velocity) || !af::isFinite(acceleration)) {
		return false;
	}

	for (unsigned i = 0; i < 3; ++i) {
		const unsigned j = (i + 1) % 3;
		const unsigned k = (i + 2) % 3;
		// e_tau = tau_rotor^B - J alpha_KF - omega × (J omega)，使用实测角速度。
		dynamic[i] = _inertia[i] * acceleration[i] + (_inertia[k] - _inertia[j]) * velocity[j] * velocity[k];
		error[i] = wrench.torque[i] - dynamic[i];
	}

	return wrench.torque_valid && af::isFinite(dynamic) && af::isFinite(error);
}

// 对选中残差积分，同时更新独立低通诊断量。数值异常时清空状态。
bool AngularAccelerationFeedback::update(const af::Vector3 &error, float dt)
{
	if (!af::advanceResidual(_state, error, _rate, dt)) {
		reset();
		return false;
	}

	return true;
}
