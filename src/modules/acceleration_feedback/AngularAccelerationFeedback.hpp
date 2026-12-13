#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 角 AF 的 FRD 扰动力矩反向估计 (N·m)。三路残差为无状态计算，只有选中分支调用积分。
class AngularAccelerationFeedback
{
public:
	bool configure(const af::Vector3 &inertia, float rate);
	void reset();
	bool residual(const af::Vector3 &velocity, const af::Vector3 &acceleration,
		      const af::Wrench &wrench, af::Vector3 &dynamic, af::Vector3 &error) const;
	bool update(const af::Vector3 &error, float dt);
	const af::ResidualState &state() const { return _state; }

private:
	af::Vector3 _inertia{}; // 绕质心对角惯量，kg·m²
	float _rate{}; // 截止角频率，rad/s
	af::ResidualState _state{};
};
