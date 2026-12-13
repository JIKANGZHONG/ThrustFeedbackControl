#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 线 AF 的 NED 扰动力反向估计 (N)。三路残差为无状态计算，只有选中分支调用积分。
class LinearAccelerationFeedback
{
public:
	bool configure(float mass, float rate);
	void reset();
	bool residual(const af::Vector3 &acceleration,
		      const af::Wrench &wrench, af::Vector3 &dynamic, af::Vector3 &error) const;
	bool update(const af::Vector3 &error, float dt);
	const af::ResidualState &state() const { return _state; }

private:
	float _mass{}; // kg
	float _rate{}; // 截止角频率，rad/s
	af::ResidualState _state{};
};
