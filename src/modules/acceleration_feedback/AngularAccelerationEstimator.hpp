#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 三轴独立二状态 KF。由 FRD 角速度 (rad/s) 在线估计角加速度 (rad/s²)。
class AngularAccelerationEstimator
{
public:
	bool update(const af::Vector3 &gyro, float dt, af::Vector3 &acceleration);
	void reset();

private:
	struct Axis {
		float omega{};
		float alpha{};
		float p00{}, p01{}, p11{}; // 对称协方差只保存一个交叉项
	};

	Axis _axis[3]{};
	bool _initialized{};
};
