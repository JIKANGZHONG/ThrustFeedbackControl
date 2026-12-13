#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 输入为最终四路 PWM (μs) 和 TFC 已标定、滤波的千克力数值，按电机顺序输出 N。
class RotorThrustEstimator
{
public:
	struct Result {
		af::RotorValues thrust[af::ModeCount]{};
		bool valid[af::ModeCount]{};
		float gain{};
	};

	// 先验和观测方差的单位均为 N²。两源独立判定，融合必须同时有效。
	Result estimate(const af::RotorValues &pwm, bool pwm_valid, const af::RotorValues &sensor,
			bool sensor_valid, float prior, float noise) const;

private:
	static float fromPwm(float pwm);
};
