#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 根据旋翼轴向升力重构机体 FRD 合力、NED 合力及绕质心的 FRD 力矩。
class RotorWrenchCalculator
{
public:
	struct Geometry {
		af::RotorValues x_distance{}; // 质心到旋翼轴线的绝对投影距离，m
		af::RotorValues y_distance{};
		float yaw_coefficient{}; // 反扭矩/升力，m
	};

	bool configure(const Geometry &geometry);
	static bool bodyZInNed(const float (&q)[4], af::Vector3 &direction);
	af::Wrench calculate(const af::RotorValues &thrust, const af::Vector3 &body_z, bool attitude_valid) const;

private:
	Geometry _geometry{};
};
