#pragma once

#include "AccelerationFeedbackTypes.hpp"

// 对 vehicle_local_position 的 NED 速度导数做 20 Hz 一阶低通，输入输出单位 m/s²。
class LinearAccelerationEstimator
{
public:
	bool update(const af::Vector3 &raw, float dt, af::Vector3 &filtered);
	void reset() { _filtered = {}; _initialized = false; }

private:
	af::Vector3 _filtered{};
	bool _initialized{};
};
