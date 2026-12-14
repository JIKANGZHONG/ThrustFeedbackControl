/****************************************************************************
 *
 *   Copyright (c) 2013-2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
/*
 * acceleration_feedback_controller
*/
#pragma once

#include <math.h>
#include <px4_platform_common/defines.h>

namespace af
{
template<unsigned Size>
struct Vector {
	float values[Size];

	float &operator[](unsigned axis) { return values[axis]; }
	float operator[](unsigned axis) const { return values[axis]; }

	void copyTo(float (&output)[Size]) const
	{
		for (unsigned axis = 0; axis < Size; ++axis) {
			output[axis] = values[axis];
		}
	}
};

using Vector3 = Vector<3>;
using RotorValues = Vector<4>;

template<unsigned Size>
inline bool isFinite(const Vector<Size> &value)
{
	for (float component : value.values) {
		if (!PX4_ISFINITE(component)) {
			return false;
		}
	}

	return true;
}

inline bool isPositive(float value)
{
	return PX4_ISFINITE(value) && value > 0.f;
}

// Compare parameter values exactly while treating NaN as a change.
inline bool changed(float value, float previous)
{
	return !(value <= previous && value >= previous);
}

template<unsigned Size>
inline bool changed(const Vector<Size> &value, const Vector<Size> &previous)
{
	for (unsigned axis = 0; axis < Size; ++axis) {
		if (changed(value[axis], previous[axis])) {
			return true;
		}
	}

	return false;
}

// 三种升力来源的固定编号，也作为日志有效位的位号。
enum Mode : unsigned { PWM = 0, Sensor = 1, Fusion = 2, ModeCount = 3 };
constexpr float gravity = 9.80665f; // 标准重力加速度，m/s^2

// 每种模式独立保存重构量。姿态缺失只影响 NED 力，几何异常只影响力矩。
struct Wrench {
	Vector3 body_force{}; // FRD，N
	Vector3 force{};      // NED，N
	Vector3 torque{};     // FRD，N m
	bool force_valid{};
	bool torque_valid{};
};

struct ResidualState {
	Vector3 low_pass{};
	Vector3 compensation{};
};

// A zero dt reports the first valid sample after a reset without advancing the state.
// Sample ordering and timeout checks belong to the module that pairs the inputs.
inline bool advanceResidual(ResidualState &state, const Vector3 &residual, float rate, float dt)
{
	if (!isPositive(rate) || !PX4_ISFINITE(dt) || dt < 0.f || !isFinite(residual)) {
		return false;
	}

	const float step = rate * dt; // 截止角频率*步长

	if (!PX4_ISFINITE(step)) {
		return false;
	}

	// Evaluate 1 - exp(-step) with its small-step expansion to avoid cancellation.
	const float weight = step < 1.e-3f ? step * (1.f - 0.5f * step) : 1.f - expf(-step);
	ResidualState next = state;

	for (unsigned axis = 0; axis < 3; ++axis) {
		next.low_pass[axis] = (1.f - weight) * state.low_pass[axis] + weight * residual[axis];// 残差低通值，用于诊断
		next.compensation[axis] += step * residual[axis]; // 对残差进行积分，得到补偿力/力矩
	}

	if (!isFinite(next.low_pass) || !isFinite(next.compensation)) {
		return false;
	}

	state = next;
	return true;
}
} // namespace af
