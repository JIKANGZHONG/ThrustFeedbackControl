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
#include "AngularAccelerationEstimator.hpp"

namespace
{
// 论文表 2.2，三个自由度共用。8 ms 仅用于离散过程噪声的参考尺度。
constexpr float reference_dt = 0.008f;
}

bool AngularAccelerationEstimator::configure(float q_omega, float q_alpha, float measurement_variance)
{
	if (!af::changed(q_omega, _q_omega) && !af::changed(q_alpha, _q_alpha)
	    && !af::changed(measurement_variance, _measurement_variance)) {
		return false;
	}

	_q_omega = q_omega;
	_q_alpha = q_alpha;
	_measurement_variance = measurement_variance;
	reset();
	return true;
}

void AngularAccelerationEstimator::reset()
{
	for (Axis &axis : _axis) {
		axis = {};
	}

	_initialized = false;
}

bool AngularAccelerationEstimator::update(const af::Vector3 &gyro, float dt, af::Vector3 &acceleration)
{
	acceleration = {};

	if (!af::isPositive(_q_omega) || !af::isPositive(_q_alpha) || !af::isPositive(_measurement_variance)
	    || !af::isFinite(gyro) || !PX4_ISFINITE(dt) || dt < 0.f) {
		reset();
		return false;
	}

	for (unsigned i = 0; i < 3; ++i) {
		Axis &x = _axis[i];

		if (!_initialized || dt <= 0.f) {
			// 工程初值 P0 = diag(R, Q_alpha)，首帧不差分、不重复观测。
			x = {gyro[i], 0.f, _measurement_variance, 0.f, _q_alpha};
			continue;
		}

		// 式 (2.35)，A = [1 dt; 0 1]。方案 B 假设过程噪声按时间线性累积。
		const float scale = dt / reference_dt;
		const float omega = x.omega + dt * x.alpha;
		const float a = x.p00 + dt * (2.f * x.p01 + dt * x.p11) + _q_omega * scale;
		const float b = x.p01 + dt * x.p11;
		const float c = x.p11 + _q_alpha * scale;
		const float s = a + _measurement_variance;

		if (!af::isPositive(s) || !af::isPositive(a) || !af::isPositive(c) || !PX4_ISFINITE(b)) {
			reset();
			return false;
		}

		// 式 (2.36)，H = [1 0]，观测噪声 R 按每次角速度观测保持不变。
		const float k0 = a / s;
		const float k1 = b / s;
		const float innovation = gyro[i] - omega;
		x.omega = omega + k0 * innovation;
		x.alpha += k1 * innovation;

		// Joseph 形式 P = (I-KH)P⁻(I-KH)' + KRK'，减小单精度舍入误差。
		const float u = 1.f - k0;
		x.p00 = u * u * a + k0 * k0 * _measurement_variance;
		x.p01 = u * (b - k1 * a) + k0 * k1 * _measurement_variance;
		x.p11 = c - 2.f * k1 * b + k1 * k1 * s;

		if (!PX4_ISFINITE(x.omega) || !PX4_ISFINITE(x.alpha) || !af::isPositive(x.p00)
		    || !af::isPositive(x.p11) || !PX4_ISFINITE(x.p01) || x.p00 * x.p11 < x.p01 * x.p01) {
			reset();
			return false;
		}

		acceleration[i] = x.alpha;
	}

	_initialized = true;
	return true;
}
