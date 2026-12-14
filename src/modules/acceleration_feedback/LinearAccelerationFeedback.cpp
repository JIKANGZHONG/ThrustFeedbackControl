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
