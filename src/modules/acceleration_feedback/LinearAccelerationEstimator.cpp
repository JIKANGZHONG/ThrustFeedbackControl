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
#include "LinearAccelerationEstimator.hpp"

bool LinearAccelerationEstimator::configure(float cutoff_hz)
{
	if (!af::changed(cutoff_hz, _cutoff_hz)) {
		return false;
	}

	_cutoff_hz = cutoff_hz;
	reset();
	return true;
}

// 使用相邻有效 timestamp_sample 之差，首帧从实测值起步，避免零初值瞬态。
bool LinearAccelerationEstimator::update(const af::Vector3 &raw, float dt, af::Vector3 &filtered)
{
	if (!af::isPositive(_cutoff_hz) || !af::isFinite(raw) || !PX4_ISFINITE(dt) || dt < 0.f) {
		reset();
		return false;
	}

	if (!_initialized || dt <= 0.f) {
		_filtered = raw;

	} else {
		// 截止频率由 AF_ACC_CUTOFF 给出，dt 使用本路线运动样本间隔。
		const float alpha = 1.f - expf(-2.f * 3.14159265f * _cutoff_hz * dt);

		for (unsigned i = 0; i < 3; ++i) {
			_filtered[i] += alpha * (raw[i] - _filtered[i]);
		}
	}

	if (!af::isFinite(_filtered)) {
		reset();
		return false;
	}

	filtered = _filtered;
	_initialized = true;
	return true;
}
