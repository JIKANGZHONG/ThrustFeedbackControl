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
