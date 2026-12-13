#include "LinearAccelerationEstimator.hpp"

// 使用相邻有效 timestamp_sample 之差，首帧从实测值起步，避免零初值瞬态。
bool LinearAccelerationEstimator::update(const af::Vector3 &raw, float dt, af::Vector3 &filtered)
{
	if (!af::isFinite(raw) || !PX4_ISFINITE(dt) || dt < 0.f) {
		reset();
		return false;
	}

	if (!_initialized || dt <= 0.f) {
		_filtered = raw;

	} else {
		// 论文给出截止频率。指数离散是一阶 RC 模型的工程实现。
		const float alpha = 1.f - expf(-2.f * 3.14159265f * 20.f * dt);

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
