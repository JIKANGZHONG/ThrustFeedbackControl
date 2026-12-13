#include "RotorThrustEstimator.hpp"

// 两组共 26 点等权拟合，约束 f(1900) = 3826 g。使用中心化变量和 Horner 法。
// 1100/1900 只限定台架模型，不修改飞控电调校准参数。
float RotorThrustEstimator::fromPwm(float pwm)
{
	if (pwm < 1100.f) {
		return 0.f;
	}

	if (pwm > 1900.f) {
		return 3.826f * af::gravity;
	}

	const float x = (pwm - 1500.f) / 400.f;
	return (((2.15661659f * x - 3.77951061f) * x + 0.93882156f) * x + 21.85012951f) * x + 16.35418586f;
}
// 接收力传感器和PWM数据，用PWM拟合单轴升力作为先验升力
// 力传感器数据作为后验数据，并将两者融合，输出三种模式的升力数据
RotorThrustEstimator::Result RotorThrustEstimator::estimate(const af::RotorValues &pwm, bool pwm_valid,
		const af::RotorValues &sensor, bool sensor_valid, float prior, float noise) const
{
	Result out{};
	pwm_valid = pwm_valid && af::isFinite(pwm);
	sensor_valid = sensor_valid && af::isFinite(sensor);

	for (unsigned i = 0; i < 4; ++i) {
		// TFC 发布前已经限幅到 [0,4]，越界时整组失效，不用另一路填补。
		sensor_valid = sensor_valid && sensor[i] >= 0.f && sensor[i] <= 4.f;
	}

	out.valid[af::PWM] = pwm_valid;
	out.valid[af::Sensor] = sensor_valid;
	const bool fuse = pwm_valid && sensor_valid && af::isPositive(prior)
			  && af::isPositive(noise) && af::isPositive(prior + noise);

	if (fuse) {
		// 每次使用新的 PWM 先验，不把同一传感器观测反复递推。
		out.gain = prior / (prior + noise);
		out.valid[af::Fusion] = af::isPositive(out.gain) && out.gain < 1.f;
	}

	for (unsigned i = 0; i < 4; ++i) {
		if (pwm_valid) {
			out.thrust[af::PWM][i] = fromPwm(pwm[i]);
		}

		if (sensor_valid) {
			// 驱动已按电机编号重排。保留 TFC 手动偏置和自动零偏，仅做 kgf → N。
			out.thrust[af::Sensor][i] = sensor[i] * af::gravity;
		}

		if (out.valid[af::Fusion]) {
			const float prediction = out.thrust[af::PWM][i];
			out.thrust[af::Fusion][i] = prediction + out.gain * (out.thrust[af::Sensor][i] - prediction);
		}
	}

	return out;
}
