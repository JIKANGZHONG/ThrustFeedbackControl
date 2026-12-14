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
#include "RotorWrenchCalculator.hpp"

bool RotorWrenchCalculator::configure(const Geometry &geometry)
{
	const bool changed = af::changed(geometry.x_distance, _geometry.x_distance)
			     || af::changed(geometry.y_distance, _geometry.y_distance)
			     || af::changed(geometry.yaw_coefficient, _geometry.yaw_coefficient);
	_geometry = geometry;
	return changed;
}

// vehicle_attitude.q 按 w,x,y,z 排列。只需 R_NB 的第三列，即 FRD 正 Z 轴在 NED 中的方向。
bool RotorWrenchCalculator::bodyZInNed(const float (&q)[4], af::Vector3 &direction)
{
	const float w = q[0], x = q[1], y = q[2], z = q[3];
	const float norm2 = w * w + x * x + y * y + z * z;

	// 拒绝退化或明显非单位的四元数；用模方归一化小量数值误差。
	if (!PX4_ISFINITE(norm2) || norm2 < 0.99f || norm2 > 1.01f) {
		return false;
	}

	direction = {{2.f * (x * z + w * y) / norm2, 2.f * (y * z - w * x) / norm2,
		      1.f - 2.f * (x * x + y * y) / norm2}};
	return af::isFinite(direction);
}
// 使用三种模式的升力和机体姿态，计算机体坐标系下的总力和总力矩。
// 若姿态无效，则仅计算机体力矩。
af::Wrench RotorWrenchCalculator::calculate(const af::RotorValues &thrust, const af::Vector3 &body_z,
		bool attitude_valid) const
{
	af::Wrench out{};

	if (!af::isFinite(thrust)) {
		return out;
	}

	// Mixer 4x 行顺序为右前、左后、左前、右后。俯视逆时针旋翼对机体产生正 Z 反扭矩。
	constexpr float x_sign[] {1.f, -1.f, 1.f, -1.f};
	constexpr float y_sign[] {1.f, -1.f, -1.f, 1.f};
	constexpr float yaw_sign[] {1.f, 1.f, -1.f, -1.f};
	bool geometry_valid = af::isPositive(_geometry.yaw_coefficient);

	for (unsigned i = 0; i < 4; ++i) {
		const float t = thrust[i];
		out.body_force[2] -= t;
		geometry_valid = geometry_valid && af::isPositive(_geometry.x_distance[i])
				 && af::isPositive(_geometry.y_distance[i]);

		// r × [0,0,-T] + Q = [-yT, xT, s k_Q T]，单位 N·m。
		out.torque[0] -= y_sign[i] * _geometry.y_distance[i] * t;
		out.torque[1] += x_sign[i] * _geometry.x_distance[i] * t;
		out.torque[2] += yaw_sign[i] * _geometry.yaw_coefficient * t;
	}

	out.torque_valid = geometry_valid && af::isFinite(out.torque);

	if (attitude_valid) {
		for (unsigned i = 0; i < 3; ++i) {
			out.force[i] = out.body_force[2] * body_z[i];
		}

		out.force_valid = af::isFinite(out.force);
	}

	return out;
}
