#pragma once

#include "AccelerationFeedbackTypes.hpp"

class AngularAccelerationFeedback
{
public:
	struct RotorModel {
		af::RotorValues x_distance{};
		af::RotorValues y_distance{};
		float thrust_max{};
		float yaw_coefficient{};
	};

	struct Input {
		af::Vector3 angular_velocity{};
		af::Vector3 angular_acceleration{};
		af::RotorValues normalized_thrust{};
		float dt{};
	};

	struct Output {
		af::Vector3 torque_sp{};
		af::Vector3 torque_est{};
		af::Vector3 torque_error{};
		af::ResidualState state{};
	};

	bool configure(const af::Vector3 &inertia, float rate, const RotorModel &model);
	void reset();
	bool update(const Input &input, Output &output);

private:
	bool reconstructTorque(const af::RotorValues &normalized_thrust, af::Vector3 &torque) const;

	RotorModel _rotors{};
	af::Vector3 _inertia{};
	float _rate{};
	af::ResidualState _state{};
};
