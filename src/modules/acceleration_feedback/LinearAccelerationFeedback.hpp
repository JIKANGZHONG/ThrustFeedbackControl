#pragma once

#include "AccelerationFeedbackTypes.hpp"

class LinearAccelerationFeedback
{
public:
	struct Input {
		af::Vector3 acceleration{};
		af::Vector3 acceleration_sp{};
		float dt{};
	};

	struct Output {
		af::Vector3 force_est{};
		af::Vector3 force_sp{};
		af::Vector3 force_error{};
		af::ResidualState state{};
	};

	bool configure(float mass, float rate);
	void reset();
	bool update(const Input &input, Output &output);

private:
	float _mass{};
	float _rate{}; // 截止角频率
	af::ResidualState _state{};
};
