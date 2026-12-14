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
#pragma once

#include "AngularAccelerationFeedback.hpp"
#include "LinearAccelerationFeedback.hpp"

#include "LinearAccelerationEstimator.hpp"
#include "AngularAccelerationEstimator.hpp"
#include "RotorThrustEstimator.hpp"
#include "RotorWrenchCalculator.hpp"

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/angular_acceleration_feedback.h>
#include <uORB/topics/linear_acceleration_feedback.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/thrust_desired_data.h>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/af_rotor_estimation.h>
#include <uORB/topics/thrust_data.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>

// 10 ms 工作队列负责配对数据。各估计器和积分器使用自己的主样本时钟。
class AccelerationFeedback final : public ModuleBase<AccelerationFeedback>, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	AccelerationFeedback();

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

private:
	void Run() override;
	void configure();
	void updateRotors(hrt_abstime now, bool allowed);
	void updateLinear(hrt_abstime now, bool allowed);
	void updateAngular(hrt_abstime now, bool allowed);
	void invalidateLinear(hrt_abstime now);
	void invalidateAngular(hrt_abstime now);
	void stopPublishing(hrt_abstime now);
	bool integrationAllowed(hrt_abstime now) const;

	LinearAccelerationEstimator _linear_estimator;
	AngularAccelerationEstimator _angular_estimator;
	RotorThrustEstimator _thrust_estimator;
	RotorWrenchCalculator _calculator;
	LinearAccelerationFeedback _linear;
	AngularAccelerationFeedback _angular;
	af::Wrench _wrench[af::ModeCount]{};
	af::Vector3 _filtered{}, _alpha{};
	hrt_abstime _linear_sample{}, _angular_sample{};
	bool _linear_active{}, _angular_active{}, _running{};
	int32_t _mode{-1}, _instance{-1}, _test{-1};
	float _prior{}, _noise{};

	uORB::Subscription _parameter_update{ORB_ID(parameter_update)};
	uORB::Subscription _position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _accel_sp_sub{ORB_ID(vehicle_local_position_setpoint)};
	uORB::Subscription _gyro_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _pwm_sub{ORB_ID(actuator_outputs), 2};
	uORB::Subscription _sensor_sub{ORB_ID(thrust_data)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _thrust_sub{ORB_ID(thrust_desired_data)};

	vehicle_local_position_s _position{};
	vehicle_local_position_setpoint_s _accel_sp{};
	vehicle_angular_velocity_s _gyro{};
	actuator_outputs_s _pwm{};
	thrust_data_s _sensor{};
	vehicle_attitude_s _attitude{};
	vehicle_status_s _status{};
	vehicle_land_detected_s _land{};
	thrust_desired_data_s _thrust{};

	uORB::Publication<linear_acceleration_feedback_s> _linear_pub{ORB_ID(linear_acceleration_feedback)};
	uORB::Publication<angular_acceleration_feedback_s> _angular_pub{ORB_ID(angular_acceleration_feedback)};

	uORB::Publication<af_rotor_estimation_s> _rotor_pub{ORB_ID(af_rotor_estimation)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::AF_THRUST_MODE>) _mode_param,
		(ParamInt<px4::params::AF_PWM_INST>) _instance_param,
		(ParamInt<px4::params::AF_GND_TEST>) _ground_test,
		(ParamFloat<px4::params::AF_FUS_P>) _fusion_p,
		(ParamFloat<px4::params::AF_FUS_R>) _fusion_r,
		(ParamInt<px4::params::AF_ENABLE>) _enable,
		(ParamFloat<px4::params::AF_ACC_CUTOFF>) _acc_cutoff,
		(ParamFloat<px4::params::AF_KF_Q_OMEGA>) _kf_q_omega,
		(ParamFloat<px4::params::AF_KF_Q_ALPHA>) _kf_q_alpha,
		(ParamFloat<px4::params::AF_KF_R>) _kf_r,
		(ParamFloat<px4::params::AF_LIN_A>) _linear_rate,
		(ParamFloat<px4::params::AF_ANG_B>) _angular_rate,
		(ParamFloat<px4::params::AF_MASS>) _mass,
		(ParamFloat<px4::params::AF_JXX>) _jxx,
		(ParamFloat<px4::params::AF_JYY>) _jyy,
		(ParamFloat<px4::params::AF_JZZ>) _jzz,
		(ParamFloat<px4::params::AF_THR_MAX>) _thrust_max,
		(ParamFloat<px4::params::AF_YAW_K>) _yaw_k,
		(ParamFloat<px4::params::AF_R1_X>) _r1_x,
		(ParamFloat<px4::params::AF_R1_Y>) _r1_y,
		(ParamFloat<px4::params::AF_R2_X>) _r2_x,
		(ParamFloat<px4::params::AF_R2_Y>) _r2_y,
		(ParamFloat<px4::params::AF_R3_X>) _r3_x,
		(ParamFloat<px4::params::AF_R3_Y>) _r3_y,
		(ParamFloat<px4::params::AF_R4_X>) _r4_x,
		(ParamFloat<px4::params::AF_R4_Y>) _r4_y
	)
};
