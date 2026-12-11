#pragma once

#include "AngularAccelerationFeedback.hpp"
#include "LinearAccelerationFeedback.hpp"

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/angular_acceleration_feedback.h>
#include <uORB/topics/linear_acceleration_feedback.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/thrust_desired_data.h>
#include <uORB/topics/vehicle_angular_acceleration.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>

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
	void updateLinear(hrt_abstime now);
	void updateAngular(hrt_abstime now);
	void invalidateLinear(hrt_abstime now);
	void invalidateAngular(hrt_abstime now);

	LinearAccelerationFeedback _linear;
	AngularAccelerationFeedback _angular;
	hrt_abstime _linear_sample{};
	hrt_abstime _angular_sample{};
	bool _linear_valid{};
	bool _angular_valid{};

	uORB::Subscription _parameter_update{ORB_ID(parameter_update)};
	uORB::Subscription _position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _accel_sp_sub{ORB_ID(vehicle_local_position_setpoint)};
	uORB::Subscription _gyro_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _gyro_deriv_sub{ORB_ID(vehicle_angular_acceleration)};
	uORB::Subscription _thrust_sub{ORB_ID(thrust_desired_data)};

	vehicle_local_position_s _position{};
	vehicle_local_position_setpoint_s _accel_sp{};
	vehicle_angular_velocity_s _gyro{};
	vehicle_angular_acceleration_s _gyro_deriv{};
	thrust_desired_data_s _thrust{};

	uORB::Publication<linear_acceleration_feedback_s> _linear_pub{ORB_ID(linear_acceleration_feedback)};
	uORB::Publication<angular_acceleration_feedback_s> _angular_pub{ORB_ID(angular_acceleration_feedback)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::AF_ENABLE>) _enable,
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
