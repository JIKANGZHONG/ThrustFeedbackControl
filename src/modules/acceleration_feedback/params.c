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
#include <px4_platform_common/param.h>

/**
 * Enable acceleration feedback diagnostics.
 *
 * @boolean
 * @group Acceleration Feedback
 */
PARAM_DEFINE_INT32(AF_ENABLE, 0);

/**
 * Linear acceleration low-pass cutoff
 *
 * First-order filter on the NED acceleration, before the force residual.
 *
 * @unit Hz
 * @min 0.01
 * @decimal 2
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_ACC_CUTOFF, 20.0f);

/**
 * Angular KF rate process variance (x 1e-7)
 *
 * At 8 ms, Q_omega = setting * 1e-7 (rad/s)^2. Shared by all three axes.
 *
 * @min 0.0001
 * @decimal 4
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_KF_Q_OMEGA, 6.4f);

/**
 * Angular KF acceleration process variance
 *
 * Q_alpha in (rad/s^2)^2 at 8 ms. Also initializes the acceleration variance.
 *
 * @min 0.000001
 * @decimal 6
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_KF_Q_ALPHA, 0.01f);

/**
 * Angular KF rate measurement variance (x 1e-7)
 *
 * R = setting * 1e-7 (rad/s)^2 per observation. Also initializes the rate variance.
 *
 * @min 0.0001
 * @decimal 4
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_KF_R, 2.7f);

/**
 * Linear AF cutoff angular frequency.
 *
 * @unit rad/s
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_LIN_A, 63.0f);

/**
 * Angular AF cutoff angular frequency.
 *
 * @unit rad/s
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_ANG_B, 63.0f);

/**
 * Vehicle mass.
 *
 * @unit kg
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_MASS, 6.63f);

/**
 * FRD X-axis moment of inertia about the center of mass.
 *
 * @unit kg m^2
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_JXX, 0.0f);

/**
 * FRD Y-axis moment of inertia about the center of mass.
 *
 * @unit kg m^2
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_JYY, 0.0f);

/**
 * FRD Z-axis moment of inertia about the center of mass.
 *
 * @unit kg m^2
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_JZZ, 0.0f);

/**
 * Full-scale normalized thrust for each rotor, initially from the common bench endpoint.
 *
 * @unit N
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_THR_MAX, 37.5202f);

/**
 * Reaction moment per newton of axial thrust, initially from MN5008 KV340 with P18x6.1 CF.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_YAW_K, 0.0215424f);

/**
 * Absolute FRD X distance from the center of mass to the front right rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R1_X, 0.37f);

/**
 * Absolute FRD Y distance from the center of mass to the front right rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R1_Y, 0.42f);

/**
 * Absolute FRD X distance from the center of mass to the rear left rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R2_X, 0.405f);

/**
 * Absolute FRD Y distance from the center of mass to the rear left rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R2_Y, 0.42f);

/**
 * Absolute FRD X distance from the center of mass to the front left rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R3_X, 0.37f);

/**
 * Absolute FRD Y distance from the center of mass to the front left rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R3_Y, 0.42f);

/**
 * Absolute FRD X distance from the center of mass to the rear right rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R4_X, 0.405f);

/**
 * Absolute FRD Y distance from the center of mass to the rear right rotor.
 *
 * @unit m
 * @min 0
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_R4_Y, 0.42f);

/**
 * AF rotor thrust source
 *
 * 仅选中来源参与积分。其余来源持续计算并记录，失效不自动切换。
 *
 * @value 0 PWM fit
 * @value 1 TFC filtered measurement
 * @value 2 PWM and TFC fusion
 * @min 0
 * @max 2
 * @group Acceleration Feedback
 */
PARAM_DEFINE_INT32(AF_THRUST_MODE, 0);

/**
 * Main PWM actuator_outputs instance
 *
 * 主电机 PWM 的 uORB 实例号，实机历史日志为 2，使用前核对输出配置。
 *
 * @min 0
 * @max 3
 * @group Acceleration Feedback
 */
PARAM_DEFINE_INT32(AF_PWM_INST, 2);

/**
 * PWM prior variance for thrust fusion
 *
 * 单位 N²，初值取两组台架约束四阶拟合残差的均方值。零值禁用融合。
 *
 * @min 0
 * @decimal 5
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_FUS_P, 0.40943f);

/**
 * TFC observation variance for thrust fusion
 *
 * 单位 N²，初值取 log_51 悬停段四轴滤波升力样本方差均值，包含实际升力波动。
 *
 * @min 0
 * @decimal 5
 * @group Acceleration Feedback
 */
PARAM_DEFINE_FLOAT(AF_FUS_R, 0.06912f);

/**
 * Enable AF diagnostic integration on ground
 *
 * 仅限地面测试。地面支撑力会造成持续积分，实飞前设为 0。
 *
 * @boolean
 * @group Acceleration Feedback
 */
PARAM_DEFINE_INT32(AF_GND_TEST, 0);
