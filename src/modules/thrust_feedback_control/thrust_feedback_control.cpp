/****************************************************************************
 *
 *   Copyright (C) 2015 Mark Charlebois. All rights reserved.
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

#include "thrust_feedback_control.hpp"

px4::AppState ThrustFeedbackControl::appState;

// 单路电机的 IOLC 模型参数和控制状态。
typedef struct {
    uint64_t last_timestamp; // 上次计算的时间戳，单位为微秒。

    // a1～a3 和 b0 用于电机转速模型，c1～c3 用于推力模型。
    double a1, a2, a3;
    double b0;
    double c1, c2, c3;
    float kp, ki;                      // 比例增益和积分增益。
    float err, err_integral, limit_i;  // 推力跟踪误差、误差积分及其限值。
    double motorSpeed, motorSpeed_dot; // 内部模型估计的转速与转速变化率。
    // 限幅后输入、限幅前总输入、虚拟控制量、前馈和未加权反馈。
    double u, u_raw, v, u_ff, u_fb;
    double dt; // 完整控制周期的积分时长，单位为秒。
    float thrust_desired_dot, thrust_desired;
    float u_fb_coeff;
    double f_x, g_x; // 推力变化率模型的漂移项和输入增益。
    // 保存上一有效周期 g_x，用于积分状态坐标重标定。
    double g_x_prev;
    // 标记上一有效周期 g_x 是否可用于重标定。
    bool g_x_prev_valid;
    // 记录本周期积分重标定的实际比例，供日志验证。
    float g_x_rescale_ratio;
    // 记录重标定前后的积分状态，供验证积分输入贡献连续性。
    float err_integral_before_rescale, err_integral_after_rescale;
    double u_max;
    double motor_speed_max;

} IOLC;

// 由虚拟控制量求反馈输入，叠加前馈并将总输入限制在 [0, u_max]。
static void IOLC_ComputeOutput(double v, double f_x, double g_x, double u_ff, float u_fb_coeff, double u_max,
                               double &u_fb, double &u_raw, double &u)
{
    constexpr double kMinAbsGain = 1e-9; // 用于避免除以接近零的输入增益。

    u_fb = 0.0;

    const bool nominal_valid =
        PX4_ISFINITE(v) && PX4_ISFINITE(f_x) && PX4_ISFINITE(g_x) && fabs(g_x) > kMinAbsGain;

    if (nominal_valid) {
        u_fb = (v - f_x) / g_x;
    }

    const double safe_u_ff = PX4_ISFINITE(u_ff) ? u_ff : 0.0;
    // 记录限幅前的总输入，便于与限幅后输出对照。
    u_raw = safe_u_ff + static_cast<double>(u_fb_coeff) * u_fb;
    u = u_raw;

    if (!PX4_ISFINITE(u)) {
        u = 0.0;
    }
    u = (u > u_max) ? u_max : ((u < 0.0) ? 0.0 : u);
}

// 按相邻周期的输入增益比重标定历史积分，再累加本周期误差并限幅。
// 重标定用于减小 g_x 变化对积分对应控制输入 Ki*I/g_x 的影响。
template <typename IOLCType>
static void IOLC_UpdateIntegralWithGxRescale(IOLCType *iolc, bool rescale_enabled, float gx_min_parameter,
                                             float ratio_min_parameter, float ratio_max_parameter)
{
    constexpr double kMinimumPositiveGx = 1e-9;

    if (iolc == nullptr) {
        return;
    }

    // 记录旧积分，区分“坐标重标定”与“本周期误差积分”。
    iolc->err_integral_before_rescale = iolc->err_integral;
    iolc->err_integral_after_rescale = iolc->err_integral;
    iolc->g_x_rescale_ratio = 1.0f;

    if (iolc->thrust_desired <= 1e-3f) {
        // 期望推力接近零时清空积分，并使历史输入增益失效。
        iolc->err_integral = 0.0f;
        iolc->err_integral_after_rescale = 0.0f;
        iolc->g_x_prev_valid = false;
        return;
    }

    const double gx_min = (PX4_ISFINITE(gx_min_parameter) && gx_min_parameter > 0.0f)
                              ? static_cast<double>(gx_min_parameter)
                              : kMinimumPositiveGx;
    const bool gx_valid = PX4_ISFINITE(iolc->g_x) && iolc->g_x > gx_min;

    // 保护性程序：仅在当前 g_x 有效、启用重标定、上一有效周期 g_x 有效且大于最小阈值时执行比例缩放。
    if (gx_valid && rescale_enabled && iolc->g_x_prev_valid && PX4_ISFINITE(iolc->g_x_prev) &&
        iolc->g_x_prev > gx_min) {
        double ratio = iolc->g_x / iolc->g_x_prev;

        if (!PX4_ISFINITE(ratio) || ratio <= 0.0) {
            ratio = 1.0;
        }

        // 分别应用有效且为正的比例下限和上限。
        if (PX4_ISFINITE(ratio_min_parameter) && ratio_min_parameter > 0.0f &&
            ratio < static_cast<double>(ratio_min_parameter)) {
            ratio = static_cast<double>(ratio_min_parameter);
        }

        if (PX4_ISFINITE(ratio_max_parameter) && ratio_max_parameter > 0.0f &&
            ratio > static_cast<double>(ratio_max_parameter)) {
            ratio = static_cast<double>(ratio_max_parameter);
        }

        iolc->err_integral *= static_cast<float>(ratio);
        iolc->g_x_rescale_ratio = static_cast<float>(ratio);
    }

    if (gx_valid) {
        // 保存本周期有效的输入增益，供下一周期计算缩放比例。
        iolc->g_x_prev = iolc->g_x;
        iolc->g_x_prev_valid = true;
    } else {
        // 标记历史增益失效，避免下一周期沿用旧值。
        iolc->g_x_prev_valid = false;
    }
    // 保存重标定后的积分，供日志区分缩放和当期误差的贡献。
    iolc->err_integral_after_rescale = iolc->err_integral;
    // 以完整控制周期累加误差，并将积分限制在 ±limit_i。
    iolc->err_integral += iolc->err * static_cast<float>(iolc->dt);
    iolc->err_integral = math::constrain(iolc->err_integral, -iolc->limit_i, iolc->limit_i);
}

// 计算单路电机本周期的控制输出，并用 Euler 子步推进内部转速模型。
void IOLC_Calculate(IOLC *iolc, bool integral_rescale_enabled, float integral_rescale_gx_min,
                    float integral_rescale_ratio_min, float integral_rescale_ratio_max)
{
    if (iolc == NULL) {
        return;
    }

    uint64_t time_now = hrt_absolute_time();
    // double dt = math::constrain(((time_now - iolc->last_timestamp) * 1e-6f), 0.001f, 0.0025f);
    double dt = 0.001; // 首次计算使用1 ms

    if (iolc->last_timestamp > 0) {
        double dt_real = (time_now - iolc->last_timestamp) * 1e-6;

        // 正常 100 Hz 更新对应 10 ms，积分时长限制在 1～20 ms。
        dt = math::constrain(dt_real, 0.001, 0.02);
    }

    iolc->last_timestamp = time_now;
    iolc->dt = dt;

    // 按当前转速求模型漂移项 f_x 和输入增益 g_x，随后更新积分。
    iolc->f_x =
        (3 * iolc->c3 * iolc->motorSpeed * iolc->motorSpeed + 2 * iolc->c2 * iolc->motorSpeed + iolc->c1) *
        (iolc->a3 * iolc->motorSpeed * iolc->motorSpeed * iolc->motorSpeed +
         iolc->a2 * iolc->motorSpeed * iolc->motorSpeed + iolc->a1 * iolc->motorSpeed);

    iolc->g_x = (iolc->b0 * (3 * iolc->c3 * iolc->motorSpeed * iolc->motorSpeed +
                             2 * iolc->c2 * iolc->motorSpeed + iolc->c1));

    IOLC_UpdateIntegralWithGxRescale(iolc, integral_rescale_enabled, integral_rescale_gx_min,
                                     integral_rescale_ratio_min, integral_rescale_ratio_max);

    iolc->v = iolc->thrust_desired_dot + iolc->kp * iolc->err + iolc->ki * iolc->err_integral;

    IOLC_ComputeOutput(iolc->v, iolc->f_x, iolc->g_x, iolc->u_ff, iolc->u_fb_coeff, iolc->u_max, iolc->u_fb,
                       iolc->u_raw, iolc->u);


    // Euler integration of the internal motor-speed model
	// iolc->motorSpeed_dot = (iolc->a3*iolc->motorSpeed*iolc->motorSpeed*iolc->motorSpeed +
	// 				iolc->a2*iolc->motorSpeed*iolc->motorSpeed + iolc->a1*iolc->motorSpeed + iolc->b0*iolc->u);
	// iolc->motorSpeed = iolc->motorSpeed + iolc->motorSpeed_dot*dt;
	// iolc->motorSpeed = math::constrain(iolc->motorSpeed, 100.0, iolc->motor_speed_max);

    // 子步内沿用本周期控制输出，每步重算转速变化率并限幅，步长最长为 2.5 ms。
    double remaining_dt = dt;

    while (remaining_dt > 1e-9) {
        const double step_dt = (remaining_dt > 0.0025) ? 0.0025 : remaining_dt;

        iolc->motorSpeed_dot = iolc->a3 * iolc->motorSpeed * iolc->motorSpeed * iolc->motorSpeed +
                               iolc->a2 * iolc->motorSpeed * iolc->motorSpeed + iolc->a1 * iolc->motorSpeed +
                               iolc->b0 * iolc->u;

        iolc->motorSpeed += iolc->motorSpeed_dot * step_dt;

        iolc->motorSpeed = math::constrain(iolc->motorSpeed, 100.0, iolc->motor_speed_max);

        remaining_dt -= step_dt;
    }
}

// 收到参数更新通知时刷新本模块的参数缓存。
void ThrustFeedbackControl::parameters_update()
{
    if (_parameter_update_sub.updated()) {
        parameter_update_s param_update;
        _parameter_update_sub.copy(&param_update);

        updateParams();
    }
}

// 运行推力反馈控制主循环，处理传感器标定、推力估计、四路控制和数据发布。
int ThrustFeedbackControl::main()
{
    appState.setRunning(true);

    // 订阅四路压力式力传感器的原始数据。
    int thrustdata_sub_fd = orb_subscribe(ORB_ID(pressure_force_sensor));

    // 传感器订阅间隔设为 0，按话题实际更新接收数据。
    orb_set_interval(thrustdata_sub_fd, 0);

    // 订阅飞控的期望推力和开环控制量，订阅间隔设为 10 ms。
    int thrustdesireddata_sub_fd = orb_subscribe(ORB_ID(thrust_desired_data));
    orb_set_interval(thrustdesireddata_sub_fd, 10);

    // 订阅解锁状态，仅在确认未解锁后采集自动零偏样本。
    int actuator_armed_sub_fd = orb_subscribe(ORB_ID(actuator_armed));

    // 按索引轮询力传感器 [0]、期望推力 [1] 和解锁状态 [2]。
    px4_pollfd_struct_t fds[] = {
        {.fd = thrustdata_sub_fd, .events = POLLIN},
        {.fd = thrustdesireddata_sub_fd, .events = POLLIN},
        {.fd = actuator_armed_sub_fd, .events = POLLIN},
    };

    int error_counter = 0;
    struct pressure_force_sensor_s sensordata{};
    struct thrust_desired_data_s thrustdesireddata{};
    struct actuator_armed_s actuator_armed{};
    bool armed_state_known = false;

    // 启动阶段四路力传感器自动零偏标定
    // 标定是否已经完成。
    static bool sensor_bias_initialized = false;
    // 标定计时是否已经开始。
    static bool sensor_bias_timer_started = false;
    // 第一帧标定样本时间，单位 us。
    static uint64_t sensor_bias_start_time = 0;
    // 已累计的样本数量。
    static uint32_t sensor_bias_sample_count = 0;
    // 四路原始传感器数据累加值，单位仍为 g。
    static double sensor_bias_sum[4] = {};
    // 最终自动零偏，单位为 g。
    static float sensor_auto_bias[4] = {};
    // 最大标定时间 4 s。
    constexpr uint64_t kSensorBiasDurationUs = 4000000ULL;

    // 四路电机各自保存 IOLC 状态和积分历史。
    static IOLC _iolc = {};
    static IOLC _iolc2 = {};
    static IOLC _iolc3 = {};
    static IOLC _iolc4 = {};
    static ThrustKalmanFilter thrust_kalman_filter_measure{1.0f};
    // 四路实测推力变化率，由独立的 Kalman 实例估计。
    float thrust_measure_dot[4] = {};
    // 首次收到有效解锁状态后，armed_state_known 才置为 true。

    // 为四路电机分别设置非线性模型系数和初始转速。
    _iolc.a1 = iolc_a1;
    _iolc.a2 = iolc_a2;
    _iolc.a3 = iolc_a3;
    _iolc.b0 = iolc_b0;
    _iolc.c1 = iolc_c1;
    _iolc.c2 = iolc_c2;
    _iolc.c3 = iolc_c3;
    _iolc.motorSpeed = motorSpeed_FF;

    _iolc2.a1 = iolc_a1;
    _iolc2.a2 = iolc_a2;
    _iolc2.a3 = iolc_a3;
    _iolc2.b0 = iolc_b0;
    _iolc2.c1 = iolc_c1;
    _iolc2.c2 = iolc_c2;
    _iolc2.c3 = iolc_c3;
    _iolc2.motorSpeed = motorSpeed_FF;

    _iolc3.a1 = iolc_a1;
    _iolc3.a2 = iolc_a2;
    _iolc3.a3 = iolc_a3;
    _iolc3.b0 = iolc_b0;
    _iolc3.c1 = iolc_c1;
    _iolc3.c2 = iolc_c2;
    _iolc3.c3 = iolc_c3;
    _iolc3.motorSpeed = motorSpeed_FF;

    _iolc4.a1 = iolc_a1;
    _iolc4.a2 = iolc_a2;
    _iolc4.a3 = iolc_a3;
    _iolc4.b0 = iolc_b0;
    _iolc4.c1 = iolc_c1;
    _iolc4.c2 = iolc_c2;
    _iolc4.c3 = iolc_c3;
    _iolc4.motorSpeed = motorSpeed_FF;

    // 完成四路传感器零偏计算。
    // 正常情况下在 4 s 后调用；如果标定过程中提前解锁，
    // 则立即使用当前已经采集的样本完成标定。
    auto finalize_sensor_bias = [&]() {
        if (sensor_bias_initialized) {
            return;
        }

        if (sensor_bias_sample_count > 0) {
            const double inv_n = 1.0 / static_cast<double>(sensor_bias_sample_count);

            // 后续补偿采用：
            // raw + param_bias + auto_bias
            // 因此自动零偏取静止时原始数据平均值的负数。
            sensor_auto_bias[0] = static_cast<float>(-sensor_bias_sum[0] * inv_n);
            sensor_auto_bias[1] = static_cast<float>(-sensor_bias_sum[1] * inv_n);
            sensor_auto_bias[2] = static_cast<float>(-sensor_bias_sum[2] * inv_n);
            sensor_auto_bias[3] = static_cast<float>(-sensor_bias_sum[3] * inv_n);

            PX4_INFO("TFC auto bias = [%.2f, %.2f, %.2f, %.2f] g, n=%u", (double)sensor_auto_bias[0],
                     (double)sensor_auto_bias[1], (double)sensor_auto_bias[2], (double)sensor_auto_bias[3],
                     (unsigned int)sensor_bias_sample_count);
        } else {
            // 如果解锁时仍未收到任何传感器样本，
            // 自动零偏保持为 0。
            PX4_WARN("TFC auto bias failed: no samples");
        }
        sensor_bias_initialized = true;
    };

    while (appState.isRunning()) {
        parameters_update();

        // 记录本轮是否收到新样本及其采样间隔，供实测推力变化率滤波使用。
        bool thrust_measure_updated = false;
        float thrust_measure_dt = 0.0f;

        int poll_ret = px4_poll(fds, 3, 1000);

        if (poll_ret == 0) {
            PX4_ERR("Got no data within a second");
        } else if (poll_ret < 0) {
            if (error_counter < 10 || error_counter % 50 == 0) {
                PX4_ERR("ERROR RETURN VALUE FROM POLL(): %d", poll_ret);
            }
            error_counter++;
        } else {
            // 先处理飞控解锁状态，避免解锁后的样本被计入零偏。
            if (fds[2].revents & POLLIN) {
                orb_copy(ORB_ID(actuator_armed), actuator_armed_sub_fd, &actuator_armed);
                armed_state_known = true;

                // 若 4 s 标定尚未完成就提前解锁，立即使用当前累计样本完成零偏计算。
                if (actuator_armed.armed && !sensor_bias_initialized) {
                    finalize_sensor_bias();
                    PX4_INFO("TFC auto bias finalized by arming");
                }
            }
            // 新的四路力传感器数据到达。
            if (fds[0].revents & POLLIN) {
                orb_copy(ORB_ID(pressure_force_sensor), thrustdata_sub_fd, &sensordata);

                // 自动零偏采集：仅在尚未完成标定、armed 状态已知且当前未解锁时执行。
                if (!sensor_bias_initialized && armed_state_known && !actuator_armed.armed) {
                    const uint64_t now_us = hrt_absolute_time();

                    // 第一帧有效标定样本启动 4 s 计时。
                    if (!sensor_bias_timer_started) {
                        sensor_bias_start_time = now_us;
                        sensor_bias_timer_started = true;
                        PX4_INFO("TFC auto bias calibration started");
                    }

                    // data1~data4 为 uint16，单位为 g；0 为合法值，不做 0 值过滤。
                    sensor_bias_sum[0] += static_cast<double>(sensordata.data1);
                    sensor_bias_sum[1] += static_cast<double>(sensordata.data2);
                    sensor_bias_sum[2] += static_cast<double>(sensordata.data3);
                    sensor_bias_sum[3] += static_cast<double>(sensordata.data4);
                    sensor_bias_sample_count++;

                    // 当前样本先计入统计，再判断是否达到 4 s。
                    if ((now_us - sensor_bias_start_time) >= kSensorBiasDurationUs) {
                        finalize_sensor_bias();
                    }
                }

                thrustdata.timestamp = hrt_absolute_time();
                static uint64_t last_timestamp = thrustdata.timestamp;

                // 将以克计的原始读数除以 1000，换算到推力记录使用的尺度。
                thrustdata.thrust_raw_data[0] = sensordata.data1 / 1000.0f;
                thrustdata.thrust_raw_data[1] = sensordata.data2 / 1000.0f;
                thrustdata.thrust_raw_data[2] = sensordata.data3 / 1000.0f;
                thrustdata.thrust_raw_data[3] = sensordata.data4 / 1000.0f;

                // 标定未完成时 auto_bias = 0；完成后使用本次上电得到的零偏。
                const float auto_bias0 = sensor_bias_initialized ? sensor_auto_bias[0] : 0.0f;
                const float auto_bias1 = sensor_bias_initialized ? sensor_auto_bias[1] : 0.0f;
                const float auto_bias2 = sensor_bias_initialized ? sensor_auto_bias[2] : 0.0f;
                const float auto_bias3 = sensor_bias_initialized ? sensor_auto_bias[3] : 0.0f;

                // 将原始读数、参数偏置和本次上电估计的零偏相加，再进行单位换算。
                thrustdata.thrust_raw_comp[0] =
                    (static_cast<float>(sensordata.data1) + _param_sensor1_bias1.get() + auto_bias0) / 1000.0f;
                thrustdata.thrust_raw_comp[1] =
                    (static_cast<float>(sensordata.data2) + _param_sensor2_bias1.get() + auto_bias1) / 1000.0f;
                thrustdata.thrust_raw_comp[2] =
                    (static_cast<float>(sensordata.data3) + _param_sensor3_bias1.get() + auto_bias2) / 1000.0f;
                thrustdata.thrust_raw_comp[3] =
                    (static_cast<float>(sensordata.data4) + _param_sensor4_bias1.get() + auto_bias3) / 1000.0f;

                thrustdata.sensor_auto_bias[0] = auto_bias0 / 1000.0f;
                thrustdata.sensor_auto_bias[1] = auto_bias1 / 1000.0f;
                thrustdata.sensor_auto_bias[2] = auto_bias2 / 1000.0f;
                thrustdata.sensor_auto_bias[3] = auto_bias3 / 1000.0f;
                // 将零偏补偿后的推力限制在 0～4。
                thrustdata.thrust_raw_comp[0] = math::constrain(thrustdata.thrust_raw_comp[0], 0.0f, 4.0f);
                thrustdata.thrust_raw_comp[1] = math::constrain(thrustdata.thrust_raw_comp[1], 0.0f, 4.0f);
                thrustdata.thrust_raw_comp[2] = math::constrain(thrustdata.thrust_raw_comp[2], 0.0f, 4.0f);
                thrustdata.thrust_raw_comp[3] = math::constrain(thrustdata.thrust_raw_comp[3], 0.0f, 4.0f);

                // 根据相邻传感器样本的时间戳计算滤波步长，单位为秒。
                float dt = (float)(thrustdata.timestamp - last_timestamp) / 1000000.0f;
                thrust_measure_dt = dt;
                thrust_measure_updated = true;

                // 对四路补偿后的实测推力分别进行二阶 Kalman 滤波。
                thrustdata.thrust_kalman_filter_data[0] =
                    thrust_kalman_filter.thrust_kalman_filter_BFS1(dt, thrustdata.thrust_raw_comp[0]);
                thrustdata.thrust_kalman_filter_data[1] =
                    thrust_kalman_filter.thrust_kalman_filter_BFS2(dt, thrustdata.thrust_raw_comp[1]);
                thrustdata.thrust_kalman_filter_data[2] =
                    thrust_kalman_filter.thrust_kalman_filter_BFS3(dt, thrustdata.thrust_raw_comp[2]);
                thrustdata.thrust_kalman_filter_data[3] =
                    thrust_kalman_filter.thrust_kalman_filter_BFS4(dt, thrustdata.thrust_raw_comp[3]);
                // 将滤波后的实测推力限制在 0～4。
                thrustdata.thrust_kalman_filter_data[0] =
                    math::constrain(thrustdata.thrust_kalman_filter_data[0], 0.0f, 4.0f);
                thrustdata.thrust_kalman_filter_data[1] =
                    math::constrain(thrustdata.thrust_kalman_filter_data[1], 0.0f, 4.0f);
                thrustdata.thrust_kalman_filter_data[2] =
                    math::constrain(thrustdata.thrust_kalman_filter_data[2], 0.0f, 4.0f);
                thrustdata.thrust_kalman_filter_data[3] =
                    math::constrain(thrustdata.thrust_kalman_filter_data[3], 0.0f, 4.0f);
                last_timestamp = thrustdata.timestamp;
                _thrustdata_pub.publish(thrustdata);
            }

            // 收到新的期望推力样本时更新目标及其变化率。
            if (fds[1].revents & POLLIN) {
                orb_copy(ORB_ID(thrust_desired_data), thrustdesireddata_sub_fd, &thrustdesireddata);

                thrustdesireddata.timestamp = hrt_absolute_time();
                static uint64_t last_timestamp_dt = thrustdesireddata.timestamp;

                // 将各路非有限期望指令置零，再用于推力换算与前馈计算。
                auto clean_desired = [](float raw) -> float {
                    if (!PX4_ISFINITE(raw)) {
                        return 0.0f;
                    }

                    return math::constrain(raw, 0.0f, 1.0f);
                };

                // 将有效的归一化推力指令限制在 [0, 1]。
                const float des1 = clean_desired(thrustdesireddata.thrust_desired1);
                const float des2 = clean_desired(thrustdesireddata.thrust_desired2);
                const float des3 = clean_desired(thrustdesireddata.thrust_desired3);
                const float des4 = clean_desired(thrustdesireddata.thrust_desired4);

                // 写回已校验的归一化指令，供各路前馈计算。
                thrustdesireddata.thrust_desired1 = des1;
                thrustdesireddata.thrust_desired2 = des2;
                thrustdesireddata.thrust_desired3 = des3;
                thrustdesireddata.thrust_desired4 = des4;

                // 将归一化指令换算为控制器使用的期望推力。
                _thrust_desired(0) = _param_tfc_pwm_to_thrust_factor1.get() * des1;
                _thrust_desired(1) = _param_tfc_pwm_to_thrust_factor2.get() * des2;
                _thrust_desired(2) = _param_tfc_pwm_to_thrust_factor3.get() * des3;
                _thrust_desired(3) = _param_tfc_pwm_to_thrust_factor4.get() * des4;

                _thrust_desired(0) = math::constrain(_thrust_desired(0), 0.0f, _param_tfc_thrust_max.get());
                _thrust_desired(1) = math::constrain(_thrust_desired(1), 0.0f, _param_tfc_thrust_max.get());
                _thrust_desired(2) = math::constrain(_thrust_desired(2), 0.0f, _param_tfc_thrust_max.get());
                _thrust_desired(3) = math::constrain(_thrust_desired(3), 0.0f, _param_tfc_thrust_max.get());
                float dt_dt = (float)(thrustdesireddata.timestamp - last_timestamp_dt) / 1000000.0f;

                // 用各路 DThrust Kalman 滤波器估计期望推力变化率。
                _thrust_desired_dot(0) =
                    thrust_kalman_filter.thrust_kalman_filter_DThrust1(dt_dt, _thrust_desired(0));
                _thrust_desired_dot(1) =
                    thrust_kalman_filter.thrust_kalman_filter_DThrust2(dt_dt, _thrust_desired(1));
                _thrust_desired_dot(2) =
                    thrust_kalman_filter.thrust_kalman_filter_DThrust3(dt_dt, _thrust_desired(2));
                _thrust_desired_dot(3) =
                    thrust_kalman_filter.thrust_kalman_filter_DThrust4(dt_dt, _thrust_desired(3));

                last_timestamp_dt = thrustdesireddata.timestamp;
            }
        }

        // 按参数选择闭环反馈使用的实测推力来源。
        if (_param_tfc_use_filtered_thrust.get() > 0.5f) {
            _thrust_measure(0) = thrustdata.thrust_kalman_filter_data[0];
            _thrust_measure(1) = thrustdata.thrust_kalman_filter_data[1];
            _thrust_measure(2) = thrustdata.thrust_kalman_filter_data[2];
            _thrust_measure(3) = thrustdata.thrust_kalman_filter_data[3];
        } else {
            _thrust_measure(0) = thrustdata.thrust_raw_comp[0];
            _thrust_measure(1) = thrustdata.thrust_raw_comp[1];
            _thrust_measure(2) = thrustdata.thrust_raw_comp[2];
            _thrust_measure(3) = thrustdata.thrust_raw_comp[3];
        }

        // 有新样本时，用独立滤波状态估计所选实测推力的变化率。
        if (thrust_measure_updated) {
            thrust_measure_dot[0] = thrust_kalman_filter_measure.thrust_kalman_filter_DThrust1(
                thrust_measure_dt, _thrust_measure(0));
            thrust_measure_dot[1] = thrust_kalman_filter_measure.thrust_kalman_filter_DThrust2(
                thrust_measure_dt, _thrust_measure(1));
            thrust_measure_dot[2] = thrust_kalman_filter_measure.thrust_kalman_filter_DThrust3(
                thrust_measure_dt, _thrust_measure(2));
            thrust_measure_dot[3] = thrust_kalman_filter_measure.thrust_kalman_filter_DThrust4(
                thrust_measure_dt, _thrust_measure(3));
        }

        // 四路推力闭环共用反馈权重和前馈增益，各路仍使用独立的期望推力。
        const float k_fb = _param_tfc_iolc_kfb.get();
        const float k_ff = _param_tfc_iolc_kff.get();
        _u_fb_coeff(0) = k_fb;
        _u_fb_coeff(1) = k_fb;
        _u_fb_coeff(2) = k_fb;
        _u_fb_coeff(3) = k_fb;

        // 电机归一化输入上限和模型转速上限。
        double u_max = static_cast<double>(_param_tfc_u_max.get());
        double motor_speed_max = static_cast<double>(_param_tfc_motor_speed_max.get());

        if (u_max < 0.0) {
            u_max = 0.0;
        } else if (u_max > 1.0) {
            u_max = 1.0;
        }

        if (motor_speed_max < 100.0) {
            motor_speed_max = 100.0;
        }

        // 读取积分重标定开关、有效输入增益门槛及可选的缩放比例上下限。
        const bool integral_rescale_enabled = _param_tfc_ires_en.get() > 0.5f;
        const float integral_rescale_gx_min = _param_tfc_ires_gmin.get();
        const float integral_rescale_ratio_min = _param_tfc_ires_rmin.get();
        const float integral_rescale_ratio_max = _param_tfc_ires_rmax.get();

        // 第 1 路绑定本路增益、期望推力和测量值后执行 IOLC。
        _iolc.kp = _param_tfc_iolc_kp1.get();
        _iolc.ki = _param_tfc_iolc_ki1.get();
        _iolc.limit_i = _param_tfc_lim_i.get();
        _iolc.thrust_desired = _thrust_desired(0);
        _iolc_u_ff(0) = k_ff * thrustdesireddata.thrust_desired1;
        _iolc.u_ff = _iolc_u_ff(0);
        _iolc.u_fb_coeff = _u_fb_coeff(0);
        _iolc.err = _thrust_desired(0) - _thrust_measure(0);
        _iolc.thrust_desired_dot = _thrust_desired_dot(0);
        _iolc.u_max = u_max;
        _iolc.motor_speed_max = motor_speed_max;
        IOLC_Calculate(&_iolc, integral_rescale_enabled, integral_rescale_gx_min, integral_rescale_ratio_min,
                       integral_rescale_ratio_max);

        // 第 2 路绑定本路增益、期望推力和测量值后执行 IOLC。
        _iolc2.kp = _param_tfc_iolc_kp2.get();
        _iolc2.ki = _param_tfc_iolc_ki2.get();
        _iolc2.limit_i = _param_tfc_lim_i.get();
        _iolc2.thrust_desired = _thrust_desired(1);
        _iolc_u_ff(1) = k_ff * thrustdesireddata.thrust_desired2;
        _iolc2.u_ff = _iolc_u_ff(1);
        _iolc2.u_fb_coeff = _u_fb_coeff(1);
        _iolc2.err = _thrust_desired(1) - _thrust_measure(1);
        _iolc2.thrust_desired_dot = _thrust_desired_dot(1);
        _iolc2.u_max = u_max;
        _iolc2.motor_speed_max = motor_speed_max;
        IOLC_Calculate(&_iolc2, integral_rescale_enabled, integral_rescale_gx_min, integral_rescale_ratio_min,
                       integral_rescale_ratio_max);

        // 第 3 路绑定本路增益、期望推力和测量值后执行 IOLC。
        _iolc3.kp = _param_tfc_iolc_kp3.get();
        _iolc3.ki = _param_tfc_iolc_ki3.get();
        _iolc3.limit_i = _param_tfc_lim_i.get();
        _iolc3.thrust_desired = _thrust_desired(2);
        _iolc_u_ff(2) = k_ff * thrustdesireddata.thrust_desired3;
        _iolc3.u_ff = _iolc_u_ff(2);
        _iolc3.u_fb_coeff = _u_fb_coeff(2);
        _iolc3.err = _thrust_desired(2) - _thrust_measure(2);
        _iolc3.thrust_desired_dot = _thrust_desired_dot(2);
        _iolc3.u_max = u_max;
        _iolc3.motor_speed_max = motor_speed_max;
        IOLC_Calculate(&_iolc3, integral_rescale_enabled, integral_rescale_gx_min, integral_rescale_ratio_min,
                       integral_rescale_ratio_max);

        // 第 4 路绑定本路增益、期望推力和测量值后执行 IOLC。
        _iolc4.kp = _param_tfc_iolc_kp4.get();
        _iolc4.ki = _param_tfc_iolc_ki4.get();
        _iolc4.limit_i = _param_tfc_lim_i.get();
        _iolc4.thrust_desired = _thrust_desired(3);
        _iolc_u_ff(3) = k_ff * thrustdesireddata.thrust_desired4;
        _iolc4.u_ff = _iolc_u_ff(3);
        _iolc4.u_fb_coeff = _u_fb_coeff(3);
        _iolc4.err = _thrust_desired(3) - _thrust_measure(3);
        _iolc4.thrust_desired_dot = _thrust_desired_dot(3);
        _iolc4.u_max = u_max;
        _iolc4.motor_speed_max = motor_speed_max;
        IOLC_Calculate(&_iolc4, integral_rescale_enabled, integral_rescale_gx_min, integral_rescale_ratio_min,
                       integral_rescale_ratio_max);

        // 记录控制周期的内部状态和输出。

        // 内部模型估计的转速变化率。
        thrustcontroldata.motor_speed_dot[0] = static_cast<float>(_iolc.motorSpeed_dot);
        thrustcontroldata.motor_speed_dot[1] = static_cast<float>(_iolc2.motorSpeed_dot);
        thrustcontroldata.motor_speed_dot[2] = static_cast<float>(_iolc3.motorSpeed_dot);
        thrustcontroldata.motor_speed_dot[3] = static_cast<float>(_iolc4.motorSpeed_dot);

        // 内部模型估计的电机转速。
        thrustcontroldata.motor_speed[0] = static_cast<float>(_iolc.motorSpeed);
        thrustcontroldata.motor_speed[1] = static_cast<float>(_iolc2.motorSpeed);
        thrustcontroldata.motor_speed[2] = static_cast<float>(_iolc3.motorSpeed);
        thrustcontroldata.motor_speed[3] = static_cast<float>(_iolc4.motorSpeed);

        // 推力模型的漂移项 f(x)。
        thrustcontroldata.f_x[0] = static_cast<float>(_iolc.f_x);
        thrustcontroldata.f_x[1] = static_cast<float>(_iolc2.f_x);
        thrustcontroldata.f_x[2] = static_cast<float>(_iolc3.f_x);
        thrustcontroldata.f_x[3] = static_cast<float>(_iolc4.f_x);

        // 推力模型的输入增益 g(x)。
        thrustcontroldata.g_x[0] = static_cast<float>(_iolc.g_x);
        thrustcontroldata.g_x[1] = static_cast<float>(_iolc2.g_x);
        thrustcontroldata.g_x[2] = static_cast<float>(_iolc3.g_x);
        thrustcontroldata.g_x[3] = static_cast<float>(_iolc4.g_x);

        // 完整控制周期的积分时长，单位为秒。
        thrustcontroldata.deta_t[0] = static_cast<float>(_iolc.dt);
        thrustcontroldata.deta_t[1] = static_cast<float>(_iolc2.dt);
        thrustcontroldata.deta_t[2] = static_cast<float>(_iolc3.dt);
        thrustcontroldata.deta_t[3] = static_cast<float>(_iolc4.dt);

        // 推力跟踪误差，取期望值减实测值。
        thrustcontroldata.thrust_error[0] = _iolc.err;
        thrustcontroldata.thrust_error[1] = _iolc2.err;
        thrustcontroldata.thrust_error[2] = _iolc3.err;
        thrustcontroldata.thrust_error[3] = _iolc4.err;

        // 各路期望推力。
        thrustcontroldata.thrust_desired[0] = _thrust_desired(0);
        thrustcontroldata.thrust_desired[1] = _thrust_desired(1);
        thrustcontroldata.thrust_desired[2] = _thrust_desired(2);
        thrustcontroldata.thrust_desired[3] = _thrust_desired(3);

        // 各路期望推力变化率。
        thrustcontroldata.thrust_desired_dot[0] = _thrust_desired_dot(0);
        thrustcontroldata.thrust_desired_dot[1] = _thrust_desired_dot(1);
        thrustcontroldata.thrust_desired_dot[2] = _thrust_desired_dot(2);
        thrustcontroldata.thrust_desired_dot[3] = _thrust_desired_dot(3);

        // 由独立 Kalman 实例估计的实测推力变化率。
        thrustcontroldata.thrust_measure_dot[0] = thrust_measure_dot[0];
        thrustcontroldata.thrust_measure_dot[1] = thrust_measure_dot[1];
        thrustcontroldata.thrust_measure_dot[2] = thrust_measure_dot[2];
        thrustcontroldata.thrust_measure_dot[3] = thrust_measure_dot[3];

        // 乘以反馈权重后的控制输入分量。
        thrustcontroldata.thrust_feedback_out[0] = _u_fb_coeff(0) * static_cast<float>(_iolc.u_fb);
        thrustcontroldata.thrust_feedback_out[1] = _u_fb_coeff(1) * static_cast<float>(_iolc2.u_fb);
        thrustcontroldata.thrust_feedback_out[2] = _u_fb_coeff(2) * static_cast<float>(_iolc3.u_fb);
        thrustcontroldata.thrust_feedback_out[3] = _u_fb_coeff(3) * static_cast<float>(_iolc4.u_fb);

        // 叠加前馈与加权反馈并限幅后的 IOLC 输出。
        _total_output(0) = static_cast<float>(_iolc.u);
        _total_output(1) = static_cast<float>(_iolc2.u);
        _total_output(2) = static_cast<float>(_iolc3.u);
        _total_output(3) = static_cast<float>(_iolc4.u);

        // 公共前馈增益与各路归一化期望指令的乘积。
        thrustcontroldata.thrust_feedforward_out[0] = _iolc_u_ff(0);
        thrustcontroldata.thrust_feedforward_out[1] = _iolc_u_ff(1);
        thrustcontroldata.thrust_feedforward_out[2] = _iolc_u_ff(2);
        thrustcontroldata.thrust_feedforward_out[3] = _iolc_u_ff(3);

        // 限幅在 [0, u_max] 内的归一化闭环输出。
        thrustcontroldata.thrust_control_out[0] = _total_output(0);
        thrustcontroldata.thrust_control_out[1] = _total_output(1);
        thrustcontroldata.thrust_control_out[2] = _total_output(2);
        thrustcontroldata.thrust_control_out[3] = _total_output(3);

        // 将归一化闭环输出映射到 PX4 执行器信号范围 [-1, 1]。
        thrustcontroldata.thrust_control_out_pwm[0] =
            math::constrain((2.f * _total_output(0) - 1.f), -1.f, 1.f);
        thrustcontroldata.thrust_control_out_pwm[1] =
            math::constrain((2.f * _total_output(1) - 1.f), -1.f, 1.f);
        thrustcontroldata.thrust_control_out_pwm[2] =
            math::constrain((2.f * _total_output(2) - 1.f), -1.f, 1.f);
        thrustcontroldata.thrust_control_out_pwm[3] =
            math::constrain((2.f * _total_output(3) - 1.f), -1.f, 1.f);

        // 逐路融合闭环输出和开环控制信号。
        _thrust_kalman_filter_control_out(0) = thrust_kalman_filter.thrust_kalman_filter_u1(
            thrustcontroldata.thrust_control_out_pwm[0], thrustdesireddata.open_loop_control_output1);
        _thrust_kalman_filter_control_out(1) = thrust_kalman_filter.thrust_kalman_filter_u2(
            thrustcontroldata.thrust_control_out_pwm[1], thrustdesireddata.open_loop_control_output2);
        _thrust_kalman_filter_control_out(2) = thrust_kalman_filter.thrust_kalman_filter_u3(
            thrustcontroldata.thrust_control_out_pwm[2], thrustdesireddata.open_loop_control_output3);
        _thrust_kalman_filter_control_out(3) = thrust_kalman_filter.thrust_kalman_filter_u4(
            thrustcontroldata.thrust_control_out_pwm[3], thrustdesireddata.open_loop_control_output4);

        thrustcontroldata.thrust_kalman_filter_control_out_pwm[0] =
            math::constrain(_thrust_kalman_filter_control_out(0), -1.f, 1.f);
        thrustcontroldata.thrust_kalman_filter_control_out_pwm[1] =
            math::constrain(_thrust_kalman_filter_control_out(1), -1.f, 1.f);
        thrustcontroldata.thrust_kalman_filter_control_out_pwm[2] =
            math::constrain(_thrust_kalman_filter_control_out(2), -1.f, 1.f);
        thrustcontroldata.thrust_kalman_filter_control_out_pwm[3] =
            math::constrain(_thrust_kalman_filter_control_out(3), -1.f, 1.f);

        // 各路推力跟踪误差的积分状态。
        thrustcontroldata.err_integral[0] = _iolc.err_integral;
        thrustcontroldata.err_integral[1] = _iolc2.err_integral;
        thrustcontroldata.err_integral[2] = _iolc3.err_integral;
        thrustcontroldata.err_integral[3] = _iolc4.err_integral;

        // 虚拟控制量为期望推力变化率、比例项和积分项之和。
        thrustcontroldata.virtual_control[0] = static_cast<float>(_iolc.v);
        thrustcontroldata.virtual_control[1] = static_cast<float>(_iolc2.v);
        thrustcontroldata.virtual_control[2] = static_cast<float>(_iolc3.v);
        thrustcontroldata.virtual_control[3] = static_cast<float>(_iolc4.v);

        // 将比例、积分、期望推力变化率和漂移补偿换算为加权输入分量，供日志分析。
        auto log_input_contributions = [](double g_x, float u_fb_coeff, float kp, float ki, float err,
                                          float err_integral, float desired_dot, double f_x, float &u_p,
                                          float &u_i, float &u_Tdot, float &u_nolin) {
            if (PX4_ISFINITE(g_x) && g_x > 1e-9) {
                const double inv_g_x = 1.0 / g_x;
                u_p = static_cast<float>(static_cast<double>(u_fb_coeff) * static_cast<double>(kp) *
                                         static_cast<double>(err) * inv_g_x);
                u_i = static_cast<float>(static_cast<double>(u_fb_coeff) * static_cast<double>(ki) *
                                         static_cast<double>(err_integral) * inv_g_x);
                u_Tdot = static_cast<float>(static_cast<double>(u_fb_coeff) * static_cast<double>(desired_dot) *
                                            inv_g_x);
                u_nolin = static_cast<float>(-static_cast<double>(u_fb_coeff) * f_x * inv_g_x);
            } else {
                u_p = 0.0f;
                u_i = 0.0f;
                u_Tdot = 0.0f;
                u_nolin = 0.0f;
            }
        };

        log_input_contributions(_iolc.g_x, _iolc.u_fb_coeff, _iolc.kp, _iolc.ki, _iolc.err, _iolc.err_integral,
                                _iolc.thrust_desired_dot, _iolc.f_x, thrustcontroldata.fb_p_part[0],
                                thrustcontroldata.fb_i_part[0], thrustcontroldata.fb_tdot_part[0],
                                thrustcontroldata.fb_nolin_part[0]);
        log_input_contributions(_iolc2.g_x, _iolc2.u_fb_coeff, _iolc2.kp, _iolc2.ki, _iolc2.err,
                                _iolc2.err_integral, _iolc2.thrust_desired_dot, _iolc2.f_x,
                                thrustcontroldata.fb_p_part[1], thrustcontroldata.fb_i_part[1],
                                thrustcontroldata.fb_tdot_part[1], thrustcontroldata.fb_nolin_part[1]);
        log_input_contributions(_iolc3.g_x, _iolc3.u_fb_coeff, _iolc3.kp, _iolc3.ki, _iolc3.err,
                                _iolc3.err_integral, _iolc3.thrust_desired_dot, _iolc3.f_x,
                                thrustcontroldata.fb_p_part[2], thrustcontroldata.fb_i_part[2],
                                thrustcontroldata.fb_tdot_part[2], thrustcontroldata.fb_nolin_part[2]);
        log_input_contributions(_iolc4.g_x, _iolc4.u_fb_coeff, _iolc4.kp, _iolc4.ki, _iolc4.err,
                                _iolc4.err_integral, _iolc4.thrust_desired_dot, _iolc4.f_x,
                                thrustcontroldata.fb_p_part[3], thrustcontroldata.fb_i_part[3],
                                thrustcontroldata.fb_tdot_part[3], thrustcontroldata.fb_nolin_part[3]);

        // 记录限幅前总输入、历史输入增益和积分重标定结果。
        thrustcontroldata.u_raw[0] = static_cast<float>(_iolc.u_raw);
        thrustcontroldata.u_raw[1] = static_cast<float>(_iolc2.u_raw);
        thrustcontroldata.u_raw[2] = static_cast<float>(_iolc3.u_raw);
        thrustcontroldata.u_raw[3] = static_cast<float>(_iolc4.u_raw);

        thrustcontroldata.err_integral_before_rescale[0] = _iolc.err_integral_before_rescale;
        thrustcontroldata.err_integral_before_rescale[1] = _iolc2.err_integral_before_rescale;
        thrustcontroldata.err_integral_before_rescale[2] = _iolc3.err_integral_before_rescale;
        thrustcontroldata.err_integral_before_rescale[3] = _iolc4.err_integral_before_rescale;
        thrustcontroldata.err_integral_after_rescale[0] = _iolc.err_integral_after_rescale;
        thrustcontroldata.err_integral_after_rescale[1] = _iolc2.err_integral_after_rescale;
        thrustcontroldata.err_integral_after_rescale[2] = _iolc3.err_integral_after_rescale;
        thrustcontroldata.err_integral_after_rescale[3] = _iolc4.err_integral_after_rescale;
        thrustcontroldata.g_x_prev[0] = static_cast<float>(_iolc.g_x_prev);
        thrustcontroldata.g_x_prev[1] = static_cast<float>(_iolc2.g_x_prev);
        thrustcontroldata.g_x_prev[2] = static_cast<float>(_iolc3.g_x_prev);
        thrustcontroldata.g_x_prev[3] = static_cast<float>(_iolc4.g_x_prev);
        thrustcontroldata.g_x_rescale_ratio[0] = _iolc.g_x_rescale_ratio;
        thrustcontroldata.g_x_rescale_ratio[1] = _iolc2.g_x_rescale_ratio;
        thrustcontroldata.g_x_rescale_ratio[2] = _iolc3.g_x_rescale_ratio;
        thrustcontroldata.g_x_rescale_ratio[3] = _iolc4.g_x_rescale_ratio;

        // 记录当前推力控制模式选择参数 TFC_START。
        thrustcontroldata.thrust_start = _param_tfc_start.get();

        // 写入发布时间戳并发布本周期的控制数据。
        thrustcontroldata.timestamp = hrt_absolute_time();
        _thrustcontroldata_pub.publish(thrustcontroldata);

        px4_usleep(1000);
    }

    return 0;
}
