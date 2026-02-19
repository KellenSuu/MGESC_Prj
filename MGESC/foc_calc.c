/**
 * @file mgesc_calc.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-17
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "foc_calc.h"
#include "user_config.h"
#include "fast_math.h"


/**
 * @brief svm Space vector modulation. Magnitude must not be larger than sqrt(3)/2, or 0.866 to avoid overmodulation.
 *        See https://github.com/vedderb/bldc/pull/372#issuecomment-962499623 for a full description.
 * @param alpha voltage
 * @param beta Park transformed and normalized voltage
 * @param PWMFullDutyCycle is the peak value of the PWM counter.
 * @param tAout PWM duty cycle phase A (0 = off all of the time, PWMFullDutyCycle = on all of the time)
 * @param tBout PWM duty cycle phase B
 * @param tCout PWM duty cycle phase C
 */
void foc_svm(float alpha, float beta, uint32_t PWMFullDutyCycle,
             uint32_t *tAout, uint32_t *tBout, uint32_t *tCout, uint32_t *svm_sector)
{
    uint32_t sector;

    if (beta >= 0.0f)
    {
        if (alpha >= 0.0f)
        {
            // quadrant I
            if (ONE_BY_SQRT3 * beta > alpha)
            {
                sector = 2;
            }
            else
            {
                sector = 1;
            }
        }
        else
        {
            // quadrant II
            if (-ONE_BY_SQRT3 * beta > alpha)
            {
                sector = 3;
            }
            else
            {
                sector = 2;
            }
        }
    }
    else
    {
        if (alpha >= 0.0f)
        {
            // quadrant IV5
            if (-ONE_BY_SQRT3 * beta > alpha)
            {
                sector = 5;
            }
            else
            {
                sector = 6;
            }
        }
        else
        {
            // quadrant III
            if (ONE_BY_SQRT3 * beta > alpha)
            {
                sector = 4;
            }
            else
            {
                sector = 5;
            }
        }
    }

    // PWM timings
    uint32_t tA, tB, tC;

    switch (sector)
    {

    // sector 1-2
    case 1:
    {
        // Vector on-times
        uint32_t t1 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t2 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tA = (MGESC_PWM_ARR + t1 + t2) / 2;
        tB = tA - t1;
        tC = tB - t2;

        break;
    }

    // sector 2-3
    case 2:
    {
        // Vector on-times
        uint32_t t2 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t3 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tB = (MGESC_PWM_ARR + t2 + t3) / 2;
        tA = tB - t3;
        tC = tA - t2;

        break;
    }

    // sector 3-4
    case 3:
    {
        // Vector on-times
        uint32_t t3 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t4 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tB = (MGESC_PWM_ARR + t3 + t4) / 2;
        tC = tB - t3;
        tA = tC - t4;

        break;
    }

    // sector 4-5
    case 4:
    {
        // Vector on-times
        uint32_t t4 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t5 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tC = (MGESC_PWM_ARR + t4 + t5) / 2;
        tB = tC - t5;
        tA = tB - t4;

        break;
    }

    // sector 5-6
    case 5:
    {
        // Vector on-times
        uint32_t t5 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t6 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tC = (MGESC_PWM_ARR + t5 + t6) / 2;
        tA = tC - t5;
        tB = tA - t6;

        break;
    }

    // sector 6-1
    case 6:
    {
        // Vector on-times
        uint32_t t6 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
        uint32_t t1 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;

        // PWM timings
        tA = (MGESC_PWM_ARR + t6 + t1) / 2;
        tC = tA - t1;
        tB = tC - t6;

        break;
    }
    }

    *tAout = tA;
    *tBout = tB;
    *tCout = tC;
    *svm_sector = sector;
}


/**
 * @brief 更新电机相位（电角度）信息
 * @details 该函数用于更新 FOC 算法所需的转子位置信息，并计算正余弦值供坐标变换使用。
 * @param tmgesc 电机结构体指针
 * @param angle 当前电角度（弧度制）
 * @param vel 当前电角速度（rad/s）
 */
void foc_current_phase(mgesc_motor_typedef *tmgesc, float angle, float vel)
{
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    // 更新当前的电角度和角速度
    tfoc->phase = angle;
    tfoc->phase_vel = vel;

    // --- 正余弦计算 ---
    // 之前可能使用的是标准库或用户自定义函数，现在切换到了更高效的快速算法
    // tfoc->phase_sin = user_sin_f32(tfoc->phase);
    // tfoc->phase_cos = user_cos_f32(tfoc->phase);
    
    // 调用快速三角函数查表或近似算法（如 Cordic 或泰勒展开优化版）
    // 一次性获取 sin 和 cos 可以减少计算重复项，提升 FOC 环路频率
    fast_sin_cos(tfoc->phase, &tfoc->phase_sin, &tfoc->phase_cos);
}


/**
 * @brief 电流环计算函数
 * @param tmgesc 电机结构体指针
 * @param curr_d D轴目标电流指令
 * @param curr_q Q轴目标电流指令
 */
void foc_current_calc(mgesc_motor_typedef *tmgesc, float curr_d, float curr_q)
{
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    tfoc->id_ref = curr_d;
    tfoc->iq_ref = curr_q;

    // Clarke transform
    tfoc->i_alpha = tfoc->ia; // ONE_BY_THREE * (2.0f * tfoc->ia - tfoc->ib - tfoc->ic);
    tfoc->i_beta = (tfoc->ib - tfoc->ic) * ONE_BY_SQRT3;

    // Park transform (将静止坐标系的 i_alpha/i_beta 转换到旋转坐标系的 id/iq)
    tfoc->id = tfoc->i_alpha * tfoc->phase_cos + tfoc->i_beta * tfoc->phase_sin;
    tfoc->iq = -tfoc->i_alpha * tfoc->phase_sin + tfoc->i_beta * tfoc->phase_cos;
    tfoc->i_abs = NORM2_f(tfoc->id, tfoc->iq);

    // filter (对反馈电流进行低通滤波，用于逻辑监控或解耦补偿)
    UTILS_LP_FAST(tfoc->id_filter, tfoc->id, 0.25f);
    UTILS_LP_FAST(tfoc->iq_filter, tfoc->iq, 0.25f);
    UTILS_LP_FAST(tfoc->i_abs_filter, tfoc->i_abs, 0.25f);

    // Calculate current PI loop
    tfoc->delta_id = (tfoc->id_ref - tfoc->id);
    tfoc->delta_iq = (tfoc->iq_ref - tfoc->iq);
    // Proportion
    tfoc->vd_prop = tfoc->delta_id * tmgesc->config.id_kp;
    tfoc->vq_prop = tfoc->delta_iq * tmgesc->config.iq_kp;
    // Integral
    tfoc->vd_int += tfoc->delta_id * tmgesc->config.id_ki * MGESC_PWM_PERIOD;
    tfoc->vq_int += tfoc->delta_iq * tmgesc->config.iq_ki * MGESC_PWM_PERIOD;

    // Voltage limit 电压限幅与抗饱和 
    // 最大允许输出电压模值，ONE_BY_SQRT3 对应母线利用率优化
    float max_v_mag = tmgesc->config.max_duty_cycle * ONE_BY_SQRT3 * tfoc->vbus_filter;

    // 动态计算积分器的上下限，防止积分过饱和导致的控制失真
    float max_d_integral = max_v_mag - tfoc->vd_prop;
    float min_d_integral = -max_v_mag - tfoc->vd_prop;
    float max_q_integral = max_v_mag - tfoc->vq_prop;
    float min_q_integral = -max_v_mag - tfoc->vq_prop;

    if (tfoc->vd_int > max_d_integral) tfoc->vd_int = max_d_integral;
    else if (tfoc->vd_int < min_d_integral) tfoc->vd_int = min_d_integral;

    if (tfoc->vq_int > max_q_integral) tfoc->vq_int = max_q_integral;
    else if (tfoc->vq_int < min_q_integral) tfoc->vq_int = min_q_integral;

    // 计算 PI 控制器的总输出电压
    tfoc->vd = tfoc->vd_prop + tfoc->vd_int;
    tfoc->vq = tfoc->vq_prop + tfoc->vq_int;

    // d-q axis decoupling DQ轴解耦与前馈补偿
    // float dec_vd = 0.0;
    // float dec_vq = 0.0;
    // float dec_bemf = 0.0;
    // dec_vd = tfoc->phase_vel * tmgesc->config.motor_lq * tfoc->iq_filter;
    // dec_vq = tfoc->phase_vel * tmgesc->config.motor_ld * tfoc->id_filter;
    // dec_bemf = tfoc->phase_vel * tmgesc->config.motor_flux_linkage;

    // tfoc->vd = tfoc->vd - (dec_vd * 0.6f);
    // tfoc->vq = tfoc->vq + ((dec_vq + dec_bemf) * 0.6f);

    // 矢量模值限幅：确保 Vd^2 + Vq^2 不超过母线电压限制
    utils_saturate_vector_2d((float *)&tfoc->vd, (float *)&tfoc->vq, max_v_mag);

    // 测试使用，限制最大输出电压
    // if (tfoc->vd > TEST_LIMIT_VOLTAGE)
    // {
    //     tfoc->vd = TEST_LIMIT_VOLTAGE;
    // }
    // else if (tfoc->vd < (-TEST_LIMIT_VOLTAGE))
    // {
    //     tfoc->vd = (-TEST_LIMIT_VOLTAGE);
    // }
    // if (tfoc->vq > TEST_LIMIT_VOLTAGE)
    // {
    //     tfoc->vq = TEST_LIMIT_VOLTAGE;
    // }
    // else if (tfoc->vq < (-TEST_LIMIT_VOLTAGE))
    // {
    //     tfoc->vq = (-TEST_LIMIT_VOLTAGE);
    // }

    // Inverse Park transform:
    // transforms the (normalized) voltages from the rotor reference frame to the stator frame
    // 逆帕克变换：将（归一化的）电压从转子参考系变换到定子参考系
    tfoc->v_alpha = tfoc->phase_cos * tfoc->vd - tfoc->phase_sin * tfoc->vq;
    tfoc->v_beta = tfoc->phase_cos * tfoc->vq + tfoc->phase_sin * tfoc->vd;

    // --- SVPWM 与 零序调制 (ZSM) ---
    // Calculate the duty cycles for all the phases. This also injects a zero modulation signal to
    // be able to fully utilize the bus voltage. See https://microchipdeveloper.com/mct5001:start
    // 计算 PWM 归一化系数，并调用 SVM 函数计算各相占空比
    // 该步骤包含零序信号注入，以充分利用母线电压（马鞍波）
    const float pwm_normalize = (1.5f * MGESC_PWM_ARR) / tfoc->vbus_filter;
    foc_svm(tfoc->v_alpha,
            tfoc->v_beta,
            pwm_normalize,
            &tfoc->dtc_a,
            &tfoc->dtc_b,
            &tfoc->dtc_c,
            &tfoc->svm_sector
    );
 
    // --- 硬件 PWM 输出 ---
    // 写入定时器比较寄存器，并根据设置的旋转方向交换 B/C 相
    TIM1->CCR1 = tfoc->dtc_a;
    if (tmgesc->config.motor_spin_dir == DIR_FORWARD)
    {
        TIM1->CCR2 = tfoc->dtc_b;
        TIM1->CCR3 = tfoc->dtc_c;
    }
    else
    {
        TIM1->CCR2 = tfoc->dtc_c;
        TIM1->CCR3 = tfoc->dtc_b;
    }
}


/**
 * @brief 电压开环输出函数
 * @note 该函数不经过电流 PI 控制器，直接输出指定的 D/Q 轴电压。
 * 常用于电机参数辨识（测电阻、电感）或强制对齐阶段。
 * @param tmgesc 电机结构体指针
 * @param volt_d 期望输出的 D 轴电压
 * @param volt_q 期望输出的 Q 轴电压
 */
void foc_voltage_output(mgesc_motor_typedef *tmgesc, float volt_d, float volt_q)
{
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    // Park transform
    // 即使是电压开环，通常也会计算当前电流的 id/iq 用于监控或观测器更新
    tfoc->id = tfoc->i_alpha * tfoc->phase_cos + tfoc->i_beta * tfoc->phase_sin;
    tfoc->iq = -tfoc->i_alpha * tfoc->phase_sin + tfoc->i_beta * tfoc->phase_cos;
    tfoc->i_abs = NORM2_f(tfoc->id, tfoc->iq);

    // 直接赋值目标电压到 FOC 寄存器
    tfoc->vd = volt_d;
    tfoc->vq = volt_q;

    // debug use: limit voltage
    // utils_truncate_number(&m_vd, -TEST_LIMIT_VOLTAGE, TEST_LIMIT_VOLTAGE);
    // utils_truncate_number(&m_vq, -TEST_LIMIT_VOLTAGE, TEST_LIMIT_VOLTAGE);

    // Inverse Park transform: 
    // transforms the (normalized) voltages from the rotor reference frame to the stator frame
    // 将旋转坐标系的电压矢量旋转回静止坐标系 alpha-beta
    tfoc->v_alpha = tfoc->phase_cos * tfoc->vd - tfoc->phase_sin * tfoc->vq;
    tfoc->v_beta = tfoc->phase_cos * tfoc->vq + tfoc->phase_sin * tfoc->vd;

    // --- SVPWM 与 零序调制 (ZSM) ---
    // Calculate the duty cycles for all the phases. This also injects a zero modulation signal to
    // be able to fully utilize the bus voltage. See https://microchipdeveloper.com/mct5001:start
    // 计算 PWM 归一化系数，并调用 SVM 函数计算各相占空比
    // 该步骤包含零序信号注入，以充分利用母线电压（马鞍波）
    const float pwm_normalize = (1.5f * MGESC_PWM_ARR) / tfoc->vbus_filter;
    foc_svm(tfoc->v_alpha,
            tfoc->v_beta,
            pwm_normalize,
            &tfoc->dtc_a,
            &tfoc->dtc_b,
            &tfoc->dtc_c,
            &tfoc->svm_sector
    );

    // --- 硬件 PWM 映射 ---
    // 更新定时器比较寄存器，处理电机旋转方向逻辑
    TIM1->CCR1 = tfoc->dtc_a;
    if (tmgesc->config.motor_spin_dir == DIR_FORWARD)
    {
        TIM1->CCR2 = tfoc->dtc_b;
        TIM1->CCR3 = tfoc->dtc_c;
    }
    else
    {
        TIM1->CCR2 = tfoc->dtc_c;
        TIM1->CCR3 = tfoc->dtc_b;
    }
}

