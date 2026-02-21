/**
 * @file observer.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "observer.h"
#include "mgesc_state.h"
#include "user_config.h"
#include "fast_math.h"

#define FLUX_OBSERVER_V1    1 // 电压型磁链观测器
#define FLUX_OBSERVER_V2    0 // 电压电流混合模型磁链观测器


/*** observer function *********************************************/

/**
 * @brief 静态补偿电压模型观测器 参数初始化
 * @param tmgesc 
 */
void scvm_observer_init(mgesc_motor_typedef *tmgesc)
{
    motor_scvm_observer_typedef *tscvm = &tmgesc->obs_scvm;

    tscvm->lambda  = 2.0f;
    tscvm->alpha_a = 1000.0f;
    tscvm->alpha_b = 1.0f;

    tscvm->theta = 0.0f;
    tscvm->omega = 0.0f;
}

/**
 * @brief 静态补偿电压模型 (Static Compensation Voltage Model) 观测器
 * @note  原理：基于电机电压方程推算反电动势(EMF)，通过一阶锁相结构将误差收敛至角速度 omega
 * 优点：无需复杂的参数辨识，零速启动平稳 (适合用来启动电机)
 * 缺点：动态响应受限于滤波带宽
 */
void scvm_observer_updata(mgesc_motor_typedef *tmgesc)
{

    motor_scvm_observer_typedef *tscvm = &tmgesc->obs_scvm;
    motor_config_typedef *tconfig = &tmgesc->config;

    const float dt = CURRENT_CONTROL_PERIOD;
    float Rs = tconfig->motor_rs;
    float Lq = tconfig->motor_lq;
    float Vd = tmgesc->foc.vd;
    float Vq = tmgesc->foc.vq;
    float Iq = tmgesc->foc.iq_ref;
    float omega = tscvm->omega;
    float lambda = tscvm->lambda;

    // 确定磁链补偿方向：根据当前速度符号决定 lambda 的极性
    float lambda_s = lambda * SIGN(omega);

    // 动态带宽计算：alpha_lpf 随转速增加线性增强，以平衡低速抗噪与高速跟踪实时性
    // 公式：α = α_a + α_b * 2 * λ * |ω|
    tscvm->alpha_lpf = tscvm->alpha_a + tscvm->alpha_b * 2.0f * lambda * ABS(omega);

    // 计算 D 轴等效电压项：包含 Vd 和 Lq 产生的耦合压降补偿
    tscvm->emf_d = Vd + omega * Lq * Iq;
    // 计算 Q 轴等效电压项：包含 Vq 和定子电阻 Rs 产生的压降补偿
    tscvm->emf_q = Vq - Rs * Iq;

    // 角度积分：根据上一时刻估算的速度进行位置累加
    tscvm->theta += dt * omega;
    
    // 观测器核心纠错逻辑：
    // 基于反电动势误差项 (Eq - λ*Ed) 与磁链的比值来修正估算的电角速度 omega
    // 该步实现了从“电压模型”到“速度估算”的闭环反馈
    tscvm->omega += dt * tscvm->alpha_lpf *
            (((tscvm->emf_q - lambda_s * tscvm->emf_d) * (tconfig->motor_flux_linkage_inv)) - omega);

    // 角度归一化：将弧度限制在 [-π, π] 区间
    utils_norm_angle_rad(&tscvm->theta);

    // 对估算的电角速度进行一阶低通滤波, 平滑速度波动
    UTILS_LP_FAST(tscvm->estimate_elec_vel, omega, 0.3f);

    // 计算机械速度：电角速度除以电机极对数
    tscvm->estimate_mech_vel = tscvm->estimate_elec_vel * tconfig->motor_pole_pairs_inv;


}


/**
 * @brief 磁链观测器参数初始化
 * 逻辑：设定磁链边界及比例积分增益，基于 1000rad/s 的带宽配置 PLL 追踪性能
 */
void flux_observer_init(mgesc_motor_typedef *tmgesc)
{
    motor_flux_observer_typedef *tflux = &tmgesc->obs_flux;

    // 设定磁链观测的合理范围，通常为额定磁链的 0.5 到 2.0 倍，防止积分器进入极端错误状态
    tflux->flux_max = tmgesc->config.motor_flux_linkage * 2.0f;
    tflux->flux_min = tmgesc->config.motor_flux_linkage * 0.5f;

    tflux->Ualpha_integral = 0.0f;
    tflux->Ubeta_integral = 0.0f;

    // 观测器反馈增益：用于将电流模型的磁链强制“拉向”电压模型
    tflux->flux_kp = 1000.0f;
    tflux->flux_ki = 100000.0f;

    // PLL 带宽配置：1000rad/s 决定了转速估算的动态响应速度
    // 根据二阶系统标准型配置：Kp = 2 * zeta * wn, Ki = wn^2 (此处 zeta=1)
    float bandwidth = DEFAULT_PLL_BANDWIDTH;
    float zeta = 1.0f;
    tflux->pll_kp = 2.0f * zeta * bandwidth;
    tflux->pll_ki = SQ(bandwidth);
}

/**
 * @brief 有效磁链观测器
 * 原理：通过电压积分（电压模型）与电流推算（电流模型）的闭环反馈，实时估算电机转子位置
 */
void flux_observer_updata(mgesc_motor_typedef *tmgesc)
{
    motor_flux_observer_typedef *tflux = &tmgesc->obs_flux;
    motor_config_typedef *tconfig = &tmgesc->config;

    const float dt = CURRENT_CONTROL_PERIOD;
    float Rs = tconfig->motor_rs;
    float Ld = tconfig->motor_ld;
    float Lq = tconfig->motor_lq;
    float flux = tconfig->motor_flux_linkage;
    float flux_max = tflux->flux_max;

    UTILS_LP_FAST(tflux->Ialpha_filter, tmgesc->foc.i_alpha, 0.3f);
    UTILS_LP_FAST(tflux->Ibeta_filter, tmgesc->foc.i_beta, 0.3f);

    float Ialpha_filter = tflux->Ialpha_filter;
    float Ibeta_filter = tflux->Ibeta_filter;

#if FLUX_OBSERVER_V1 // 电压开环模型，效果一般，速度稍高会发散

    float Valpha = tmgesc->foc.v_alpha;     // 使用上一周期 foc的计算值
    float Vbeta = tmgesc->foc.v_beta;
    float PhiVoltA_int = tflux->PhiVoltA_integral;
    float PhiVoltB_int = tflux->PhiVoltB_integral;

    PhiVoltA_int += (Valpha - Rs * Ialpha_filter) * dt;
    PhiVoltB_int += (Vbeta  - Rs * Ibeta_filter) * dt;

    // 磁链模长修正（可选, 用于抑制纯积分器的直流漂移）
    // 利用你原来的 PhiErr 逻辑, 但修正量也要乘 dt, 否则修正速度太快会震荡
    float Lambda_norm = (PhiVoltA_int * PhiVoltA_int + PhiVoltB_int * PhiVoltB_int);
    float PhiErr = (flux * flux) - Lambda_norm; // 这里的 flux 是额定磁链
    PhiVoltA_int += PhiErr * 0.01f * dt; 
    PhiVoltB_int += PhiErr * 0.01f * dt;

    // 矢量限幅（防止积分器发散）
    utils_saturate_vector_2d(&PhiVoltA_int, &PhiVoltB_int, flux_max);

    // 提取有效磁链（在积分器外部减去 L*I）
    float PhiActiveA = PhiVoltA_int - Ld * Ialpha_filter;
    float PhiActiveB = PhiVoltB_int - Ld * Ibeta_filter;

    // 计算角度
    tflux->theta = fast_atan2(PhiActiveB, PhiActiveA);

    tflux->PhiVoltA_integral = PhiVoltA_int;
    tflux->PhiVoltB_integral = PhiVoltB_int;
    
#elif FLUX_OBSERVER_V2

    float PhiCurrD, PhiCurrQ; // d-q电流φ
    float PhiCurrA, PhiCurrB; // α-β电流φ
    float PhiErrA, PhiErrB;   // α-β误差φ

    tflux->PhiVoltA += (tmgesc->foc.v_alpha - Rs * Ialpha_filter + tflux->Err_alpha) * dt;
    tflux->PhiVoltB += (tmgesc->foc.v_beta - Rs * Ibeta_filter + tflux->Err_beta) * dt;

    tflux->PhiActiveA = tflux->PhiVoltA - Lq * Ialpha_filter;
    tflux->PhiActiveB = tflux->PhiVoltB - Lq * Ibeta_filter;
    if (tflux->PhiActiveA > flux_max)
    {
        tflux->PhiActiveA = flux_max;
    }
    else if (tflux->PhiActiveA < -flux_max)
    {
        tflux->PhiActiveA = -flux_max;
    }
    if (tflux->PhiActiveB > flux_max)
    {
        tflux->PhiActiveB = flux_max;
    }
    else if (tflux->PhiActiveB < -flux_max)
    {
        tflux->PhiActiveB = -flux_max;
    }
    tflux->theta = fast_atan2(tflux->PhiActiveB, tflux->PhiActiveA);

    float sine, cosine;
    fast_sin_cos(tflux->theta, &sine, &cosine);

    float curr_d, curr_q;
    curr_d = Ialpha_filter * cosine + Ibeta_filter * sine;
    curr_q = -Ialpha_filter * sine + Ibeta_filter * cosine;

    PhiCurrD = Ld * curr_d + flux;
    PhiCurrQ = Lq * curr_q;

    PhiCurrA = PhiCurrD * cosine - PhiCurrQ * sine;
    PhiCurrB = PhiCurrD * sine + PhiCurrQ * cosine;

    PhiErrA = PhiCurrA - tflux->PhiVoltA;
    PhiErrB = PhiCurrB - tflux->PhiVoltB;

    tflux->Ualpha_integral += PhiErrA * tflux->flux_ki * dt;
    tflux->Ubeta_integral += PhiErrB * tflux->flux_ki * dt;

    tflux->Err_alpha = tflux->Ualpha_integral + PhiErrA * tflux->flux_kp;
    tflux->Err_beta = tflux->Ubeta_integral + PhiErrB * tflux->flux_kp;

#endif

    /* PLL */
    // 角度偏差计算
    float pll_err = tflux->theta - tflux->pll_theta;

    // 角度过零处理
    if (pll_err < -M_PI) pll_err += M_2PI;
    else if (pll_err >= M_PI) pll_err -= M_2PI;

    // 状态更新
    // pll_int 本质上是电角速度 (Omega)
    tflux->pll_theta += (pll_err * tflux->pll_kp + tflux->pll_int) * dt;

    // 角度归一化
    if (tflux->pll_theta < -M_PI) 
    {
        tflux->pll_theta += M_2PI;
    }
    else if (tflux->pll_theta >= M_PI) 
    {
        tflux->pll_theta -= M_2PI;
    }

    // 速度积分与输出
    tflux->pll_int += pll_err * tflux->pll_ki * dt;

    // 缓存最终结果到结构体
    tflux->estimate_elec_vel = tflux->pll_int;
    tflux->estimate_mech_vel = tflux->estimate_elec_vel * tconfig->motor_pole_pairs_inv;
}


/*** observer private function *************************************/


/*** observer set mode function ************************************/

/**
 * @brief 观测器无感类型设置
 * @param tmgesc 
 * @param mode 
 */
void observer_sensorless_type_set(mgesc_motor_typedef *tmgesc, motor_sensorless_type_e type)
{
    motor_config_typedef *tconfig = &tmgesc->config;

    if (type != tconfig->sensorless_type) 
    {
       tconfig->sensorless_type = type;
    }
    else
    {
        return;
    }

    switch (type)
    {
    case SENSORLESS_TYPE_SCVM:

        break;

    case SENSORLESS_TYPE_FLUX:

        break;

    default:
        break;
    }
}
