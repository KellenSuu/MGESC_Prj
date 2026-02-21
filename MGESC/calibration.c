/**
 * @file calibration.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-21
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "calibration.h"
#include "mgesc_task.h"
#include "foc_calc.h"
#include "user_config.h"
#include "Estimation.h"

/**
 * @brief 电机参数辨识主函数
 * @param tmgesc 电机控制结构体指针
 */
void motor_param_measure(mgesc_motor_typedef *tmgesc)
{
    int ret = 0; // 辨识函数返回值：0-进行中，1-完成，-1-出错

    // 静态变量用于在状态机切换间保持控制指令
    static float vd = 0, vq = 0;
    static float id = 0, iq = 0;
    static float phase_angle = 0;

    switch (tmgesc->calib_state)
    {
    case CALIBRATE_STATE_START:
        // --- 初始化阶段 ---
        vd = 0.0f; vq = 0.0f; id = 0.0f; iq = 0.0f; phase_angle = 0.0f;
        
        // 初始化辨识算法库（输入：辨识电流、母线电压、频率、极对数）
        Estimation_Init(tmgesc->config.calibrate_current,
            tmgesc->foc.vbus_filter,
            15.5f,
            tmgesc->config.motor_pole_pairs
        );
        tmgesc->calib_state = CALIBRATE_STATE_RESISTANCE;
        break;

    case CALIBRATE_STATE_RESISTANCE:
        // --- 定子电阻 (Rs) 辨识 ---
        // 通过注入直流电压并测量反馈电流来计算电阻
        ret = Resistance_Estimation(&vd, tmgesc->foc.id, tmgesc->foc.iq);
        foc_current_phase(tmgesc, 0.0f, 0.0f); // 锁定相位
        foc_voltage_output(tmgesc, vd, 0.0f);  // 输出计算出的 Vd
        if (ret == 1)
        {
            tmgesc->calib_state = CALIBRATE_STATE_INDUCTANCE;
        }
        break;

    case CALIBRATE_STATE_INDUCTANCE:
        // --- 电感 (Ld/Lq) 辨识 ---
        // 通常采用高频注入或电压阶跃法
        ret = Inductance_Estimation(&vd, &vq, tmgesc->foc.id, tmgesc->foc.iq);
        foc_current_phase(tmgesc, 0.0f, 0.0f);
        foc_voltage_output(tmgesc, vd, vq);
        if (ret == 1)
        {
            // 获取初步辨识出的 Rs、Ld、Lq
            float motor_param[5] = {0.0f};
            Get_EstimationParam(&motor_param[0], &motor_param[1], &motor_param[2], &motor_param[3], &motor_param[4]);
            
            // 更新电机电气参数并初步设定电流环带宽，为后续磁链辨识（需电流闭环）做准备
            set_motor_elec_param(&tmgesc->config, motor_param[0], motor_param[1], motor_param[2], 0.0f);
            set_current_loop_bandwidth(&tmgesc->config, 200.0f); 
            tmgesc->calib_state = CALIBRATE_STATE_FLUX_LINKAGE;
        }
        break;

    case CALIBRATE_STATE_FLUX_LINKAGE:
        // --- 磁链 (Flux) 辨识 ---
        // 需驱动电机旋转，利用反电动势与转速的关系计算磁链
        ret = Flux_Linkage_Estimation(&id, &phase_angle, tmgesc->foc.vq, tmgesc->foc.id_filter);
        foc_current_phase(tmgesc, phase_angle, 0.0f); // 给出旋转相位
        foc_current_calc(tmgesc, id, 0.0f);          // 闭环注入电流
        if (ret == 1)
        {
            tmgesc->calib_state = CALIBRATE_STATE_INERTIA;
        }
        break;

    case CALIBRATE_STATE_INERTIA:
        // --- 转动惯量 (J) 辨识 ---
        // 通过加速度与转矩的响应曲线进行计算
        ret = Inertia_Estimation(&id, &phase_angle, tmgesc->foc.v_beta, tmgesc->foc.id);
        foc_current_phase(tmgesc, phase_angle, 0.0f);
        foc_current_calc(tmgesc, id, 0.0f);
        if (ret == 1)
        {
            // --- 辨识总结与参数应用 ---
            float motor_param[5] = {0.0f};
            // 提取所有参数：Rs, Ld, Lq, Flux, J
            Get_EstimationParam(&motor_param[0], &motor_param[1], &motor_param[2], &motor_param[3], &motor_param[4]);
            
            // 将最终辨识结果写入电机配置
            set_motor_elec_param(&tmgesc->config, motor_param[0], motor_param[1], motor_param[2], motor_param[3]);
            set_motor_mech_param(&tmgesc->config, motor_param[4]);

            // 根据辨识出的参数自动计算 PID 增益（电流环与速度环）
            float loop_param[4] = {0.0f};
            Motor_LoopCalculate(&loop_param[0], &loop_param[1], &loop_param[2], &loop_param[3]);
            set_current_loop_bandwidth(&tmgesc->config, loop_param[0]);
            set_velocity_loop_param(&tmgesc->config, loop_param[2], loop_param[3]);
            
            tmgesc->calib_state = CALIBRATE_STATE_DONE;
        }
        break;

    case CALIBRATE_STATE_DONE:
        // 正常结束：复位状态机并停止电机运行
        tmgesc->calib_state = CALIBRATE_STATE_START;
        mgesc_state_set(tmgesc, MGESC_STATE_STOP);
        break;

    case CALIBRATE_STATE_ERROR:
        // 错误处理：复位状态机并触发故障保护
        tmgesc->calib_state = CALIBRATE_STATE_START;
        mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        break;

    default:
        break;
    }

    // 统一异常检查
    if (ret == -1)
    {
        tmgesc->calib_state = CALIBRATE_STATE_ERROR;
    }
}
