/**
 * @file mgesc_task.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "mgesc_task.h"
#include "mgesc_state.h"
#include "fast_math.h"
#include "user_config.h"
#include "encoder.h"
#include "observer.h"
#include "calibration.h"
#include "controller.h"
#include "foc_calc.h"

static int motor_sensor_position_sampling(mgesc_motor_typedef *tmgesc);
static void phase_current_sampling(mgesc_motor_typedef *tmgesc);
static void mgesc_state_running(mgesc_motor_typedef *tmgesc);
static void mgesc_state_fault_now(mgesc_motor_typedef *tmgesc);
static void mgesc_timer_start(void);
static void mgesc_timer_stop(void);
static void mgesc_pwm_enable(void);
static void mgesc_pwm_disable(void);
static void TIM_CCxNChannelCmd(TIM_TypeDef *TIMx, uint32_t Channel, uint32_t ChannelNState);

mgesc_motor_typedef mgesc;

/**
 * @brief Initialization of mgesc and motor
 */
void mgesc_motor_init(void)
{
    mgesc_motor_typedef *tmgesc = &mgesc;

    tmgesc->mgesc_state = MGESC_STATE_OFF;
    tmgesc->state_init_cnt = 0;

    motor_config_init(&tmgesc->config);
    motor_controller_init(tmgesc);

    scvm_observer_init(tmgesc);
    flux_observer_init(tmgesc);
}

/**
 * @brief 初始化校验编码器和电流传感器并获取电流偏置
 * @param tmgesc
 */
static void mgesc_state_init(mgesc_motor_typedef *tmgesc)
{
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    static int adc_sum[4] = {0};
    static uint32_t err_cnt = 0;

    if (motor_sensor_position_sampling(tmgesc) < 0)
    {
        mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
    }

    tmgesc->state_init_cnt++;
    if (tmgesc->state_init_cnt <= 1000)
    {
        if (tmgesc->state_init_cnt == 1000)
        {
            err_cnt = 0;
            adc_sum[0] = 0;
            adc_sum[1] = 0;
            adc_sum[2] = 0;
            adc_sum[3] = 0;
        }
    }
    else if (tmgesc->state_init_cnt <= 2000)
    {
        adc_sum[0] += tfoc->adc_raw[0];
        adc_sum[1] += tfoc->adc_raw[1];
        adc_sum[2] += tfoc->adc_raw[2];
        adc_sum[3] += tfoc->adc_raw[3];
    }
    else if (tmgesc->state_init_cnt <= 3000)
    {
        tmgesc->config.adc_offsets[0] = adc_sum[0] / 1000;
        tmgesc->config.adc_offsets[1] = adc_sum[1] / 1000;
        tmgesc->config.adc_offsets[2] = adc_sum[2] / 1000;
        tmgesc->config.adc_offsets[3] = adc_sum[3] / 1000;

        if ((tfoc->adc_raw[0] > 2200) || (tfoc->adc_raw[0] < 1900) ||
            (tfoc->adc_raw[1] > 2200) || (tfoc->adc_raw[0] < 1900) ||
            (tfoc->adc_raw[2] > 2200) || (tfoc->adc_raw[0] < 1900) ||
            (tfoc->adc_raw[3] > 2200) || (tfoc->adc_raw[0] < 1900))
        {
            mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        }
        else
        {
            mgesc_state_set(tmgesc, MGESC_STATE_START); // 自检完成进入使能状态
            // mgesc_state_set(MGESC_STATE_STOP); // 自检完成进入失能状态,只能由更高一层的状态机来控制,直接给状态无法正常运行
        }
        adc_sum[0] = 0;
        adc_sum[1] = 0;
        adc_sum[2] = 0;
    }

    // 电流采样或驱动桥存在问题，立即进入故障状态
    if ((tfoc->adc_raw[0] > 3000) || (tfoc->adc_raw[0] < 1000) ||
        (tfoc->adc_raw[1] > 3000) || (tfoc->adc_raw[1] < 1000) ||
        (tfoc->adc_raw[2] > 3000) || (tfoc->adc_raw[2] < 1000) ||
        (tfoc->adc_raw[3] > 3000) || (tfoc->adc_raw[3] < 1000))
    {
        err_cnt++;
        if (err_cnt >= 20)
        {
            err_cnt = 0;
            mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        }
    }
}

/**
 * @brief 电机电调任务  (20Khz)
 * @note 这里面放的是该状态下需要循环执行的函数
 */
void MGESC_IRQ_Handler(void)
{
    mgesc_motor_typedef *tmgesc = &mgesc;

    phase_current_sampling(tmgesc);

    switch (tmgesc->mgesc_state)
    {
    case MGESC_STATE_OFF:

        break;

    case MGESC_STATE_INIT:
        mgesc_state_init(tmgesc);
        break;

    case MGESC_STATE_DETECTING:
        motor_param_measure(tmgesc);
        break;

    case MGESC_STATE_START:
        mgesc_state_set(tmgesc, MGESC_STATE_RUNNING);
        break;

    case MGESC_STATE_RUNNING:
        if (motor_sensor_position_sampling(tmgesc) < 0)
        {
            mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        }
        mgesc_state_running(tmgesc);
        break;

    case MGESC_STATE_STOP:

        break;

    case MGESC_STATE_FAULT_NOW:
        mgesc_state_fault_now(tmgesc);
        break;

    case MGESC_STATE_ERROR:

        break;

    default:
        break;
    }

    // Get_Motor_Info();
}

/**
 * @brief Motor state set
 * @param state
 * @return int
 * @note 这里的状态内是单次执行的函数
 */
int mgesc_state_set(mgesc_motor_typedef *tmgesc, mgesc_state_e state)
{
    int ret = 0;

    switch (state)
    {
    case MGESC_STATE_OFF:
        if (tmgesc->mgesc_state == MGESC_STATE_STOP)
        {
            mgesc_timer_start();
        }
        mgesc_pwm_disable();
        tmgesc->mgesc_state = MGESC_STATE_OFF;
        break;

    case MGESC_STATE_INIT:
        if (tmgesc->mgesc_state == MGESC_STATE_OFF)
        {
            mgesc_timer_start();    // adc injected trigger start
            tmgesc->mgesc_state = MGESC_STATE_INIT;
        }
        break;

    case MGESC_STATE_DETECTING:
        if (tmgesc->mgesc_state == MGESC_STATE_OFF)
        {
            mgesc_pwm_enable();
            tmgesc->calib_state = CALIBRATE_STATE_START;
            tmgesc->mgesc_state = MGESC_STATE_DETECTING;
        }
        else if (tmgesc->mgesc_state == MGESC_STATE_STOP)
        {
            mgesc_timer_start();
            mgesc_pwm_enable();
            tmgesc->calib_state = CALIBRATE_STATE_START;
            tmgesc->mgesc_state = MGESC_STATE_DETECTING;
        }
        else
        {
            ret = -1;
        }
        break;

    case MGESC_STATE_START:
        if ((tmgesc->mgesc_state == MGESC_STATE_OFF) || (tmgesc->mgesc_state == MGESC_STATE_INIT))
        {
            mgesc_pwm_enable();
            controller_close_mode_set(tmgesc, tmgesc->config.control_mode, 0.0f);
            tmgesc->mgesc_state = MGESC_STATE_START;
        }
        else if (tmgesc->mgesc_state == MGESC_STATE_STOP)
        {
            mgesc_timer_start();
            mgesc_pwm_enable();
            controller_close_mode_set(tmgesc, tmgesc->config.control_mode, 0.0f);
            tmgesc->mgesc_state = MGESC_STATE_START;
        }
        else
        {
            ret = -1;
        }
        break;

    case MGESC_STATE_RUNNING:
        if (tmgesc->mgesc_state == MGESC_STATE_START)
        {
            tmgesc->mgesc_state = MGESC_STATE_RUNNING;
        }
        else
        {
            ret = -1;
        }
        break;

    case MGESC_STATE_STOP:
        if (tmgesc->mgesc_state < MGESC_STATE_STOP)
        {
            controller_close_mode_set(tmgesc, CONTROL_MODE_IDLE, 0.0f);
            mgesc_pwm_disable();
            mgesc_timer_stop();
            tmgesc->mgesc_state = MGESC_STATE_STOP;
        }
        else
        {
            ret = -1;
        }
        break;

    case MGESC_STATE_FAULT_NOW:
        mgesc_pwm_disable();
        tmgesc->mgesc_state = MGESC_STATE_FAULT_NOW;
        break;

    default:
        break;
    }

    return ret;
}

/**
 * @brief 获取电机状态
 * @return mgesc_state_e
 */
mgesc_state_e mgesc_state_get(void)
{
    return mgesc.mgesc_state;
}

/**
 * @brief 设置电机控制模式
 * @param mode 控制模式
 * @param input 控制量
 */
void mgesc_control_mode_set(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode, float input)
{
    switch (mode)
    {
    case CONTROL_MODE_IDLE:
    case CONTROL_MODE_CURRENT:
    case CONTROL_MODE_TORQUE:
    case CONTROL_MODE_VELOCITY:
    case CONTROL_MODE_VELOCITY_RAMP:
    case CONTROL_MODE_POS:
    case CONTROL_MODE_POS_RAMP:
        controller_close_mode_set(tmgesc, mode, input);
        break;
        
    case CONTROL_MODE_VOLTAGE_OPENLOOP:
    case CONTROL_MODE_CURRENT_OPENLOOP:
        controller_open_mode_set(tmgesc, mode,
            tmgesc->controller.open_loop_power_d,
            tmgesc->controller.open_loop_power_q,
            input,
            tmgesc->controller.open_loop_position   // 电角度
        );
        break;

    default:
        break;
    }
}

/**
 * @brief 设置电机传感器模式
 * @param tmgesc 
 * @param mode 传感器模式
 */
void mgesc_sensor_mode_set(mgesc_motor_typedef *tmgesc, motor_sensor_mode_e mode)
{
    motor_config_typedef *tconfig = &tmgesc->config;

    if (mode != tconfig->sensor_mode) 
    {
       tconfig->sensor_mode = mode;
    }
    else
    {
        return;
    }

    switch (mode)
    {
    case SENSOR_MODE_OPENLOOP:

        break;

    case SENSOR_MODE_SENSORED:

        break;

    case SENSOR_MODE_SENSORLESS:

        break;

    default:
        break;
    }
}


/**
 * @brief 
 * @param tmgesc 
 * @return int 
 */
static void phase_current_sampling(mgesc_motor_typedef *tmgesc)
{
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    tfoc->adc_raw[0] = ADC_RAW_IA_GET();
    tfoc->adc_raw[1] = ADC_RAW_IB_GET();
    tfoc->adc_raw[2] = ADC_RAW_IC_GET();
    tfoc->adc_raw[3] = ADC_RAW_IBUS_GET();
    tfoc->adc_raw[4] = ADC_RAW_VBUS_GET();

    // 将电流方向从电机流出为正改为流入为正并还原为实际值
    tfoc->ia   = (tmgesc->config.adc_offsets[0] - tfoc->adc_raw[0]) * CURRENT_TO_ADC_FACTOR;
    tfoc->ib   = (tmgesc->config.adc_offsets[1] - tfoc->adc_raw[1]) * CURRENT_TO_ADC_FACTOR;
    tfoc->ic   = (tmgesc->config.adc_offsets[2] - tfoc->adc_raw[2]) * CURRENT_TO_ADC_FACTOR;
    tfoc->ibus = (tmgesc->config.adc_offsets[3] - tfoc->adc_raw[3]) * CURRENT_TO_ADC_FACTOR;

    tfoc->vbus = tfoc->adc_raw[4] * VOLTAGE_TO_ADC_FACTOR;
    UTILS_LP_FAST(tfoc->vbus_filter, tfoc->vbus, 0.1f);

    // Clarke transform (获取当前时刻电流值，flux观测器使用)
    tfoc->i_alpha = tfoc->ia; // ONE_BY_THREE * (2.0f * tfoc->ia - tfoc->ib - tfoc->ic);
    tfoc->i_beta = (tfoc->ib - tfoc->ic) * ONE_BY_SQRT3;


    // 简单的电压保护
    static uint16_t volt_over_cnt = 0;
    if ((tfoc->vbus > 28.0f) || (tfoc->vbus < 20.0f))
    {
        volt_over_cnt++;
        if (volt_over_cnt >= 500) // 25ms
        {
            volt_over_cnt = 0;
            mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        }
    }
    else
    {
        if (volt_over_cnt > 0)
            volt_over_cnt--;
    }

    // 简单的电流保护
    static uint16_t current_over_cnt = 0;
    if (ABS(tfoc->i_abs_filter) > 15.5f)
    {
        current_over_cnt++;
        if (current_over_cnt >= 500)
        {
            current_over_cnt = 0;
            mgesc_state_set(tmgesc, MGESC_STATE_FAULT_NOW);
        }
    }
    else
    {
        if (current_over_cnt > 0)
            current_over_cnt--;
    }

    // 简单的电流失控保护
    // static uint16_t current_runaway_cnt = 0;
    // if ((ABS(tfoc->delta_id) > 5.0f) || (ABS(tfoc->delta_iq) > 5.0f))
    // {
    //     current_runaway_cnt++;
    //     if (current_runaway_cnt >= 500)
    //     {
    //         current_runaway_cnt = 0;
    //         mgesc_state_set(MGESC_STATE_FAULT_NOW);
    //     }
    // }
    // else
    // {
    //     if (current_runaway_cnt > 0)
    //         current_runaway_cnt--;
    // }

    // 简单的失速保护
    // static uint16_t speed_runaway_cnt = 0;
    // if ((ABS(tmgesc->controller.delta_vel) > 5.0f) || (ABS(tfoc->iq_filter) > 15.0f))
    // {
    //     speed_runaway_cnt++;
    //     if (speed_runaway_cnt >= 500)
    //     {
    //         speed_runaway_cnt = 0;
    //         speed_runaway_flag = 1;
    //         mgesc_state_set(MGESC_STATE_FAULT_NOW);
    //     }
    // }
    // else
    // {
    //     speed_runaway_cnt = 0;
    // }
}


/**
 * @brief 电机传感器位置采样
 * @param tmgesc
 * @return int
 */
static int motor_sensor_position_sampling(mgesc_motor_typedef *tmgesc)
{
    int res = 0;
    switch (tmgesc->config.sensor_mode)
    {
    case SENSOR_MODE_OPENLOOP:
        // res = sensor_absolute_read(tmgesc);
        // scvm_observer_updata(tmgesc);   // debug
        // flux_observer_updata(tmgesc);
        break;

    case SENSOR_MODE_SENSORED:
        res = sensor_absolute_read(tmgesc);
        break;

    case SENSOR_MODE_SENSORLESS:
        // scvm_observer_updata(tmgesc);    // 都不能用
        // flux_observer_updata(tmgesc);    // 都不能用
        break;

    default:
        break;
    }
    return res;
}


/**
 * @brief MGESC state machine running (20kHz)
 * @param tmgesc 
 */
static void mgesc_state_running(mgesc_motor_typedef *tmgesc)
{
    motor_controller_typedef *tcontroller = &tmgesc->controller;
    motor_encoder_typedef *tencoder = &tmgesc->encoder;
    motor_foc_calc_typedef *tfoc = &tmgesc->foc;

    switch (tmgesc->config.sensor_mode)
    {
    case SENSOR_MODE_OPENLOOP:

        if (tmgesc->config.control_mode >= CONTROL_MODE_CURRENT_OPENLOOP)
        {
            // 角度积分
            tcontroller->open_loop_position += tcontroller->open_loop_velocity * CONTROLLER_PERIOD;
            // 角度限幅
            utils_norm_angle_rad(&tcontroller->open_loop_position);
            tfoc->elec_vel = tcontroller->open_loop_velocity;
            tfoc->elec_pos = tcontroller->open_loop_position;
            // FOC控制
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_current_calc(tmgesc, tcontroller->open_loop_power_d, tcontroller->open_loop_power_q);
        }
        else if (tmgesc->config.control_mode >= CONTROL_MODE_VOLTAGE_OPENLOOP)
        {
            tcontroller->open_loop_position += tcontroller->open_loop_velocity * CONTROLLER_PERIOD;

            utils_norm_angle_rad(&tcontroller->open_loop_position);
            tfoc->elec_vel = tcontroller->open_loop_velocity;
            tfoc->elec_pos = tcontroller->open_loop_position;

            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_voltage_output(tmgesc, tcontroller->open_loop_power_d, tcontroller->open_loop_power_q);
        }
        else
        {
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_voltage_output(tmgesc, 0.0f, 0.0f);
        }
        break;

    case SENSOR_MODE_SENSORED:
    
        if (tmgesc->config.control_mode >= CONTROL_MODE_TORQUE)
        {
            tfoc->mech_vel = tencoder->mech_vel;
            tfoc->mech_pos = tencoder->mech_rad;
            tfoc->elec_vel = tencoder->elec_vel;
            tfoc->elec_pos = tencoder->elec_rad;
            /* FOC loop calc */
            float iq_ref = controller_loop(tmgesc, tfoc->mech_pos, tfoc->mech_vel);
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_current_calc(tmgesc, 0.0f, iq_ref);
        }
        else
        {
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_current_calc(tmgesc, 0.0f, 0.0f);
        }
        break;

    case SENSOR_MODE_SENSORLESS:
// 暂时使用的观测器是scvm
        tfoc->mech_vel = tmgesc->obs_scvm.estimate_mech_vel;
        tfoc->mech_pos = 0.0f;
        tfoc->elec_vel = tmgesc->obs_scvm.estimate_elec_vel;
        tfoc->elec_pos = tmgesc->obs_scvm.theta;
/* FOC loop calc */
        if (tmgesc->config.control_mode == CONTROL_MODE_VELOCITY_RAMP)
        // && (ABS(tcontroller->input_velocity) > 0.1f)
        {
            float iq_ref = controller_loop(tmgesc, tfoc->mech_pos, tfoc->mech_vel);
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_current_calc(tmgesc, 0.0f, iq_ref);
        }
        else
        {
            controller_loop(tmgesc, tfoc->mech_pos, tfoc->mech_vel);
            foc_current_phase(tmgesc, tfoc->elec_pos, tfoc->elec_vel);
            foc_current_calc(tmgesc, 0.0f, 0.0f);
        }
        break;

    default:
        break;
    }
}

/**
 * @brief MGESC state machine fault now
 * @param tmgesc 
 */
static void mgesc_state_fault_now(mgesc_motor_typedef *tmgesc)
{
    mgesc_pwm_disable();
    tmgesc->mgesc_state = MGESC_STATE_ERROR;
    tmgesc->state_init_cnt = 0;
}

/**
 * @brief adc injected channel trigger start
 */
static void mgesc_timer_start(void)
{
    __HAL_TIM_MOE_ENABLE(&htim1);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_4, TIM_CCx_ENABLE);
    HAL_TIM_Base_Start(&htim1);
}

/**
 * @brief adc injected channel trigger stop
 */
static void mgesc_timer_stop(void)
{
    __HAL_TIM_MOE_DISABLE(&htim1);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_4, TIM_CCx_DISABLE);
    HAL_TIM_Base_Stop(&htim1);
}

/**
 * @brief timer pwm output enable
 */
static void mgesc_pwm_enable(void)
{
    TIM1->CCR1 = MGESC_PWM_ARR_HALF;
    TIM1->CCR2 = MGESC_PWM_ARR_HALF;
    TIM1->CCR3 = MGESC_PWM_ARR_HALF;

    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_1, TIM_CCx_ENABLE);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_2, TIM_CCx_ENABLE);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_3, TIM_CCx_ENABLE);

    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_1, TIM_CCxN_ENABLE);
    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_2, TIM_CCxN_ENABLE);
    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_3, TIM_CCxN_ENABLE);
}

/**
 * @brief timer pwm output disable
 */
static void mgesc_pwm_disable(void)
{
    TIM1->CCR1 = MGESC_PWM_ARR_HALF;
    TIM1->CCR2 = MGESC_PWM_ARR_HALF;
    TIM1->CCR3 = MGESC_PWM_ARR_HALF;

    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_1, TIM_CCx_DISABLE);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_2, TIM_CCx_DISABLE);
    TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_3, TIM_CCx_DISABLE);

    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_1, TIM_CCxN_DISABLE);
    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_2, TIM_CCxN_DISABLE);
    TIM_CCxNChannelCmd(TIM1, TIM_CHANNEL_3, TIM_CCxN_DISABLE);
}

/**
 * @brief timer low side pwm output enable (HAL extend)
 * @param TIMx
 * @param Channel
 * @param ChannelNState
 */
static void TIM_CCxNChannelCmd(TIM_TypeDef *TIMx, uint32_t Channel, uint32_t ChannelNState)
{
    uint32_t tmp;

    tmp = TIM_CCER_CC1NE << (Channel & 0xFU); /* 0xFU = 15 bits max shift */

    /* Reset the CCxNE Bit */
    TIMx->CCER &= ~tmp;

    /* Set or reset the CCxNE Bit */
    TIMx->CCER |= (uint32_t)(ChannelNState << (Channel & 0xFU)); /* 0xFU = 15 bits max shift */
}
