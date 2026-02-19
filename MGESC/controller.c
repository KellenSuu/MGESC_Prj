/**
 * @file controller.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "controller.h"
#include "user_config.h"
#include "fast_math.h"


/**
 * @brief 
 * @param tmgesc 
 */
void motor_controller_init(mgesc_motor_typedef *tmgesc)
{
    motor_controller_typedef *tcontroller = &tmgesc->controller;

    tcontroller->mode_prev = CONTROL_MODE_IDLE;

    tcontroller->input_torque = 0;
    tcontroller->input_velocity = 0;
    tcontroller->input_position = 0;

    tcontroller->open_loop_power_d = 0;
    tcontroller->open_loop_power_q = 0;
    tcontroller->open_loop_velocity = 0;
    tcontroller->open_loop_position = 0;
}


/**
 * @brief 
 * @param tcontroller 
 */
void input_reset(motor_controller_typedef *tcontroller)
{
    tcontroller->input_torque = 0;
    tcontroller->input_velocity = 0;
    tcontroller->input_position = 0;
    tcontroller->input_current = 0;
}


/**
 * @brief Set the controller open mode object
 * @param tmgesc 
 * @param mode 
 * @param power_d 
 * @param power_q 
 * @param velocity 
 * @param position 
 */
void set_controller_open_mode(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode,
    float power_d, float power_q, float velocity, float position)
{
    motor_controller_typedef *tcontroller = &tmgesc->controller;

    if (mode != tcontroller->mode_prev)
    {
        tmgesc->config.control_mode = mode;
        input_reset(&tmgesc->controller);
    }

    switch (mode)
    {
    case CONTROL_MODE_VOLTAGE_OPENLOOP:
        tcontroller->open_loop_power_d = power_d;
        tcontroller->open_loop_power_q = power_q;
        tcontroller->open_loop_velocity = velocity;
        tcontroller->open_loop_position = position;
        break;

    case CONTROL_MODE_CURRENT_OPENLOOP:
        tcontroller->open_loop_power_d = power_d;
        tcontroller->open_loop_power_q = power_q;
        tcontroller->open_loop_velocity = velocity;
        tcontroller->open_loop_position = position;
        break;

    default:
        break;
    }
}


/**
 * @brief Set the controller close mode object
 * @param tmgesc 
 * @param mode 
 * @param setpoint 
 */
void set_controller_close_mode(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode, float setpoint)
{
    motor_controller_typedef *tcontroller = &tmgesc->controller;

    if (mode != tcontroller->mode_prev)
    {
        tmgesc->config.control_mode = mode;
        input_reset(&tmgesc->controller);
        // 切换模式时，重设目标值
        tcontroller->setpoint_current = tmgesc->foc.iq_filter;
        tcontroller->setpoint_velocity = tmgesc->foc.mech_vel;
        tcontroller->setpoint_position = tmgesc->foc.mech_pos;
    }

    switch (mode)
    {
    case CONTROL_MODE_IDLE:
        tcontroller->setpoint_current = 0.0f;
        tcontroller->vel_int = 0.0f;
        input_reset(&tmgesc->controller);
        break;

    case CONTROL_MODE_CURRENT:
        tcontroller->input_current = setpoint;
        break;

    case CONTROL_MODE_TORQUE:
        tcontroller->input_current = setpoint * tmgesc->config.torque_constant;
        break;

    case CONTROL_MODE_VELOCITY:
    case CONTROL_MODE_VELOCITY_RAMP:
        utils_truncate_number(&setpoint, -tmgesc->config.velocity_limit, +tmgesc->config.velocity_limit);
        tcontroller->input_velocity = setpoint;
        break;

    case CONTROL_MODE_POS:
    case CONTROL_MODE_POS_RAMP:
        tcontroller->input_position = setpoint;
        break;

    default:
        break;
    }
}


/**
 * @brief 
 * @param tmgesc 
 * @param mech_pos 
 * @param mech_vel 
 * @return float 
 */
float controller_loop(mgesc_motor_typedef *tmgesc, float mech_pos, float mech_vel)
{
    motor_controller_typedef *tcontroller = &tmgesc->controller;

    switch (tmgesc->config.control_mode)
    {
    case CONTROL_MODE_IDLE:
        tcontroller->input_torque = 0.0f;
        tcontroller->input_velocity = 0.0f;
        tcontroller->input_position = 0.0f;
        tcontroller->input_torque = 0.0f;
        break;

    case CONTROL_MODE_CURRENT:

    case CONTROL_MODE_TORQUE:
    {
        // float max_step_size = ABS(CONTROLLER_PERIOD * tmgesc->config.current_ramp_rate);
        // float full_step = tcontroller->input_current - tcontroller->setpoint_current;
        // float step = CLAMP(full_step, -max_step_size, max_step_size);
        // tcontroller->setpoint_current += step;
    }
    break;

    case CONTROL_MODE_VELOCITY:

    case CONTROL_MODE_VELOCITY_RAMP:  // 转速 斜坡(加速度)控制
    {
        float max_vel_step = ABS(CONTROLLER_PERIOD * tmgesc->config.velocity_ramp_rate);
        float delta_vel = tcontroller->input_velocity - tcontroller->setpoint_velocity;
        float step = CLAMP(delta_vel, -max_vel_step, max_vel_step);
        tcontroller->setpoint_velocity += step;
    }
    break;

    case CONTROL_MODE_POS:

    case CONTROL_MODE_POS_RAMP:   // 转速 斜坡(加速度)控制
    {
        float max_pos_step = ABS(CONTROLLER_PERIOD * tmgesc->config.position_ramp_rate);
        float delta_pos = tcontroller->input_position - mech_pos;
        utils_norm_angle_rad(&delta_pos);
        tcontroller->setpoint_position = CLAMP(delta_pos, -max_pos_step, max_pos_step);
        tcontroller->setpoint_velocity = tcontroller->setpoint_position * tmgesc->config.position_kp;
    }
    break;

    default:
        break;
    }

    float set_vel = tcontroller->setpoint_velocity;
    // Velocity limit
    set_vel = CLAMP(set_vel, -tmgesc->config.velocity_limit, +tmgesc->config.velocity_limit);

    float current_ref = 0.0f;
    if (tmgesc->config.control_mode >= CONTROL_MODE_VELOCITY)
    {
        // PI calc
        tcontroller->delta_vel = (set_vel - mech_vel);
        tcontroller->vel_prop = tcontroller->delta_vel * tmgesc->config.velocity_kp;
        tcontroller->vel_int += (tmgesc->config.velocity_ki * tcontroller->delta_vel * CURRENT_CONTROL_PERIOD);

        // integral limit
        float max_vel_int = tmgesc->config.current_limit - tcontroller->vel_prop;
        float min_vel_int = -tmgesc->config.current_limit - tcontroller->vel_prop;
        if (tcontroller->vel_int > max_vel_int) tcontroller->vel_int = max_vel_int;
        if (tcontroller->vel_int < min_vel_int) tcontroller->vel_int = min_vel_int;
        
        // propration plus integral
        current_ref = tcontroller->vel_prop + tcontroller->vel_int;
    }
    else
    {
        tcontroller->delta_vel = 0.0f;
        tcontroller->vel_prop = 0.0f;
        tcontroller->vel_int = 0.0f;
        current_ref = tcontroller->input_current;
    }

    // current ref limit
    float max_current = tmgesc->config.current_limit;
    if (current_ref > +max_current) current_ref = +max_current;
    if (current_ref < -max_current) current_ref = -max_current;

    // 电流 斜坡(加速度)控制
    float max_curr_step = ABS(CONTROLLER_PERIOD * tmgesc->config.current_ramp_rate);
    float delta_current = current_ref - tcontroller->setpoint_current;
    float step = CLAMP(delta_current, -max_curr_step, max_curr_step);
    tcontroller->setpoint_current += step;

    tcontroller->out_iq_ref = tcontroller->setpoint_current;
    return tcontroller->out_iq_ref;
}
