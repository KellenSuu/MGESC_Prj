/**
 * @file controller.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef _CONTROLLER_H
#define _CONTROLLER_H

#include "main.h"
#include "mgesc_state.h"

void motor_controller_init(mgesc_motor_typedef *tmotor);

void set_controller_open_mode(mgesc_motor_typedef *tmotor, motor_control_mode_e mode,
    float power_d, float power_q, float velocity, float position
);

void set_controller_close_mode(mgesc_motor_typedef *tmotor, motor_control_mode_e mode, float setpoint);

float controller_loop(mgesc_motor_typedef *tmotor, float mech_pos, float mech_vel);


#endif /* _CONTROLLER_H */
