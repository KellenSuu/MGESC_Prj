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

void motor_controller_init(mgesc_motor_typedef *tmgesc);
float controller_loop(mgesc_motor_typedef *tmgesc, float mech_pos, float mech_vel);

void controller_open_mode_set(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode,
    float power_d, float power_q, float velocity, float position
);
void controller_close_mode_set(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode, float setpoint);


#endif /* _CONTROLLER_H */
