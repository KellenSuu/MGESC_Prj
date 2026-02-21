/**
 * @file mgesc_task.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __MGESC_TASK_H
#define __MGESC_TASK_H

#include "main.h"
#include "mgesc_state.h"

void mgesc_motor_init(void);

int mgesc_state_set(mgesc_motor_typedef *tmgesc, mgesc_state_e state);
mgesc_state_e mgesc_state_get(void);

void mgesc_sensor_mode_set(mgesc_motor_typedef *tmgesc, motor_sensor_mode_e mode);
void mgesc_control_mode_set(mgesc_motor_typedef *tmgesc, motor_control_mode_e mode, float input);

void MGESC_IRQ_Handler(void);

#endif  /* __MGESC_TASK_H */
