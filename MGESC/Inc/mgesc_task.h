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
void MGESC_IRQ_Handler(void);
int set_mgesc_state(mgesc_state_e state);
void mgesc_sensor_mode_set(motor_sensor_mode_e mode);
mgesc_state_e mgesc_state_get(void);

#endif  /* __MGESC_TASK_H */
