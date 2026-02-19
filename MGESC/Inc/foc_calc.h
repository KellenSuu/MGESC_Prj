/**
 * @file mgesc_calc.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __FOC_CALC_H
#define __FOC_CALC_H

#include "main.h"
#include "mgesc_state.h"

#define QPR_CURRENT_COMP 0.2f
#define QPR_CURRENT_COMP_12 (0.5f * QPR_CURRENT_COMP)
#define TEST_LIMIT_VOLTAGE 0.5f

void foc_svm(
	float alpha,
	float beta,
	uint32_t PWMFullDutyCycle,
	uint32_t* tAout,
	uint32_t* tBout,
	uint32_t* tCout,
	uint32_t *svm_sector
);

void foc_current_phase(mgesc_motor_typedef *tmgesc, float angle, float vel);
void foc_current_calc(mgesc_motor_typedef *tmgesc, float curr_d, float curr_q);
void foc_voltage_output(mgesc_motor_typedef *tmgesc, float volt_d, float volt_q);

#endif /* _MGESC_CALC_H */
