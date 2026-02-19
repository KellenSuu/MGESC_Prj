/**
 * @file HwIsr.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __HW_ISR_H
#define __HW_ISR_H

#include "main.h"

extern uint32_t adc_regular_buffer[];

#define ADC2_RAW_RP_GET()       ((adc_regular_buffer[0] >> 16) & 0xFFFF)
#define ADC2_RAW_VA_GET()       ((adc_regular_buffer[1] >> 16) & 0xFFFF)
#define ADC2_RAW_VC_GET()       ((adc_regular_buffer[2] >> 16) & 0xFFFF)
#define ADC2_RAW_NTC2_GET()     ((adc_regular_buffer[3] >> 16) & 0xFFFF)

#define ADC1_RAW_VREF_GET()     (adc_regular_buffer[0] & 0xFFFF)
#define ADC1_RAW_VB_GET()       (adc_regular_buffer[1] & 0xFFFF)
#define ADC1_RAW_NTC3_GET()     (adc_regular_buffer[2] & 0xFFFF)
#define ADC1_RAW_NTC1_GET()     (adc_regular_buffer[3] & 0xFFFF)

void mgesc_peripheral_start(void);

#endif /* __HW_ISR_H */

