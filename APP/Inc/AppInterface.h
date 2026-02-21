/**
 * @file AppInterface.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __APP_INTERFACE_H
#define __APP_INTERFACE_H

#include "main.h"
#include "adc.h"
#include "tim.h"
#include "spi.h"
#include "fdcan.h"


#include "fast_math.h"
#include "user_config.h"
#include "controller.h"
#include "encoder.h"
// #include "calibration.h"
#include "mgesc_task.h"
#include "mgesc_state.h"


#include "bsp_can.h"
#include "bsp_led.h"
#include "bsp_key.h"
#include "bsp_timer.h"
#include "bsp_ws2812.h"
#include "lcd.h"
#include "display.h"
#include "vofa.h"

extern uint32_t adc_regular_buffer[];

#define ADC2_RAW_RP_GET()       ((adc_regular_buffer[0] >> 16) & 0xFFFF)
#define ADC2_RAW_VA_GET()       ((adc_regular_buffer[1] >> 16) & 0xFFFF)
#define ADC2_RAW_VC_GET()       ((adc_regular_buffer[2] >> 16) & 0xFFFF)
#define ADC2_RAW_NTC2_GET()     ((adc_regular_buffer[3] >> 16) & 0xFFFF)

#define ADC1_RAW_VREF_GET()     (adc_regular_buffer[0] & 0xFFFF)
#define ADC1_RAW_VB_GET()       (adc_regular_buffer[1] & 0xFFFF)
#define ADC1_RAW_NTC3_GET()     (adc_regular_buffer[2] & 0xFFFF)
#define ADC1_RAW_NTC1_GET()     (adc_regular_buffer[3] & 0xFFFF)


#define READ_KEY1               HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin)
#define READ_KEY2               HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin)
#define READ_KEY3               HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin)
#define READ_KEY4               HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin)

extern struct BSP_KEY key1;
extern struct BSP_KEY key2;
extern struct BSP_KEY key3;
extern struct BSP_KEY key4;
extern struct BSP_LED led1;
extern struct BSP_LED led2;
extern struct BSP_LED led3;

uint8_t Key1_GetLevel(void);
uint8_t Key2_GetLevel(void);
uint8_t Key3_GetLevel(void);
uint8_t Key4_GetLevel(void);
void Led1_SetLevel(bool level);
void Led2_SetLevel(bool level);
void Led3_SetLevel(bool level);

#endif  /* __APP_INTERFACE_H */
