/**
 * @file HwIsr.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "HwIsr.h"
#include "adc.h"
#include "tim.h"
#include "spi.h"
#include "usart.h"

#include "mgesc_task.h"
#include "bsp_timer.h"


uint16_t EncoderCount = 0;
uint16_t Diretion = 0;
uint16_t error_adc_cnt=0;

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    error_adc_cnt++;

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {

    }
    else if (htim->Instance == TIM6)
    {
        BSP_Timer_Handler(1);

        // Diretion = __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3);
        // EncoderCount = __HAL_TIM_GET_COUNTER(&htim3);
        
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {

    }
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        MGESC_IRQ_Handler();
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ABZ_Z_Pin)
    {
        // __HAL_TIM_SetCounter(&htim3, 0); // 清空计数值
    }
}
