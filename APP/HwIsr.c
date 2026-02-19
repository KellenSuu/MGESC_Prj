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
#include "user_config.h"

#define ADC_BUFFER_SIZE 4   // (ADC1 channel number + ADC2 channel number) / 2
uint32_t adc_regular_buffer[ADC_BUFFER_SIZE] = {0.0f};

void mgesc_peripheral_start(void)
{
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_Delay(10);
    HAL_ADCEx_InjectedStart_IT(&hadc2);
    HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_Delay(10);
    HAL_ADCEx_MultiModeStart_DMA(&hadc1, (uint32_t *)adc_regular_buffer, ADC_BUFFER_SIZE);
    HAL_Delay(10);

    HAL_TIM_Base_Start_IT(&htim6);  // ADC regular trigger conversion source  4kHz

    HAL_TIM_Base_Start(&htim4); // LCD_BLK  1kHz
    TIM_CCxChannelCmd(TIM4, TIM_CHANNEL_2, TIM_CCx_ENABLE);
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_2, 500);

    // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // 开启编码器模式
    // HAL_TIM_Base_Start_IT(&htim3);                  // 开启编码器的中断

    
    
    __HAL_SPI_ENABLE(&hspi3);   // LCD
    __HAL_SPI_ENABLE(&hspi1);   // ENCODER
}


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
        // Diretion = __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3);
        // EncoderCount = __HAL_TIM_GET_COUNTER(&htim3);
        // BSP_Timer_Handler(1);
    }
}

float adc_raw_temp[5];
extern uint16_t adc_regular_raw_temp[8];

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {

        
        // Get_PotentiometerValue(tempValue);
    }
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_raw_temp[0] = ADC_RAW_IA_GET();
        adc_raw_temp[1] = ADC_RAW_IB_GET();
        adc_raw_temp[2] = ADC_RAW_IC_GET();
        adc_raw_temp[3] = ADC_RAW_IBUS_GET();
        adc_raw_temp[4] = ADC_RAW_VBUS_GET();

        MGESC_IRQ_Handler();
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // if (GPIO_Pin == ABZ_Z_Pin)
    // {
    //     __HAL_TIM_SetCounter(&htim3, 0); // 清空计数值
    // }
}
