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
#include "fdcan.h"

#include "mgesc_task.h"
#include "bsp_timer.h"
#include "bsp_can.h"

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
        
        MGESC_SendFeedbackData(&hfdcan1);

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




/**
 * @brief  HAL库的FDCAN中断回调函数
 * @param  hfdcan FDCAN句柄
 * @param  RxFifo0ITs 中断标志位
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t CAN1_RxData[8];

        if (hfdcan->Instance == FDCAN1)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, CAN1_RxData) == HAL_OK)
            {
                if (RxHeader.Identifier == 0x200 || RxHeader.Identifier == 0x1FF)
                {
                    MGESC_ParseMasterCommand(RxHeader.Identifier, CAN1_RxData);
                }
            }
        }
    }
}
