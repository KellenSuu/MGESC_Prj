/**
 * @file AppInterface.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "AppInterface.h"

/* UART, CAN, Command, Map */





/* APP interface port ------------------------------------------ */

struct BSP_KEY key1;
struct BSP_KEY key2;
struct BSP_KEY key3;
struct BSP_KEY key4;
struct BSP_LED led1;
struct BSP_LED led2;
struct BSP_LED led3;

uint8_t Key1_GetLevel(void)
{
    return READ_KEY1;
}
uint8_t Key2_GetLevel(void)
{
    return READ_KEY2;
}
uint8_t Key3_GetLevel(void)
{
    return READ_KEY3;
}
uint8_t Key4_GetLevel(void)
{
    return READ_KEY4;
}

void Led1_SetLevel(bool level)
{
    if (level)
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    }
}

void Led2_SetLevel(bool level)
{
    if (level)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }
}
void Led3_SetLevel(bool level)
{
    if (level)
    {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    }
}
