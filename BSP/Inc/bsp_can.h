/**
 * @file bsp_can.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-21
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef _BSP_CAN_H
#define _BSP_CAN_H

#include "main.h"

void bsp_CAN_Init(void);
uint8_t bsp_CAN_SendDataFrame(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint8_t len);
uint8_t bsp_CAN_ReceiveData(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf);

#endif /* __BSP_CAN_H */
