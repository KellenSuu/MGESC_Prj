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

typedef enum {
   CAN_BYTE_LEN_0 = FDCAN_DLC_BYTES_0,
   CAN_BYTE_LEN_1 = FDCAN_DLC_BYTES_1,
   CAN_BYTE_LEN_2 = FDCAN_DLC_BYTES_2,
   CAN_BYTE_LEN_3 = FDCAN_DLC_BYTES_3,
   CAN_BYTE_LEN_4 = FDCAN_DLC_BYTES_4,
   CAN_BYTE_LEN_5 = FDCAN_DLC_BYTES_5,
   CAN_BYTE_LEN_6 = FDCAN_DLC_BYTES_6,
   CAN_BYTE_LEN_7 = FDCAN_DLC_BYTES_7,
   CAN_BYTE_LEN_8 = FDCAN_DLC_BYTES_8,
   CAN_BYTE_LEN_12 = FDCAN_DLC_BYTES_12,
   CAN_BYTE_LEN_16 = FDCAN_DLC_BYTES_16,
   CAN_BYTE_LEN_20 = FDCAN_DLC_BYTES_20,
   CAN_BYTE_LEN_24 = FDCAN_DLC_BYTES_24,
   CAN_BYTE_LEN_32 = FDCAN_DLC_BYTES_32,
   CAN_BYTE_LEN_48 = FDCAN_DLC_BYTES_48,
   CAN_BYTE_LEN_64 = FDCAN_DLC_BYTES_64
} CAN_ByteLenType;

// 电调反馈数据结构体
typedef struct {
    uint16_t angle;             // 转子机械角度 (0 ~ 8191)
    int16_t  rpm;               // 转子转速 (RPM)
    int16_t  current;           // 实际转矩电流
    uint8_t  temperature;       // 电机温度 (℃)
    uint8_t  fault_code;        // 故障码
    
    int16_t  target_current;    // 目标控制电流 (-16384 ~ 16384)
} CAN_FeedbackMessage_TypeDef;

extern CAN_FeedbackMessage_TypeDef can_fbmsg;

void bsp_CAN_Init(void);

uint8_t bsp_CAN_SendDataFrame(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, CAN_ByteLenType len);
uint8_t bsp_CAN_ReceiveData(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf);

void MGESC_ParseMasterCommand(uint32_t can_id, uint8_t *rx_data);
void MGESC_SendFeedbackData(FDCAN_HandleTypeDef *hfdcan);

#endif /* __BSP_CAN_H */
