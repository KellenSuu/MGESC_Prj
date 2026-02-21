/**
 * @file bsp_can.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-21
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "bsp_can.h"
#include "fdcan.h"

/**
 * @brief CAN滤波器初始化
 * @param hfdcan 
 * @param FilterIndex 
 */
static void bsp_CAN_FilterConfigSingle(FDCAN_HandleTypeDef *hfdcan, uint32_t FilterIndex)
{
	FDCAN_FilterTypeDef fdcan_filter;

	fdcan_filter.IdType = FDCAN_STANDARD_ID;			 // 标准ID
	fdcan_filter.FilterIndex = FilterIndex;				 // 滤波器索引
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;		 // 掩码模式
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 匹配后存入 FIFO0
	fdcan_filter.FilterID1 = 0x000;						 // 期望ID：0
	fdcan_filter.FilterID2 = 0x000;						 // 掩码：0 (代表不检查任何位，接收所有)

	if (HAL_FDCAN_ConfigFilter(hfdcan, &fdcan_filter) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief CAN 使能
 */
void bsp_CAN_Init(void)
{
	bsp_CAN_FilterConfigSingle(&hfdcan1, 0);

	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
		FDCAN_ACCEPT_IN_RX_FIFO0,
        FDCAN_ACCEPT_IN_RX_FIFO0,
        FDCAN_FILTER_REMOTE,
        FDCAN_FILTER_REMOTE
	);

	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

FDCAN_TxHeaderTypeDef FDCAN_TxHeader;

/**
 * @brief  发送数据
 * @param  hfdcan FDCAN句柄
 * @param  id CAN设备ID
 * @param  data 发送的数据
 * @param  len 发送的数据长度
 * @retval  uint8_t
 */
uint8_t bsp_CAN_SendDataFrame(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint8_t len)
{
    // 配置控制端
    FDCAN_TxHeader.IdType = FDCAN_STANDARD_ID;
    FDCAN_TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    if (len > 8) len = 8;
    FDCAN_TxHeader.DataLength = len;
    // 配置仲裁段和数据段
    FDCAN_TxHeader.Identifier = id;

	if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &FDCAN_TxHeader, data) != HAL_OK)
		return 1;

	return 0;
}

FDCAN_RxHeaderTypeDef FDCAN_RxHeader;

/**
 * @brief  接收数据
 * @param  hfdcan FDCAN句柄
 * @param  buf 接收数据缓存
 * @retval  接收的数据长度
 */
uint8_t bsp_CAN_ReceiveData(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
{
	if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN_RxHeader, buf) != HAL_OK)
		return 0;

	return FDCAN_RxHeader.DataLength >> 16;
}

uint8_t CAN1_RxData[8];

/**
 * @brief  HAL库的FDCAN中断回调函数
 * @param  hfdcan FDCAN句柄
 * @param  RxFifo0ITs 中断标志位
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
	{
		if (hfdcan == &hfdcan1)
		{
			HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &FDCAN_RxHeader, CAN1_RxData);
            bsp_CAN_SendDataFrame(&hfdcan1, 0x200, CAN1_RxData, 8);
		}
	}
}
