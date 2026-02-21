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


FDCAN_TxHeaderTypeDef FDCAN_TxHeader;
CAN_FeedbackMessage_TypeDef can_fbmsg;
uint8_t LOCAL_MGESC_ID = 1; // 默认 ID 为 1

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


/**
 * @brief  发送数据
 * @param  hfdcan FDCAN句柄
 * @param  id CAN设备ID
 * @param  data 发送的数据
 * @param  len 发送的数据长度
 * @retval  uint8_t
 */
uint8_t bsp_CAN_SendDataFrame(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, CAN_ByteLenType len)
{
    FDCAN_TxHeader.IdType = FDCAN_STANDARD_ID;
    FDCAN_TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    FDCAN_TxHeader.DataLength = len;
    FDCAN_TxHeader.Identifier = id;

	if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &FDCAN_TxHeader, data) != HAL_OK)
		return 1;

	return 0;
}

/**
 * @brief  接收数据
 * @param  hfdcan FDCAN句柄
 * @param  buf 接收数据缓存
 * @retval  接收的数据长度
 */
uint8_t bsp_CAN_ReceiveData(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
{
	FDCAN_RxHeaderTypeDef FDCAN_RxHeader;
	if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN_RxHeader, buf) != HAL_OK)
		return 0;

	return FDCAN_RxHeader.DataLength >> 16;
}


/**
 * @brief 解析主控下发的控制电流
 * @param can_id 传入的必须是 0x200 或 0x1FF
 * @param rx_data CAN 接收到的 8 字节数据
 */
void MGESC_ParseMasterCommand(uint32_t can_id, uint8_t *rx_data)
{
    uint8_t offset = 0;

    // 根据当前 LOCAL_MGESC_ID 判断数据在报文中的偏移量
    if (can_id == 0x200)
    {
        // 只有 ID 为 1~4 的电调处理 0x200
        if (LOCAL_MGESC_ID >= 1 && LOCAL_MGESC_ID <= 4)
        {
            offset = (LOCAL_MGESC_ID - 1) * 2;
            can_fbmsg.target_current = (int16_t)(rx_data[offset] << 8 | rx_data[offset + 1]);
        }
    }
    else if (can_id == 0x1FF)
    {
        // 只有 ID 为 5~8 的电调处理 0x1FF
        if (LOCAL_MGESC_ID >= 5 && LOCAL_MGESC_ID <= 8)
        {
            offset = (LOCAL_MGESC_ID - 5) * 2;
            can_fbmsg.target_current = (int16_t)(rx_data[offset] << 8 | rx_data[offset + 1]);
        }
    }
}

/**
 * @brief 将自身状态打包发送至总线
 * @param hfdcan FDCAN 句柄
 */
void MGESC_SendFeedbackData(FDCAN_HandleTypeDef *hfdcan)
{
    uint8_t tx_data[8];

    // 大端模式填充数据域
    tx_data[0] = (uint8_t)(can_fbmsg.angle >> 8);
    tx_data[1] = (uint8_t)(can_fbmsg.angle);

    tx_data[2] = (uint8_t)(can_fbmsg.rpm >> 8);
    tx_data[3] = (uint8_t)(can_fbmsg.rpm);

    tx_data[4] = (uint8_t)(can_fbmsg.current >> 8);
    tx_data[5] = (uint8_t)(can_fbmsg.current);

    tx_data[6] = can_fbmsg.temperature;
    tx_data[7] = can_fbmsg.fault_code; 

    // 根据 ID 计算发送标识符
    uint16_t tx_id = 0x200 + LOCAL_MGESC_ID;

    bsp_CAN_SendDataFrame(hfdcan, tx_id, tx_data, CAN_BYTE_LEN_8);
}

