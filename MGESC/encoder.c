/**
 * @file encoder.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-17
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "encoder.h"
#include "user_config.h"
#include "fast_math.h"


uint16_t read_err_cnt = 0;
static uint16_t reg_addr_03 = 0x8300; // MT6816 角度寄存器高 8 位地址 (Read 0x03)
static uint16_t reg_addr_04 = 0x8400; // MT6816 角度寄存器低 8 位地址 (Read 0x04)
static uint16_t reg_addr_05 = 0x8500;


/**
 * @brief   spi delay
 * 极短延时，确保 SPI 信号电平稳定
 */
static void spi_bb_delay(void)
{
	__NOP();
	__NOP();
	__NOP();
	__NOP();
	__NOP();
	__NOP();
}

/**
 * @brief check parity
 * 奇偶校验计算：利用位移和异或快速计算 16 位数据的奇偶位
 */
static uint8_t spi_check_parity(uint16_t v)
{
	v ^= v >> 8;
	v ^= v >> 4;
	v ^= v >> 2;
	v ^= v >> 1;
	return v & 1;
}


/**
 * @brief 轮询方式执行一次 SPI 16位数据交换
 * @param pspi SPI 硬件外设指针
 * @param frame 发送的帧数据
 * @param data 接收的数据指针
 */
static int spi_polled_exchange(SPI_TypeDef *pspi, uint16_t frame, uint16_t *data)
{
	/*
	 * Data register must be accessed with the appropriate data size.
	 * Byte size access (uint8_t *) for transactions that are <= 8-bit.
	 * Halfword size access (uint16_t) for transactions that are <= 8-bit.
	 */
	static const uint16_t timeout_cnt_max = 25;
	uint16_t spi_err_cnt = 0;
	uint32_t rece_data = 0;

	// 根据数据位宽 (DS) 配置选择发送方式
	if ((pspi->CR2 & SPI_CR2_DS) != RESET)
	{
		pspi->DR = (uint16_t)frame; // 写入发送寄存器
        // 轮询等待接收完成标志 RXNE
		while ((pspi->SR & SPI_SR_RXNE) == 0)
		{
			spi_err_cnt++;
			if (spi_err_cnt >= timeout_cnt_max)
			{
				return -1;	// 硬件超时
			}
		}
		rece_data = pspi->DR;	// 读取接收数据
		*data = (uint16_t)rece_data;
		return 0;
	}
	else
	{
		pspi->DR = frame;
		while ((pspi->SR & SPI_SR_RXNE) == 0)
		{
			spi_err_cnt++;
			if (spi_err_cnt >= timeout_cnt_max)
			{
				return -1;
			}
		}
		rece_data = pspi->DR;
		*data = (uint16_t)rece_data;
		return 0;
	}
}

uint16_t read_data;
uint16_t reg_data_03;
uint16_t reg_data_04;
uint16_t reg_data_05;

/**
 * @brief 读取 MT6816 编码器原始数据
 * @param raw 输出参数，存储 14 位原始角度值
 * @return 0:成功; -1:超时; -2:校验错误; -3:磁场异常标志
 */
int mt6816_read(int *raw)
{
	int ret = 0;
	read_data = 0;

	// 读取寄存器 0x03
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	SPI1->DR = reg_addr_03;
	while (!(SPI1->SR & SPI_SR_RXNE));
	reg_data_03 = SPI1->DR;
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

	if (ret < 0)
		goto TIMEOUT;

	spi_bb_delay(); // 等待芯片准备好下一帧数据

	// 读寄存器 0x04
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	SPI1->DR = reg_addr_04;
	while (!(SPI1->SR & SPI_SR_RXNE));
	reg_data_04 = SPI1->DR;
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

	if (ret < 0)
		goto TIMEOUT;

	spi_bb_delay();

	// 读寄存器 0x05
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	SPI1->DR = reg_addr_05;
	while (!(SPI1->SR & SPI_SR_RXNE));
	reg_data_05 = SPI1->DR;
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

	if (ret < 0)
		goto TIMEOUT;

    read_data = ((reg_data_03 & 0x00FF) << 8) | (reg_data_04 & 0x00FF);

    if (reg_data_04 & 0x02)
        ret = -3;

    // 奇偶校验
    if (spi_check_parity(read_data) == 1)
        ret = -2;

    if (ret == 0)
        *raw = read_data;

	return ret;
TIMEOUT:
	return ret;
}

/**
 * @brief 传感器绝对位置读取与运动学处理
 * @param tmgesc 电机结构体指针
 * @return int 状态
 */
int sensor_absolute_read(mgesc_motor_typedef *tmgesc)
{
	motor_encoder_typedef *tencoder = &tmgesc->encoder;

	int ret = 0;
	// 获取物理原始值
	ret = mt6816_read(&tencoder->raw);

	if (ret < 0)
	{
		// 容错处理：若读取失败，错误计数增加
		read_err_cnt++;
		if (read_err_cnt > 300)
		{
			// 持续报错则停止反馈
			// err
			return ret;
		}
		// 读取失败时，使用上一时刻的速度（delta_cnt）预测当前位置，防止控制环跳变
		tencoder->raw += tencoder->delta_cnt;
	}
	else
	{
		// 读取成功，恢复错误计数，并根据配置处理编码器方向
		if (read_err_cnt)
			read_err_cnt--;
		if (tmgesc->config.encoder_dir == DIR_REVERSE)
		{
			tencoder->raw = (tmgesc->config.encoder_cpr - tencoder->raw);
		}
	}
	// 机械零点偏移补偿
	tencoder->cnt = tencoder->raw - tmgesc->config.encoder_offset;
	// --- 角度归一化处理 ---
	// utils_norm_enc_value(&tencoder->cnt, tmgesc->config.encoder_cpr); // -cpr_div2 ~ +cpr_div2
	int cpr_half = tmgesc->config.encoder_cpr >> 1;
	while (tencoder->cnt < -cpr_half)
	{
		tencoder->cnt += tmgesc->config.encoder_cpr;
	}
	while (tencoder->cnt > cpr_half)
	{
		tencoder->cnt -= tmgesc->config.encoder_cpr;
	}
	// 计算机械角度与电角度
	tencoder->mech_rad = tencoder->cnt * tmgesc->config.cpr_to_rad;
	tencoder->elec_rad = tencoder->mech_rad * tmgesc->config.motor_pole_pairs;

	// --- 电角度归一化到 [-PI, PI) ---
	// utils_norm_angle_rad(&tencoder->elec_rad);
	while (tencoder->elec_rad < -M_PI)
    {
        tencoder->elec_rad += M_2PI;
    }
    while (tencoder->elec_rad >= M_PI)
    {
        tencoder->elec_rad -= M_2PI;
    }

	/* 速度计算 (使用五点差分法/滑动窗口思想) */
	// 使用fir和iir滤波计算速度
	tencoder->delta_cnt = (tencoder->cnt - tencoder->cnt_prev[0]);
	for (int i = 0; i < 4; i++)
	{
		// 更新历史位置队列
		tencoder->cnt_prev[i] = tencoder->cnt_prev[i + 1];
	}
	tencoder->cnt_prev[4] = tencoder->cnt;

	// 处理跨越零点时的差分值（跳变补偿）
	while (tencoder->delta_cnt < -cpr_half)
	{
		tencoder->delta_cnt += tmgesc->config.encoder_cpr;
	}
	while (tencoder->delta_cnt > cpr_half)
	{
		tencoder->delta_cnt -= tmgesc->config.encoder_cpr;
	}

	// 计算即时速度：delta / (n * T)
    float vel = tencoder->delta_cnt * 0.2f * CURRENT_CONTROL_FREQ * tmgesc->config.cpr_to_rad;
    // 对速度进行一阶低通滤波
    UTILS_LP_FAST(tencoder->mech_vel, vel, 0.15f);

    // 转换单位：电角速度、转速(RPM)、机械位置 (数值)
	tencoder->elec_vel = tencoder->mech_vel * tmgesc->config.motor_pole_pairs;
	tencoder->mech_rpm = RADPS_TO_RPM * (tencoder->mech_vel);
	tencoder->mech_pos = tencoder->mech_rad;

	return 0;
}


/**
 * @brief 观测器有感类型设置
 * @param tmgesc 
 * @param mode 
 */
void observer_sensored_type_set(mgesc_motor_typedef *tmgesc, motor_sensored_type_e type)
{
    motor_config_typedef *tconfig = &tmgesc->config;

    if (type != tconfig->sensored_type) 
    {
       tconfig->sensored_type = type;
    }
    else
    {
        return;
    }

    switch (type)
    {
    case SENSORED_TYPE_HALL:

        break;

    case SENSORED_TYPE_INCREMENTAL_ENCODER:

        break;

    case SENSORED_TYPE_ABSOLUTE_ENCODER:
    
        break;

    case SENSORED_TYPE_MT6816:
    
        break;

    default:
        break;
    }
}
