/**
 * @file bsp_ws2812.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "bsp_ws2812.h"


#define WS2812_DATA_LEN                 (LED_NUM * LED_DATA_LEN)    // ws2812灯条需要的数组长度
#define RGB_INTERVAL_TIME(a, b)         ((a >= b) ? (a - b) : (a + (0xffffffff - b)))

/**
 * @brief 二维数组存放最终PWM输出数组，每一行24个数据代表一个LED，最后一行24个0代表RESET码
 * 注意这里类型改为了动态定义的 ws_buf_t
 * 如果是PWM，它占 32bit * 69 = 276 Bytes
 * 如果是SPI，它占 8bit * 69 = 69 Bytes
 */
ws_buf_t Pixel_Buf[WS2812_DATA_LEN + CODE_RESET] = {0};


/**
 * @brief 设定单个RGB LED的颜色，把结构体中RGB的24BIT转换为0码和1码
 * @param LedId LED序号
 * @param Color 定义的颜色结构体
 */
static void RGB_SetColor(uint8_t LedId, RGB_Color_TypeDef Color)
{
    uint8_t i;
    if (LedId >= LED_NUM)
        return; // avoid overflow 防止写入ID大于LED总数

    for (i = 0; i < 8; i++)
    {
        // 数组某一行0~7转化存放 G
        Pixel_Buf[LedId * LED_DATA_LEN + i] = (((Color.G << i) & (0x80)) ? (CODE_1) : CODE_0);
        // 数组某一行8~15转化存放 R
        Pixel_Buf[LedId * LED_DATA_LEN + i + 8] = (((Color.R << i) & (0x80)) ? (CODE_1) : CODE_0);
        // 数组某一行16~23转化存放 B
        Pixel_Buf[LedId * LED_DATA_LEN + i + 16] = (((Color.B << i) & (0x80)) ? (CODE_1) : CODE_0);
    }
}

/**
 * @brief 最后一行装在24个0，输出24个周期占空比为0的PWM波，
 * 作为最后reset延时，这里总时长为 24*1.2 = 30us > 24us(要求大于24us)
 * 
 */
static void RGB_ResetLoad(void)
{
    uint8_t i;
    for (i = 0; i < CODE_RESET; i++)
    {
        Pixel_Buf[WS2812_DATA_LEN + i] = 0;
    }
}

/**
 * @brief 发送 Pixel数组
 * @param (&htim1)定时器1，(TIM_CHANNEL_2)通道2，
 * ((uint32_t *)Pixel_Buf)待发送数组，
 * (Pixel_NUM+1)*24)发送个数，数组行列相乘
 */
static void RGB_SendArray(void)
{
#if WS2812_USE_PWM_DMA
    // 强制先停止上一次的 DMA，防止多次调用卡死
    HAL_TIM_PWM_Stop_DMA(&WS2812_TIM_HANDLE, WS2812_TIM_CH);
    // 启动新的 PWM DMA 传输
    HAL_TIM_PWM_Start_DMA(&WS2812_TIM_HANDLE, WS2812_TIM_CH, 
                          (uint32_t *)Pixel_Buf, 
                          (WS2812_DATA_LEN + CODE_RESET));
#else
    // SPI 阻塞模式发送字节流
    // 注意超时时间给了 100ms，防止发送失败死循环
    HAL_SPI_Transmit(&WS2812_SPI_HANDLE, 
                     (uint8_t *)Pixel_Buf, 
                     (WS2812_DATA_LEN + CODE_RESET), 
                     100);
#endif
}

/* Basic Show Function ----------------------------------- */

/**
 * @brief 初始化 LED_RGB
 */
void bsp_RGB_Init(void)
{
    uint16_t i;
    for (i = 0; i < LED_NUM; i++)
    {
        RGB_SetColor(i, LED_RGB_BLACK);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/**
 * @brief 显示红色
 * @param Pixel_Len 显示LED个数
 */
void bsp_RGB_ShowRed(uint16_t Pixel_Len)
{
    uint16_t i;
    for (i = 0; i < Pixel_Len; i++)
    {
        RGB_SetColor(i, LED_RGB_RED);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/**
 * @brief 显示绿色
 * @param Pixel_Len 显示LED个数
 */
void bsp_RGB_ShowGreen(uint16_t Pixel_Len)
{
    uint16_t i;
    for (i = 0; i < Pixel_Len; i++)
    {
        RGB_SetColor(i, LED_RGB_GREEN);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/**
 * @brief 显示蓝色
 * @param Pixel_Len 显示LED个数
 */
void bsp_RGB_ShowBlue(uint16_t Pixel_Len)
{
    uint16_t i;
    for (i = 0; i < Pixel_Len; i++)
    {
        RGB_SetColor(i, LED_RGB_BLUE);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/**
 * @brief 显示白色
 * @param Pixel_Len 显示LED个数
 */
void bsp_RGB_ShowWhite(uint16_t Pixel_Len)
{
    uint16_t i;
    for (i = 0; i < Pixel_Len; i++)
    {
        RGB_SetColor(i, LED_RGB_WHITE);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/**
 * @brief 显示指定颜色
 * @param Pixel_Len 
 * @param rgb_color 
 */
void bsp_RGB_ShowColor(uint32_t Pixel_Len, RGB_Color_TypeDef rgb_color)
{
    uint16_t i;
    for (i = 0; i < Pixel_Len; i++)
    {
        RGB_SetColor(i, rgb_color);
    }
    RGB_ResetLoad();
    RGB_SendArray();
}

/* Extend Show Function ----------------------------------- */

/**
 * @brief 颜色循环转换
 * @param RGB_CyclePos 
 * @return RGB_Color_TypeDef 
 */
static RGB_Color_TypeDef RGB_Cycle(uint8_t RGB_CyclePos)
{
    RGB_Color_TypeDef trgb;

    uint8_t rgb_pos = 0xff - RGB_CyclePos;
    if (rgb_pos < 85)
    {
        trgb.R = 0xff - rgb_pos * 3;
        trgb.G = 0;
        trgb.B = rgb_pos * 3;
        return trgb;
    }
    if (rgb_pos < 170)
    {
        rgb_pos -= 85;
        trgb.R = 0;
        trgb.G = rgb_pos * 3;
        trgb.B = 0xff - rgb_pos * 3;
        return trgb;
    }
    rgb_pos -= 170;
    trgb.R = rgb_pos * 3;
    trgb.G = 0xff - rgb_pos * 3;
    trgb.B = 0;

    return trgb;
}

/**
 * @brief 彩虹呼吸灯
 * @param wait 
 */
void bsp_RGB_Rainbow(uint8_t wait)
{
    RGB_Color_TypeDef trgb;

    uint32_t time_now = HAL_GetTick();
    uint16_t i;
    static uint8_t j;
    static uint32_t timestamp = 0;

    uint32_t interval_time = RGB_INTERVAL_TIME(time_now, timestamp);
    if (interval_time >= wait)
    {
        timestamp = time_now;
        j++;
        for (i = 0; i < LED_NUM; i++)
        {
            trgb = RGB_Cycle((i + j) & 0xff);
            RGB_SetColor(i, trgb);
        }
        RGB_SendArray();
    }
}

/**
 * @brief 彩虹灯旋转
 * @param wait 
 */
void bsp_RGB_RainbowCycle(uint8_t wait)
{
    RGB_Color_TypeDef trgb;
    uint32_t timestamp = HAL_GetTick();
    uint16_t i;
    static uint8_t j;
    static uint32_t next_time = 0;

    if ((timestamp > next_time)) // && (timestamp - next_time < wait*5))
    {
        j++;
        next_time = timestamp + wait;
        for (i = 0; i < LED_NUM; i++)
        {
            trgb = RGB_Cycle(((i * 256 / (LED_NUM)) + j) & 0xff);
            RGB_SetColor(i, trgb);
        }
        RGB_SendArray();
    }
}

/**
 * @brief RGB循环
 * @param cycle 循环周期
 */
void bsp_RGB_ColorCycle(uint16_t cycle)
{
    static uint8_t j;
    static uint32_t timestamp = 0;

    timestamp++;
    if (timestamp >= (cycle * 0.00390625))
    {
        timestamp = 0;
        j++;
        RGB_SetColor(0, RGB_Cycle(j));
        RGB_SendArray();
    }
}
