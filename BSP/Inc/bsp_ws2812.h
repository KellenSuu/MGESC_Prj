/**
 * @file bsp_ws2812.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __BSP_WS2812_H
#define __BSP_WS2812_H

#include "main.h"
#include "tim.h"

/* 硬件配置参考 (必须严格遵守以匹配 WS2812 时序):
   
   --- PWM 模式配置 ---
   - frequancy: 805687 Hz
   - period: 0.000001241 s
   - 0码占空比: 约 64 (30%)
   - 1码占空比: 约 148 (70%)

   --- SPI 模式配置 ---
   - SPI 波特率: 6 MBit/s (或接近值)
   - 数据位: 8 Bits, MSB First
   - 1个 WS2812 位由 1个 SPI Byte 模拟
   - 0码: 0xC0 (11000000b)
   - 1码: 0xF0 (11110000b)
*/

/* WS2812 config ------------------------------------------------------ */

/* 硬件底层选择开关 
   1: 使用 PWM + DMA 模式 (推荐，不占用CPU)
   0: 使用 SPI 模式 (简单直接阻塞)
*/
#define WS2812_USE_PWM_DMA    1

#define LED_NUM               1                 // 灯珠数量
#define LED_DATA_LEN          (24)              // 单个led数据长度(24bits)
#define WS2812_DATA_LEN       (LED_NUM * LED_DATA_LEN) 
#define CODE_RESET            (45)              // 复位信号长度

/* 根据底层自动切换缓冲类型和波形码 */
#if WS2812_USE_PWM_DMA
    typedef uint32_t ws_buf_t;                  // TIM2为32位(若用 16位TIM改uint16_t省 RAM)
    #define CODE_1            (148)             // PWM 1码：占空比 CCR
    #define CODE_0            (64)              // PWM 0码：占空比 CCR
    
    #define WS2812_TIM_HANDLE htim2
    #define WS2812_TIM_CH     TIM_CHANNEL_1
#else
    typedef uint8_t ws_buf_t;                   // SPI 发送的是 8bit 字节
    #define CODE_1            (0xF0)            // SPI 1码：11110000b
    #define CODE_0            (0xC0)            // SPI 0码：11000000b
    
    #define WS2812_SPI_HANDLE hspi6
#endif


/* 单个 LED三原色值大小的结构体定义 */
typedef struct
{
    uint8_t R;
    uint8_t G;
    uint8_t B;
} RGB_Color_TypeDef;

/* WS2812 颜色预定义 */
#define LED_RGB_RED      ((RGB_Color_TypeDef){85,  0,  0})
#define LED_RGB_ORANGE   ((RGB_Color_TypeDef){42, 35,  0})
#define LED_RGB_YELLOW   ((RGB_Color_TypeDef){42, 72,  0})
#define LED_RGB_GREEN    ((RGB_Color_TypeDef){ 0, 85,  0})
#define LED_RGB_CYAN     ((RGB_Color_TypeDef){ 0, 85, 85})
#define LED_RGB_BLUE     ((RGB_Color_TypeDef){ 0,  0, 85})
#define LED_RGB_PURPLE   ((RGB_Color_TypeDef){79, 43, 79})
#define LED_RGB_BLACK    ((RGB_Color_TypeDef){ 0,  0,  0})
#define LED_RGB_WHITE    ((RGB_Color_TypeDef){85, 85, 85})
#define LED_RGB_MAGENTA  ((RGB_Color_TypeDef){85,  0, 73})



#endif /* __BSP_WS2812_H */
