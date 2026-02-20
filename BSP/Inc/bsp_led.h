/**
 * \file            bsp_led.c
 * \brief           universal led driver
 */

/*
 * Copyright (c) 2022 Dino Haw
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation
 * files (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE
 * AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
 * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
 * WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * This file is part of mOTA - The Over-The-Air technology component for MCU.
 *
 * Author:          Dino Haw <347341799@qq.com>
 * Version:         v1.0.0
 */

#ifndef __BSP_LED_H
#define __BSP_LED_H

#include "main.h"

#define LED_HOLD_STATE 0xFFFF

struct BSP_LED
{
    uint16_t ontime;
    uint16_t offtime;
    uint16_t repeats;
    uint8_t count;
    uint8_t enable;
    uint16_t tick;
    void (*SetState)(bool enable);

    struct BSP_LED *next;
};

void BSP_LED_Init(struct BSP_LED *dev, void (*LED_SetState)(bool enable));
void BSP_LED_DeInit(struct BSP_LED *dev);
void BSP_LED_Ctrl(struct BSP_LED *dev, int ontime, int offtime, int repeat);
void BSP_LED_Process(uint8_t ms);

#endif /* __BSP_LED_H */
