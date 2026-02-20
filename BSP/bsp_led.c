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

#include "bsp_led.h"

static struct BSP_LED *_led_head = NULL;

/**
 * @brief LED设备初始化
 * 
 * @param dev 
 * @param SetState 
 */
void BSP_LED_Init(struct BSP_LED *dev, void (*LED_SetState)(bool enable))
{
    struct BSP_LED *led_index = _led_head;
    memset(dev, 0, sizeof(struct BSP_LED));

    dev->SetState = LED_SetState;

    while (led_index)
    {
        if (led_index == dev)
        {
            return;
        }
        led_index = led_index->next;
    }
    dev->next = _led_head;
    _led_head = dev;
}

/**
 * @brief LED设备反初始化
 * 
 * @param dev 
 */
void BSP_LED_DeInit(struct BSP_LED *dev)
{
    struct BSP_LED *led_now = _led_head;
    struct BSP_LED *led_last;

    for (; led_now; led_now = led_now->next)
    {
        if (led_now == dev)
        {
            if (dev == _led_head)
            {
                _led_head = dev->next;
                return;
            }

            if (dev->next)
            {
                led_last->next = dev->next;
            }
            else
            {
                led_last->next = NULL;
            }
        }
        led_last = led_now;
    }
}

/**
 * @brief 
 * 
 * @param dev 
 * @param ontime 
 * @param offtime 
 * @param repeats 
 */
void BSP_LED_Ctrl(struct BSP_LED *dev, int ontime, int offtime, int repeats)
{
    dev->ontime = ontime;
    dev->offtime = offtime + ontime;
    dev->repeats = repeats;
    // dev->tick = 0;
    dev->count = 0;
    if (ontime == 0)
    {
        dev->SetState(false);
        dev->enable = false;
    }
}

/**
 * @brief LED设备处理函数
 * 
 */
void BSP_LED_Process(uint8_t ms)
{
    struct BSP_LED *dev;

    for (dev = _led_head; dev != NULL; dev = dev->next)
    {
		dev->tick += ms;
        if (dev->ontime == 0)
        {
            continue;
        }
        else if (dev->tick < dev->ontime)
        {
            if (!dev->enable)
            {
                dev->enable = true;
                dev->SetState(true);
            }
        }
        else if (dev->tick < dev->offtime)
        {
            if (dev->enable)
            {
                dev->enable = false;
                dev->SetState(false);
            }
        }
        else
        {
            dev->tick = 0;
            if (dev->repeats == LED_HOLD_STATE)
            {
            }
            else if (dev->repeats)
            {
                if (++dev->count >= dev->repeats)
                {
                    dev->ontime = 0;
                    dev->SetState(false);
                    dev->enable = false;
                }
            }
        }
    }
}
