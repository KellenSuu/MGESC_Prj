/**
 * @file bsp_common.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-19
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __BSP_COMMON_H__
#define __BSP_COMMON_H__

#include "main.h"

#include "bsp_flash.h"

#define BSP_VERSION_MAIN    (0x01U)     /*!< [15:8] main version */
#define BSP_VERSION_SUB     (0x00U)     /*!< [ 7:0] sub version */
#define BSP_VERSION         ((BSP_VERSION_MAIN << 8) | (BSP_VERSION_SUB))

#endif
