/**
 * @file bsp_flash_port.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-02-19
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __BSP_FLASH_PORT_H
#define __BSP_FLASH_PORT_H

#include "main.h"

#define FLASH_TIMEOUT_VALUE     1000U   /* 1 s  */

#define FLASH_BASE_ADDR         FLASH_BASE
#define FLASH_BANK1_START       FLASH_BASE
#if defined (FLASH_OPTR_DBANK)
#define FLASH_BANK2_START       0x08040000  /* According to the actual chip settings */
#endif
#define FLASH_PAGE_SIZE         0x800U  /* 2 KB */
#define FLASH_MAX_PAGE          64      /* According to the actual chip settings */
#define FLASH_MAX_SIZE          (FLASH_PAGE_SIZE * FLASH_MAX_PAGE)
#define FLASH_CURR_ADDR(n)      (FLASH_BASE_ADDR + FLASH_PAGE_SIZE * n)

#define FLASH_IS_EQU		    0       /* Flash内容和待写入的数据相等，不需要擦除和写操作 */
#define FLASH_REQ_WRITE		    1	    /* Flash不需要擦除，直接写 */
#define FLASH_REQ_ERASE		    2	    /* Flash需要先擦除,再写 */
#define FLASH_PARAM_ERR		    3	    /* 函数参数错误 */

uint8_t bsp_ReadCpuFlash(uint32_t _ulFlashAddr, uint8_t *_ucpDst, uint32_t _ulSize);
uint8_t bsp_WriteCpuFlash(uint32_t _ulFlashAddr, uint8_t *_ucpSrc, uint32_t _ulSize);
uint8_t bsp_CmpCpuFlash(uint32_t _ulFlashAddr, uint8_t *_ucpBuf, uint32_t _ulSize);
uint8_t bsp_EraseCpuFlash(uint32_t _ulFlashAddr);

#endif /* __BSP_FLASH_PORT_H */
