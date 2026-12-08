/*
 * bsp.h
 *
 * 共享业务层统一 HAL 入口：目标工程已定义芯片宏时自动选择 F4/H5 HAL。
 */

#ifndef BSP_H_
#define BSP_H_

#include "bsp_compat.h"

#if BSP_CPU_F4
#include "stm32f4xx_hal.h"
#elif BSP_CPU_H5
#include "stm32h5xx_hal.h"
#endif

#endif /* BSP_H_ */
