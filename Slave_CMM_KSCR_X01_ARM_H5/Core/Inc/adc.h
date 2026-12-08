/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_ADC1_Init(void);

/* USER CODE BEGIN Prototypes */
/* @AI ADC1采样接口(仅H5, PC2/IN12外部模拟电压=pt100调理信号): 10ms节拍驱动的轮询状态机
 * (无ADC中断, 非阻塞)+FIFO滑动窗口均值滤波(窗口10点, 每收一个新值立即刷新返回值), 只取原始码值
 * 不做电压换算, 模块零全局变量。调用点: app.c主循环消费App_OnTick10ms置的10ms节拍标志
 * (g_xAdc1SampleTick), 返回值当拍写入FPGA的pt100数据通道(KS_WrPt100Value2FPGA) */
uint16_t KS_Adc1Poll(void);   /* 推进一步并返回当前滑动窗口均值码值0~4095; 0xFFFF=上电后尚无采样值 */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */

