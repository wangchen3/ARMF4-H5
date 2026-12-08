/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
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
/* Includes ------------------------------------------------------------------*/
#include "adc.h"

/* USER CODE BEGIN 0 */
/* @AI ADC1外设(仅H5芯片, F4工程不含此文件): PC2/ADC1_INP12外部模拟电压采集。
 * 配置: 轮询单次采样(软件触发/无扫描/无中断/无DMA), 采样时间247.5周期, Init尾部做上电自校准。
 * 采样逻辑见文件尾USER CODE 1区: KS_Adc1Poll主循环轮询状态机+FIFO滑动窗口均值滤波(输出经返回值)。
 * 注意: 工程moonboxpro_H5.ioc尚未配置ADC1——将来若在CubeMX重生成代码, 需先在.ioc补配ADC1
 * (通道选IN12、采样时间247.5周期), 否则本文件与hal_conf.h的ADC开关会被还原丢失。 */
/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;

/* ADC1 init function */
void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;  /* PC2/ADC1_INP12外部通道(与MspInit的PC2模拟脚一致) */
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;  /* 247.5周期≈9.9us@ADC时钟25MHz(HCLK100M/4), 覆盖常见分压/传感器源阻; 源阻抗极高可加大到640.5周期 */
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* @AI 上电自校准: H5的ADC要求在首次转换前校准一次以消除电容阵列失配误差。校准前提是ADC处于
   * 禁止态——本Init结束时ADC尚未使能(HAL_ADC_Start才开ADON), 满足前提。校准失败=外设异常,
   * 与工程其他Init失败的处置一致走Error_Handler。 */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END ADC1_Init 2 */

}

void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADCDAC;
    PeriphClkInitStruct.AdcDacClockSelection = RCC_ADCDACCLKSOURCE_HCLK;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* ADC1 clock enable */
    __HAL_RCC_ADC_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**ADC1 GPIO Configuration
    PC2     ------> ADC1_INP12
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)
{

  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC_CLK_DISABLE();

    /**ADC1 GPIO Configuration
    PC2     ------> ADC1_INP12
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_2);

  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/* @AI ADC1采样逻辑(仅H5芯片, F4工程不含本文件): PC2/IN12外部模拟电压(pt100调理信号)。
 * 10ms节拍驱动的轮询状态机(非阻塞)——App_OnTick10ms每10ms置g_xAdc1SampleTick节拍标志,
 * app.c主循环消费标志时调KS_Adc1Poll()做两步: 收割上拍转换(查EOC位不等待)+发起新转换。
 * ADON常开。FIFO滑动窗口均值滤波: 窗口深度ADC1_AVG_TIMES, 每收一个新值"淘汰最旧+入队最新"
 * 增量更新均值。模块零全局变量, 输出经返回值送出(主循环当拍写FPGA的pt100通道)。 */

#define ADC1_AVG_TIMES      10u     /* 滑动窗口深度: 均值滤波抑制高频噪声 */

/**
 * @brief  ADC1采样状态机推进(主循环10ms节拍标志门控调用, 非阻塞)
 * @retval 当前滑动窗口均值码值0~4095; 0xFFFF=上电后尚无采样值
 * @note   每拍两步(均不等待): ①收割——上拍发起的转换若EOC已置位则读值进FIFO刷新均值;
 *         ②发起——空闲则软件触发下一次转换(下一拍收割)。稳态每拍出一个新值
 *         (拍=App_OnTick10ms节拍, 实际执行节奏=主循环圈速, 不快于10ms)。
 *         单次转换仅10.3us << 拍间隔10ms, 下一拍来收时EOC必已置位, 时序无堆积。
 *         滤波器状态+当前均值全为本函数局部静态, 单一调用上下文(主循环)无需volatile;
 *         输出经返回值送出, 调用点(app.c主循环)当拍即消费写入FPGA。
 */

uint16_t KS_Adc1Poll(void)
{
	/* FIFO滑动窗口滤波器全部内部状态(局部静态: 驻留.bss编译期初始化, 生命周期跨调用,
	 * 作用域仅本函数——外部无从误碰; 单线程访问无需volatile) */
	static uint16_t wAdc1Avg = 0xFFFF;	/* 当前窗口均值(滤波器输出, 收割时刷新; 0xFFFF=尚无采样值) */
	static uint16_t awAdc1Fifo[ADC1_AVG_TIMES];	/* FIFO环形缓冲: 存最近ADC1_AVG_TIMES次原始码值 */
	static uint32_t dwAdc1AccSum = 0;	/* 窗口内元素累加和(增量维护, 免每次重算全窗) */
	static uint8_t  byAdc1FifoSa = 0;	/* FIFO队首下标=最旧元素(满窗后被淘汰的槽位) */
	static uint8_t  byAdc1FifoCnt = 0;	/* FIFO当前元素数(0~窗口深度, 填充阶段用) */
	static uint8_t  xAdc1ConvBusy = 0;	/* 单次转换进行中: 1=已启动待收EOC */

	uint16_t wCode;		/* 单次转换原始码值 */
	uint8_t  byEd;		/* 队尾下标(新值入队槽位) */

	/* ---- 步骤1: 收割(上圈发起的转换) —— 只查EOC标志位, 未完成跳过不等待 ---- */
	if ((xAdc1ConvBusy != 0) && __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC))
	{
		wCode = (uint16_t)HAL_ADC_GetValue(&hadc1);	/* 读DR同时自动清EOC */
		xAdc1ConvBusy = 0;

		if (byAdc1FifoCnt < ADC1_AVG_TIMES)
		{
			/* 填充阶段: 窗口未满, 直接入队尾累加, 均值按当前样本数计算(首值第1个转换完成即输出) */
			byEd = (uint8_t)((byAdc1FifoSa + byAdc1FifoCnt) % ADC1_AVG_TIMES);
			awAdc1Fifo[byEd] = wCode;
			byAdc1FifoCnt++;
			dwAdc1AccSum += wCode;
			wAdc1Avg = (uint16_t)(dwAdc1AccSum / byAdc1FifoCnt);
		}
		else
		{
			/* 满窗阶段: 队首最旧值出队(从累加和扣除), 新值覆写该槽位入队, 队首前移——先进先出 */
			dwAdc1AccSum -= awAdc1Fifo[byAdc1FifoSa];
			awAdc1Fifo[byAdc1FifoSa] = wCode;
			dwAdc1AccSum += wCode;
			byAdc1FifoSa = (uint8_t)((byAdc1FifoSa + 1u) % ADC1_AVG_TIMES);
			wAdc1Avg = (uint16_t)(dwAdc1AccSum / ADC1_AVG_TIMES);
		}
	}

	/* ---- 步骤2: 发起(下一次转换) —— 空闲才触发, 供下一圈收割 ---- */
	if (xAdc1ConvBusy == 0)
	{
		if (HAL_ADC_Start(&hadc1) == HAL_OK)
		{
			xAdc1ConvBusy = 1;
		}
		/* Start失败(外设异常)保持空闲, 下一圈自动重试——监控量无需上报告警 */
	}

	return wAdc1Avg;	/* 返回此刻最新窗口均值(本圈收割刷新过即为新值, 否则为上次值/0xFFFF) */
}
/* USER CODE END 1 */
