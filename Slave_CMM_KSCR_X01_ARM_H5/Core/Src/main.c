/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body（H5 精简版：芯片初始化 + 共享 App_Run）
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
#include "main.h"
#include "icache.h"
#include "memorymap.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "fmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp.h"          /* @AI 芯片抽象：按 STM32H562xx 引入 H5 HAL */
#include "app.h"          /* @AI 共享应用层 App_Run/App_OnTick10ms */
#include "KesaiAPI.h"     /* GTD_Open */
#include "usart3_comm.h"  /*@AI 2026.11.04.095820//xi.hy.AI//串口3模块(H5专属):强定义USART3_IRQHandler/TIM4_IRQHandler;无需显式初始化(队列首次中断内自初始化,通讯初始化走app.c的KS_DataInit_Comm_Ur42)@2026.12.23光纤行走重构版 */
#include "adc.h"         /* @AI ADC1采样(仅H5, H5工程内文件F4不引用): MX_ADC1_Init/KS_Adc1Poll  liu.yt.AI/2026.12.7.150828/补ADC1头文件引入(moonboxpro_H5平移) |自F4&H5_using合并 2026.12.8 */
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* 2024.9.28.141504/wei.n/外部中断的回调函数 */
//2026.7.18.161553|wei.n+
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == GPIO_PIN_9)
	{
		__HAL_GPIO_EXTI_CLEAR_IT(EXTI_LINE_9); /* 清除LINE9上的中断标志位 */
	}
	else
	{
		__HAL_GPIO_EXTI_CLEAR_IT(EXTI_LINE_10); /* 清除LINE10上的中断标志位 */
		App_OnExtiPacket(GPIO_Pin);
	}
}

/* TIM3 10ms 中断：清标志 + 调共享 App_OnTick10ms（@AI 原 H5 专用计数已统一到共享层）*/
void TIM3_IRQHandler(void)
{
	if(__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_UPDATE) )//更新中断有效
	{
		__HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);//清除更新中断标志
		/*@AI 2026-09-01 竞态丢中断防御(根因候选: 清 UIF 的写与计数器再次溢出处于同一时钟窗口时,
		 *UIF→NVIC 的"新边沿"转换丢失——UIF 随后挂高却永无新边沿, NVIC 不再投递, TIM3 中断永久静默
		 *死亡(实测 TIM3/USART2 均有此形态, SysTick 无软件清标志故不受影响; STIR 注入可复活即此机理)。
		 *防御: 清除后回读, 若 UIF 已再次置位(新事件恰在清除瞬间到达, 该边沿可能未被 NVIC 锁存),
		 *软件补投递一次 pending, 保证该事件不丢。 */
		if(__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_UPDATE))
		{
			NVIC_SetPendingIRQ(TIM3_IRQn);//软件补投递: 边沿竞态窗口内的新事件
		}

		HAL_TIM_IRQHandler(&htim3);

		App_OnTick10ms();
	}
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  __enable_irq();/*@AI 2026-09-05 16系列评审回迁修复(位置前移): boot 跳转前 __disable_irq 且
   * HAL_Init 不碰 PRIMASK——原位置(外设初始化后/App_Run 前)使 SystemClock_Config 的 HSE/PLL
   * 就绪超时(HAL_GetTick 基)在 SysTick 冻结下永不触发, 时钟故障从"有界超时+Error_Handler"
   * 退化为静默死循环。放 HAL_Init 之后、时钟配置之前(HAL_Init 已配好 SysTick, 各外设中断
   * 尚未使能, 此刻开 PRIMASK 只有 SysTick 活, 无副作用)。(无 boot 直跑场景上电 PRIMASK=0,
   * 本调用无副作用) */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  MX_ICACHE_Init();
  /* USER CODE END SysInit */


  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FMC_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();/*@AI 2026.11.04.095820//xi.hy.AI//串口3初始化调用(H5专属,moonboxpro平移;.ioc已同步该外设,重生成后会自动带上) */
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* @AI ADC1初始化(仅H5): PC2/IN12电压(pt100)采集外设配置+上电自校准; 采样逻辑见adc.c的KS_Adc1Poll
   * (app.c主循环10ms节拍标志门控调用)。放USER CODE区防CubeMX重生成删除(ioc未配ADC1)。
   * liu.yt.AI/2026.12.7.150828/补ADC1初始化调用(moonboxpro_H5平移) |自F4&H5_using合并 2026.12.8 */
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  /* @AI TIM2/TIM3 启动中断已移至 tim.c 的 MX_TIM*_Init 内(与 F4 对称), 此处不再显式调用 */
  /* @AI 2026-09-02 评审修复(高危#3): GTD_Open 自 CubeMX 自动生成区(原被移至 MX 序列中部)移回本
   * USER CODE 区——手写调用必须在 USER CODE 标记区内, 否则 CubeMX 重新生成 main.c 时会被静默
   * 删除(RingNet/FPGA 邮箱永不初始化 -> App_Run 的 DSP 启动标志等待循环永久卡死, 且编译无报错)。
   * 此处位于全部 MX_* 之后: FMC(外部 SRAM)已就绪, 时序满足; 相比原先置于 USART2 之前仅推迟
   * 毫秒级, 无功能影响。 */
  GTD_Open(Bank1_SRAM3_ADDR);

  App_Run();  /* @AI 共享业务超级循环（站号/主站等待 + KS_InitSample + while(1)），不返回 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 400;
  RCC_OscInitStruct.PLL.PLLP = 4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_0;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
