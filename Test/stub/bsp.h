/*
 * 宿主测试用的芯片抽象替身。
 * 真的 bsp.h 会带进整个 HAL，电脑上编不了；usart3_comm.c 只用到下面这些类型和宏。
 * 定时器和串口的"寄存器"是普通内存，__HAL_TIM_ENABLE 置一个标志让测试知道"开始发一帧"。
 */
#ifndef STUB_BSP_H_
#define STUB_BSP_H_

#include <stdint.h>

#define BSP_CPU_H5	1
#define BSP_CPU_F4	0

#define RESET	0u
#define HAL_OK	0u

typedef struct{
	volatile uint32_t CR1,CR2,SMCR,DIER,SR;
}StubTimReg;
typedef struct{
	StubTimReg* Instance;
	struct{
		uint32_t Prescaler,CounterMode,Period,ClockDivision,AutoReloadPreload;
	} Init;
}TIM_HandleTypeDef;
typedef struct{
	volatile uint32_t ISR,RDR,TDR;
}StubUartReg;
typedef struct{
	StubUartReg* Instance;
}UART_HandleTypeDef;

extern StubTimReg stub_tim_regs;
extern int stub_tim_en;/* __HAL_TIM_ENABLE 置1:一帧开始发 */

#define TIM4					(&stub_tim_regs)
#define TIM4_IRQn				47
#define TIM_IT_UPDATE			1u
#define TIM_FLAG_UPDATE			1u
#define TIM_COUNTERMODE_UP		0u
#define TIM_CLOCKDIVISION_DIV1	0u
#define TIM_AUTORELOAD_PRELOAD_ENABLE	1u
#define UART_FLAG_TC			1u
#define UART_FLAG_ORE			2u

#define __HAL_RCC_TIM4_CLK_ENABLE()
#define HAL_TIM_Base_Init(h)	(HAL_OK)
#define HAL_NVIC_SetPriority(a,b,c)
#define HAL_NVIC_EnableIRQ(a)
#define __HAL_TIM_ENABLE_IT(h,i)	((void)(h))
#define __HAL_TIM_GET_IT_SOURCE(h,i)	(RESET)
#define __HAL_TIM_GET_FLAG(h,f)		(RESET)
#define __HAL_TIM_DISABLE(h)		((void)(h))
#define __HAL_TIM_CLEAR_FLAG(h,f)	((void)(h))
#define __HAL_TIM_SET_COUNTER(h,v)	((void)(h))
#define __HAL_TIM_ENABLE(h)		(stub_tim_en=1)
#define NVIC_SetPendingIRQ(a)
#define HAL_TIM_IRQHandler(h)
#define __HAL_UART_GET_FLAG(h,f)	(RESET)
#define __HAL_UART_CLEAR_FLAG(h,f)	((void)(h))
#define BSP_UART_SR(p)	((p)->ISR)
#define BSP_UART_RX(p)	((p)->RDR)
#define BSP_UART_TX(p)	((p)->TDR)

#endif
