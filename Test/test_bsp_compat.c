#include <assert.h>
#include <stdint.h>

/* 只覆盖 UART 寄存器抽象，不依赖真实 HAL。 */
typedef struct
{
	volatile uint32_t SR;
	volatile uint32_t DR;
	volatile uint32_t ISR;
	volatile uint32_t RDR;
	volatile uint32_t TDR;
} TestUart_t;

#include "bsp_compat.h"

int main(void)
{
	TestUart_t stUart = {0};
	uint32_t dwRxBefore = 0u;

	stUart.SR = 0x11u;
	stUart.DR = 0x22u;
	stUart.ISR = 0x33u;
	stUart.RDR = 0x44u;
	stUart.TDR = 0x55u;

	dwRxBefore = BSP_UART_RX(&stUart);/*@AI F4收发共用DR，必须在写发送前采样接收值 */
	stUart.TDR = 0;/*@AI 先清发送寄存器，验证宏确实写入对应字段 */
	BSP_UART_TX(&stUart) = 0xA5u;

	assert(dwRxBefore != 0u);
	assert(BSP_UART_TX(&stUart) == 0xA5u);

#if BSP_CPU_F4
	assert(BSP_CPU_H5 == 0);
	assert(BSP_UART_SR(&stUart) == 0x11u);
	assert(dwRxBefore == 0x22u);
	assert(stUart.DR == 0xA5u);
#elif BSP_CPU_H5
	assert(BSP_CPU_F4 == 0);
	assert(BSP_UART_SR(&stUart) == 0x33u);
	assert(BSP_UART_RX(&stUart) == 0x44u);
	assert(stUart.TDR == 0xA5u);
#else
#error "测试必须定义 STM32F412Zx 或 STM32H562xx"
#endif

	return 0;
}
