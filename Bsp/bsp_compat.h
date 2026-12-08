/*
 * bsp_compat.h
 *
 * 火眼系统 F4/H5 纯芯片差异抽象，不引入 HAL，可做宿主单元测试。
 */

#ifndef BSP_COMPAT_H_
#define BSP_COMPAT_H_

#include <stdint.h>

/* 由工程工具链宏推导统一目标标识，禁止业务层散落裸芯片宏判断。 */
#if defined(STM32F412Zx)
#define BSP_CPU_F4    1
#define BSP_CPU_H5    0
#define BSP_CPU_NAME  "STM32F412"
#elif defined(STM32H562xx)
#define BSP_CPU_F4    0
#define BSP_CPU_H5    1
#define BSP_CPU_NAME  "STM32H562"
#else
#error "BSP: 未识别芯片目标。请定义 STM32F412Zx 或 STM32H562xx。"
#endif

/* F4 的读写在同一 DR 寄存器；H5 拆成 RDR/TDR，状态寄存器为 ISR。 */
#if BSP_CPU_F4
#define BSP_UART_SR(p)   ((p)->SR)
#define BSP_UART_RX(p)   ((p)->DR)
#define BSP_UART_TX(p)   ((p)->DR)
#elif BSP_CPU_H5
#define BSP_UART_SR(p)   ((p)->ISR)
#define BSP_UART_RX(p)   ((p)->RDR)
#define BSP_UART_TX(p)   ((p)->TDR)
#endif

#endif /* BSP_COMPAT_H_ */
