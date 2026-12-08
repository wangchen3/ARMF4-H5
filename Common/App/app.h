/*
 * app.h
 *
 * 火眼系统 F4/H5 共享业务入口。
 */

#ifndef APP_H_
#define APP_H_

#include <stdint.h>

/* 火眼业务主循环：站号等待、主站等待、采样初始化、通讯超级循环。 */
void App_Run(void);

/* TIM3 10ms 中断调用，只递增共享软件计时器，不做耗时业务。 */
void App_OnTick10ms(void);

/* EXTI 包中断入口；目标层负责按芯片清 EXTI 标志后调用。 */
void App_OnExtiPacket(uint16_t i_usPin);

#endif /* APP_H_ */
