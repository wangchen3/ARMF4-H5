/*
 * 宿主测试用的引脚头替身（真的 main.h 是 H5 工程 Core/Inc 下那个，依赖 HAL）。
 */
#ifndef STUB_MAIN_H_
#define STUB_MAIN_H_

#define GPIO_PIN_SET		1
#define GPIO_PIN_RESET		0
#define USART3_TX_EN_Pin		9
#define USART3_TX_EN_GPIO_Port	0

extern int stub_tx_dir;/* 最后一次写的方向脚电平 */

#define HAL_GPIO_WritePin(port,pin,state)	(stub_tx_dir=(state))

#endif
