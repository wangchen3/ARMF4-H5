/*
 * usart3_comm.h
 *
 *  Created on: Dec 16, 2026
 *      Author: 24556
 */

#ifndef USART3_COMM_H_
#define USART3_COMM_H_

#include "bsp.h"//芯片抽象:目标宏BSP_CPU_H5 串口寄存器宏BSP_UART_SR/RX/TX
#include "main.h"//串口3方向脚宏USART3_TX_EN_Pin/USART3_TX_EN_GPIO_Port
#include "base.h"//StGlobalParam
#include "modbus485.h"//通讯结构体 缓冲区大小 收发函数

#if BSP_CPU_H5

//@AI 2026.12.16.141637//xi.hy.AI//新建:串口3(USART3)是第二路485,接UR42步进伺服;收发方式同人机那路485(modbus485.c)
#define USART3_MODBUS_ID		4		//UR42的站号
#define USART3_MODBUS_TIMEOUT	200		//一帧等应答的超时时间ms@UR42应答慢
#define USART3_MODBUS_CYCLE		50		//两帧之间的最小间隔ms@UR42一帧要60多ms,帧不能背靠背
#define USART3_REGAREA_NUM		12		//寄存器区个数
#define TRANSMIT_EN_USART3		1		//发送@总线
#define RECEIVE_EN_USART3		0		//接收@总线
#define USART3_TX_EN(x)	do{x?HAL_GPIO_WritePin(USART3_TX_EN_GPIO_Port,USART3_TX_EN_Pin,GPIO_PIN_SET):HAL_GPIO_WritePin(USART3_TX_EN_GPIO_Port,USART3_TX_EN_Pin,GPIO_PIN_RESET);}while(0)//串口3方向脚:高发送 低接收

//寄存器区号@区号顺序就是发帧的先后:参数区排在命令区前面,状态字紧跟编码器
#define USART3_REGIDX_EN		0		//只写 伺服使能
#define USART3_REGIDX_VEL_L		1		//只写 速度低16位
#define USART3_REGIDX_VEL_H		2		//只写 速度高16位
#define USART3_REGIDX_DIST_L	3		//只写 行程低16位
#define USART3_REGIDX_DIST_H	4		//只写 行程高16位
#define USART3_REGIDX_MODE		5		//只写 定长模式
#define USART3_REGIDX_CMD		6		//读写 运动命令
#define USART3_REGIDX_HOME		7		//读写 回零命令
#define USART3_REGIDX_ENC		8		//只读 编码器单圈位置
#define USART3_REGIDX_STS		9		//只读 状态字
#define USART3_REGIDX_ALM		10		//只读 报警码
#define USART3_REGIDX_POS		11		//只读 脉冲总数

//UR42寄存器地址@UR42不收多字块写,速度和行程的高低字各是一个区
#define USART3_WO_EN_ADR		6		//伺服使能
#define USART3_WO_VEL_ADR		64		//速度
#define USART3_WO_DIST_ADR		68		//行程
#define USART3_WO_MODE_ADR		72		//定长模式
#define USART3_RW_CMD_ADR		70		//运动命令
#define USART3_RW_HOME_ADR		71		//回零命令
#define USART3_RO_ENC_ADR		11		//编码器单圈位置
#define USART3_RO_STS_ADR		75		//状态字
#define USART3_RO_ALM_ADR		60		//报警码
#define USART3_RO_POS_ADR		39		//脉冲总数

//UR42寄存器镜像@和UR42交换的数据都在这一个结构体里@字段顺序就是区号顺序
typedef struct{
	uint16_t wEn;				//6	伺服使能:0脱机 1使能
	uint16_t wVel_L;			//64	速度低16位:pulse/s
	uint16_t wVel_H;			//65	速度高16位
	uint16_t wDist_L;			//68	行程低16位:pulse
	uint16_t wDist_H;			//69	行程高16位
	uint16_t wMode;				//72	定长运动模式:0增量
	uint16_t wMoveCmd;			//70	运动命令:0减速停止 1定长正 2定长反 3连续正 4连续反(读回6已执行)
	uint16_t wHomeCmd;			//71	回零命令:1正限位回零 2负限位回零(读回3执行中 4回零完成)
	uint16_t wEncPos;			//11	编码器单圈位置:0~4000
	uint16_t wSts;				//75	状态字
								//.0 过流
								//.1 过压
								//.2 到位
								//.3
								//.4 正限位有效
								//.5 负限位有效
								//.6
								//.7 脉冲发送完成
	uint16_t wAlarmCode;		//60	报警码:0无 1过流 2过压 3欠压 7位置超差 11运放故障
	uint16_t wEncPosOpenLoop_L;	//39	脉冲总数低16位
	uint16_t wEncPosOpenLoop_H;	//40	脉冲总数高16位
}Ur42Data,*LP_Ur42Data;

extern volatile uint16_t g_uiCycleCommTimer_Ur42;//循环通讯计时器ms@在时间中断中处理
extern volatile uint16_t g_uiTimeOutTimer_Ur42;//超时计时器ms@在时间中断中处理

void KS_DataInit_Comm_Ur42(void);//串口3通讯初始化:发送延时定时器 接收队列 UR42寄存器区表
void KS_Tim4Init(void);//定时器4@1ms@串口3发送前给方向脚留切换时间,由KS_DataInit_Comm_Ur42调用
uint8_t KSStartSendBuffByIRQ_Ur42(void);//启动一帧中断发送@返回0已启动 1串口未就绪或帧长非法
uint16_t KS_GetRecvNum_Ur42(void);//接收队列里还没处理的字节数
void KSModbusUr42Comm(void);//串口3通讯@主循环每圈调用
void KsUpdateDataUr42(StGlobalParam* i_pstStGlobalParam);//UR42寄存器镜像读到整机参数
void KS_SetData_Ur42(StGlobalParam* i_pstStGlobalParam);//整机参数写到UR42寄存器镜像

#endif

#endif
