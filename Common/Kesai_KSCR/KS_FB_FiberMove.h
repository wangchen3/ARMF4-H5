/*
 * KS_FB_FiberMove.h
 *
 *  Created on: Dec 16, 2026
 *      Author: 24556
 */

#ifndef KS_FB_FIBERMOVE_H_
#define KS_FB_FIBERMOVE_H_

#include "stdint.h"
#include "base.h"

#if BSP_CPU_H5

//@AI 2026.12.16.135747//xi.hy.AI//新建:光纤行走处理(H5行走归ARM),逻辑同人机F4的300ms"光纤行走处理"和100ms"计算光纤实时位置"
#define gc_Time_FiberMove				300		//光纤行走处理周期ms
#define gc_VelStart_FiberMove			5.0		//速度模式启动速度mm/s
#define gc_DisConstVel_FiberMove		5.0		//匀速运动的距离mm@走完这段再加速
#define gc_TimeAcc_FiberMove			2000	//规划达到目标速度的时间ms
#define gc_SetParamDelayNum_FiberMove	1		//设置参数等待周期数@确保参数写下去了
#define gc_TimeOutNum_FiberMove			10		//控制超时周期数

//运动控制字@同人机
#define MOVECMD_STOP		0		//减速停止&停止回零
#define MOVECMD_POSMOD_FOR	1		//定长正向运动
#define MOVECMD_POSMOD_REV	2		//定长反向运动
#define MOVECMD_VELMOD_FOR	3		//速度正向运动
#define MOVECMD_VELMOD_REV	4		//速度反向运动
//回零命令字@同人机
#define HOMECMD_FORLIMIT	1		//正限位回零
#define HOMECMD_REVLIMIT	2		//负限位回零
#define HOMECMD_DONE		4		//回零完成@UR42读回值

void KS_FB_FiberMove(uint8_t i_xHmiLinkOk,//人机链路正常
					StGlobalParam* i_pstStGlobalParam,//整机参数
					volatile uint16_t* i_puiTime_FiberMove);//光纤行走处理周期计时ms

#endif

#endif
