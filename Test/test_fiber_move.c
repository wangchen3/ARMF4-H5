/*
 * 光纤行走处理(KS_FB_FiberMove)宿主测试：按人机F4两段策略的语义逐拍核对。
 * 用工程里真实的 base.h 和 StGlobalParam。KSSetDataBit/KSGetDataBit 两个函数的
 * 实现照抄自 modbus485.c（那个文件依赖HAL，电脑上编不了）。
 * 业务函数里的静态变量跨用例保留：用例按顺序跑，每个用例结束时状态机回到0。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "KS_FB_FiberMove.h"

/* 获取bit@按字节读，8/16位实参不越界 */
uint8_t KSGetDataBit(void* pData,uint8_t BitId)
{
	uint8_t xBit = FALSE;
	const uint8_t* pbyData = (const uint8_t*)pData;
	uint8_t byData = 0;
	if (BitId>31);
	else
	{
		byData = pbyData[BitId / 8u];
		xBit = ((byData >> (BitId % 8u)) & 0x01u) ? TRUE:FALSE;
	}

	return xBit;
}

/* 设置bit@写入bit别写超了 */
void KSSetDataBit(void* pData,uint8_t value,uint8_t BitId)
{
	uint8_t xBit = value;
	uint8_t* pbyData = (uint8_t*)pData;
	uint8_t byMask = 0;
	if (BitId>31);
	else
	{
		byMask = (uint8_t)(1u << (BitId % 8u));
		if(xBit != 0u)
		{
			pbyData[BitId / 8u] |= byMask;
		}
		else
		{
			pbyData[BitId / 8u] &= (uint8_t)(~byMask);
		}
	}
}

/* 两个实数相差不到0.01 */
static uint8_t Near(float i_rA,//实数A
					float i_rB)//实数B
{
	return (uint8_t)(ABS(i_rA-i_rB)<0.01);
}

/* UR42状态字：到位 正限位 负限位 */
static void SetMotorSts(StGlobalParam* i_pstStGlobalParam,//整机参数
						uint8_t i_xInPos,//到位
						uint8_t i_xForLimit,//正限位
						uint8_t i_xRevLimit)//负限位
{
	i_pstStGlobalParam->wSts_FiberMove=0;
	KSSetDataBit(&i_pstStGlobalParam->wSts_FiberMove,i_xInPos,2);
	KSSetDataBit(&i_pstStGlobalParam->wSts_FiberMove,i_xForLimit,4);
	KSSetDataBit(&i_pstStGlobalParam->wSts_FiberMove,i_xRevLimit,5);
}

/* 串口3读回一个编码器采样 */
static void NewEncSample(StGlobalParam* i_pstStGlobalParam,//整机参数
						 uint16_t i_wEncPos,//编码器单圈位置
						 uint8_t i_xMove)//读完状态字之后编码器动过
{
	i_pstStGlobalParam->wEncPos_FiberMove=i_wEncPos;
	i_pstStGlobalParam->dwEncRdCnt_FiberMove=i_pstStGlobalParam->dwEncRdCnt_FiberMove+1;
	i_pstStGlobalParam->xEncMove_FiberMove=i_xMove;
}

/* 编码器往前走一段脉冲@自动过4000回绕 */
static uint16_t EncStep(StGlobalParam* i_pstStGlobalParam,//整机参数
						uint16_t i_wStep)//这次走的脉冲
{
	return (uint16_t)((i_pstStGlobalParam->wEncPos_FiberMove+i_wStep)%4000);
}

/* 只走一圈：做每圈的事，不到300ms */
static void Refresh(StGlobalParam* i_pstStGlobalParam,//整机参数
					volatile uint16_t* i_puiTime_FiberMove)//光纤行走处理周期计时ms
{
	*i_puiTime_FiberMove=0;
	KS_FB_FiberMove(1,i_pstStGlobalParam,i_puiTime_FiberMove);
}

/* 走一个300ms节拍@i_xHmiLinkOk=人机链路正常 */
static void Tick(StGlobalParam* i_pstStGlobalParam,//整机参数
				 volatile uint16_t* i_puiTime_FiberMove,//光纤行走处理周期计时ms
				 uint8_t i_xHmiLinkOk)//人机链路正常
{
	*i_puiTime_FiberMove=gc_Time_FiberMove;
	KS_FB_FiberMove(i_xHmiLinkOk,i_pstStGlobalParam,i_puiTime_FiberMove);
}

/* 上电初态：电机空闲已使能，两条链路都通，单圈40mm 6000脉冲，速度100mm/s */
static void PowerUp(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	uint32_t dwEncRdCnt=i_pstStGlobalParam->dwEncRdCnt_FiberMove;
	uint16_t wEncPos=i_pstStGlobalParam->wEncPos_FiberMove;

	memset(i_pstStGlobalParam,0,sizeof(StGlobalParam));
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	i_pstStGlobalParam->wEn_FiberMove=1;
	i_pstStGlobalParam->xLinkOk_FiberMove=1;
	i_pstStGlobalParam->wBtn2_FiberMove=0x000C;
	i_pstStGlobalParam->uiPulsePerCycle_FiberMove=6000;
	i_pstStGlobalParam->rDistancePerCycle_FiberMove=40.0;
	i_pstStGlobalParam->rVel_FiberMove=100.0;
	i_pstStGlobalParam->dwEncRdCnt_FiberMove=dwEncRdCnt;
	i_pstStGlobalParam->wEncPos_FiberMove=wEncPos;
}

/* 首个编码器采样只记基准不累计：上电位置从0起 */
static void Test_FirstEncSample(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	NewEncSample(i_pstStGlobalParam,1234,0);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->rPosCur_FiberMove==0.0);
}

/* 闭环位置：单圈4000线，100个脉冲=1mm；过圈按正负2000双向回绕 */
static void Test_PosClosedLoop(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	NewEncSample(i_pstStGlobalParam,1334,0);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->rPosCur_FiberMove==1.0);
	/* 1334到3900差2566，实际是倒走1434 */
	NewEncSample(i_pstStGlobalParam,3900,0);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(Near(i_pstStGlobalParam->rPosCur_FiberMove,-13.34));
}

/* 开环位置：脉冲总数*单圈距离/单圈脉冲，再取反；显示值整数mm且饱和 */
static void Test_PosOpenLoop(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0,3);
	i_pstStGlobalParam->wEncPosOpenLoop_H_FiberMove=0xFFFF;
	i_pstStGlobalParam->wEncPosOpenLoop_L_FiberMove=0xF830;/* -2000个脉冲 */
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(Near(i_pstStGlobalParam->rPosCur_FiberMove,13.333));
	assert(i_pstStGlobalParam->iPosCurHmi_FiberMove==13);
	/* 脉冲总数很大时显示值两头都饱和 */
	i_pstStGlobalParam->wEncPosOpenLoop_H_FiberMove=0x7FFF;
	i_pstStGlobalParam->wEncPosOpenLoop_L_FiberMove=0xFFFF;
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->iPosCurHmi_FiberMove==-32768);/* 取反后是负的 */
	i_pstStGlobalParam->wEncPosOpenLoop_H_FiberMove=0x8000;
	i_pstStGlobalParam->wEncPosOpenLoop_L_FiberMove=0x0000;
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->iPosCurHmi_FiberMove==32767);
}

/* 定长正向：正距离方向取反走定长反；受理和写命令在同一拍 */
static void Test_PosMove(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceIn_FiberMove=100.0;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_REV);
	assert(i_pstStGlobalParam->dwMovePulseCmd_FiberMove==15000);/* 100mm*150 */
	assert(i_pstStGlobalParam->dwVelCmd_FiberMove==15000);/* 100mm/s*150 */
	assert(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,0)==0);/* 还没动 */
	/* 电机动起来 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,500),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==11);
	assert(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,0)==1);
	/* 停稳 */
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),0);
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,2)==0);/* 定长启动位已清 */
	assert(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,0)==0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);
}

/* 定长负距离：走定长正 */
static void Test_PosMoveNeg(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceIn_FiberMove=-50.0;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_FOR);
	assert(i_pstStGlobalParam->dwMovePulseCmd_FiberMove==7500);
	/* 走完 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==11);
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 限位：目标方向已经限位就直接完成，不发命令 */
static void Test_Limit(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	SetMotorSts(i_pstStGlobalParam,1,0,1);/* 负限位有效 */
	i_pstStGlobalParam->wMoveCmd_FiberMove=6;/* UR42读回值 */
	i_pstStGlobalParam->rDistanceIn_FiberMove=100.0;/* 正距离走的是定长反 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==6);/* 没发命令 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);

	/* 右走走的是速度反，撞负限位同理 */
	PowerUp(i_pstStGlobalParam);
	SetMotorSts(i_pstStGlobalParam,1,0,1);
	i_pstStGlobalParam->wMoveCmd_FiberMove=6;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==6);
	/* 左右移是按住的电平位：按着不放状态就停在666，松开才回0 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);
}

/* 等启动超时：状态10一直没动，第11拍报超时 */
static void Test_TimeOut(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms
	int i;

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceIn_FiberMove=100.0;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	for(i=0;i<10;i++)
	{
		Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	}
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==777);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,2)==0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 点动：起始速度5mm/s；匀速4拍后开始加速；速度晚一拍输出；停止键当拍停 */
static void Test_Jog(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms
	int i;

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,0);/* 左走 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_VELMOD_FOR);
	assert(i_pstStGlobalParam->dwVelCmd_FiberMove==750);/* 5mm/s*150 */
	/* 动起来 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==21);
	/* 匀速段 */
	for(i=0;i<4;i++)
	{
		NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
		Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
		assert(i_pstStGlobalParam->iStsSlave_FiberMove==21);
		assert(i_pstStGlobalParam->dwVelCmd_FiberMove==750);
	}
	/* 上面第4拍里已经加速，速度晚一拍输出：750+15000*300/2000=3000 */
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->dwVelCmd_FiberMove==3000);
	/* 按停止 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,5);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,5)==0);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0)==0);/* 左走位也被清 */
}

/* 松手停：点动位回0，电机减速到空闲后回0 */
static void Test_JogRelease(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,1);/* 右走 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_VELMOD_REV);
	/* 松手：还在走也当拍发停止并回0 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);
}

/* 人机链路断开：按住的左右移按松开算 */
static void Test_HmiLinkLost(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==21);
	/* 按钮位还挂着1，链路断了也当松开 */
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,0);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);
}

/* 快败：UR42断链时有运动请求，当拍报超时 */
static void Test_LinkDown(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->xLinkOk_FiberMove=0;
	i_pstStGlobalParam->rDistanceIn_FiberMove=100.0;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==777);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_STOP);/* 没发运动命令 */
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,2)==0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	/* 断链但没请求：不报 */
	i_pstStGlobalParam->xLinkOk_FiberMove=0;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	/* 脱机状态下断链按定长：报777，有运动请求照样强制使能 */
	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,7);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	i_pstStGlobalParam->xLinkOk_FiberMove=0;
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==777);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 主站命令：距离和速度来自主站，方向位=1时都取反再走 */
static void Test_MasterCmd(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceOut_FiberMove=20.0;
	i_pstStGlobalParam->wDirAndMode_FiberMove=(uint16_t)(2<<8);/* 定长 方向0 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_REV);
	assert(i_pstStGlobalParam->dwMovePulseCmd_FiberMove==3000);/* 20mm*150 */
	i_pstStGlobalParam->wDirAndMode_FiberMove=0;/* 主站撤命令 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceOut_FiberMove=20.0;
	i_pstStGlobalParam->wDirAndMode_FiberMove=(uint16_t)((2<<8)|1);/* 方向1 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_FOR);
	i_pstStGlobalParam->wDirAndMode_FiberMove=0;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->wDirAndMode_FiberMove=(uint16_t)(1<<8);/* 连续运动 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_VELMOD_REV);
	/* 主站回0等于撤命令 */
	i_pstStGlobalParam->wDirAndMode_FiberMove=0;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);

	/* 主站回零：模式3走正限位回零 模式4走负限位回零 */
	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->wDirAndMode_FiberMove=(uint16_t)(4<<8);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==4);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==30);
	assert(i_pstStGlobalParam->wHomeCmd_FiberMove==HOMECMD_REVLIMIT);
	i_pstStGlobalParam->wDirAndMode_FiberMove=0;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 伺服脱机：闲着时按开关；有运动请求时强制使能，运动中开关被清掉 */
static void Test_Servo(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,7);/* 脱机 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,7)==1);/* 开关保持 */
	/* 脱机状态下按左走 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,7)==0);/* 运动中开关被清 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
}

//@AI 2026.12.17.104800//xi.hy.AI//伺服上下使能三个用例:开关一变当圈跟随 运动中不许脱机 请求没受理不强制使能
/* 伺服上下使能跟着脱机开关走：开关一变当圈就跟随，不等300ms节拍 */
static void Test_ServoFollow(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	/* 下使能 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,7);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	/* 上使能 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,7);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
}

/* 运动中不许脱机：运动中拨脱机开关使能不变，下一拍开关被清掉 */
static void Test_ServoWhileMoving(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,1);/* 右走 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	/* 运动中拨脱机：当圈不跟随 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,7);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==20);
	assert(i_pstStGlobalParam->wEn_FiberMove==1);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,7)==0);/* 开关被清 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 请求没受理就不强制使能：脱机状态下电机没空闲，按行走键不受理，使能一直是0 */
static void Test_ServoNotAccepted(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,7);/* 脱机 */
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	/* 电机没空闲：比如有人手扳着 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,1);/* 右走 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
	/* 松开右走，电机停稳 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,1);
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	NewEncSample(i_pstStGlobalParam,i_pstStGlobalParam->wEncPos_FiberMove,0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(i_pstStGlobalParam->wEn_FiberMove==0);
}

/* 回零全程：距离一直在累计，完成后倒数5拍，报基准位置，再自己按一下定长键走回来；回零后人机再按定长走的是人机输入的距离 */
static void Test_HomeAndReturn(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms
	int i;

	PowerUp(i_pstStGlobalParam);
	i_pstStGlobalParam->rDistanceIn_FiberMove=30.0;/* 人机输入的定长距离,回零前后一直不变 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,1,0);/* 基准位置确认 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,1,1);/* 基准位置定位 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,3);/* 正限位回零 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==3);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==30);
	assert(i_pstStGlobalParam->wHomeCmd_FiberMove==HOMECMD_FORLIMIT);
	/* 回零途中8个采样，每个走50个脉冲，一共400个=4mm */
	for(i=0;i<8;i++)
	{
		NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,50),1);
		Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	}
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==31);
	/* 碰到限位停稳：回零命令读回4 */
	NewEncSample(i_pstStGlobalParam,i_pstStGlobalParam->wEncPos_FiberMove,0);
	SetMotorSts(i_pstStGlobalParam,1,1,0);
	i_pstStGlobalParam->wHomeCmd_FiberMove=HOMECMD_DONE;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	assert(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,5)==1);/* 回零完成位 */
	assert(i_pstStGlobalParam->iHomeDis_FiberMove==40);/* 回零累计距离4.0mm 发给人机是mm*10 */
	Refresh(i_pstStGlobalParam,&uiTime_FiberMove);
	assert(i_pstStGlobalParam->rPosCur_FiberMove==0.0);/* 回零后位置是0 */
	/* 倒数5拍：回零完成那一拍算第1拍，再走3拍都是空闲 */
	for(i=0;i<3;i++)
	{
		Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
		assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	}
	/* 第5拍：报基准位置，清掉基准确认和基准定位 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	assert(Near(i_pstStGlobalParam->rFiberMoveBasePosFromSlave,4.0));
	assert(KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,1)==1);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0)==0);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,1)==0);
	/* 下一拍受理返回：4mm走定长反=600个脉冲；这一下不是人机按的，屏上的定长位还是0 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_REV);
	assert(i_pstStGlobalParam->dwMovePulseCmd_FiberMove==600);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,2)==0);
	/* 走完 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==11);
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	/* 返回走完不再自己启动 */
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	/* 回零返回之后人机再按定长:人机输入还是30,走的就是30mm(4500个脉冲),不是回零距离 */
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,2);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==10);
	assert(i_pstStGlobalParam->dwMovePulseCmd_FiberMove==4500);
	assert(i_pstStGlobalParam->wMoveCmd_FiberMove==MOVECMD_POSMOD_REV);
	assert(i_pstStGlobalParam->iHomeDis_FiberMove==40);/* 人机这一程定长不影响回零距离 */
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==11);
	SetMotorSts(i_pstStGlobalParam,1,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),0);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
}

/* 回零后返回位置开关关着：回零完成后不返回 */
static void Test_HomeNoReturn(StGlobalParam* i_pstStGlobalParam)//整机参数
{
	volatile uint16_t uiTime_FiberMove=0;//光纤行走处理周期计时ms
	int i;

	PowerUp(i_pstStGlobalParam);
	KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0,2);
	KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1,3);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==30);
	SetMotorSts(i_pstStGlobalParam,0,0,0);
	NewEncSample(i_pstStGlobalParam,EncStep(i_pstStGlobalParam,300),1);
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==31);
	NewEncSample(i_pstStGlobalParam,i_pstStGlobalParam->wEncPos_FiberMove,0);
	SetMotorSts(i_pstStGlobalParam,1,1,0);
	i_pstStGlobalParam->wHomeCmd_FiberMove=HOMECMD_DONE;
	Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
	assert(i_pstStGlobalParam->iStsSlave_FiberMove==666);
	assert(KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,3)==0);/* 回零键已清 */
	for(i=0;i<8;i++)
	{
		Tick(i_pstStGlobalParam,&uiTime_FiberMove,1);
		assert(i_pstStGlobalParam->iStsSlave_FiberMove==0);
	}
}

int main(void)
{
	StGlobalParam stStGlobalParam;//整机参数

	memset(&stStGlobalParam,0,sizeof(stStGlobalParam));
	Test_FirstEncSample(&stStGlobalParam);
	Test_PosClosedLoop(&stStGlobalParam);
	Test_PosOpenLoop(&stStGlobalParam);
	Test_PosMove(&stStGlobalParam);
	Test_PosMoveNeg(&stStGlobalParam);
	Test_Limit(&stStGlobalParam);
	Test_TimeOut(&stStGlobalParam);
	Test_Jog(&stStGlobalParam);
	Test_JogRelease(&stStGlobalParam);
	Test_HmiLinkLost(&stStGlobalParam);
	Test_LinkDown(&stStGlobalParam);
	Test_MasterCmd(&stStGlobalParam);
	Test_Servo(&stStGlobalParam);
	//@AI 2026.12.17.104800//xi.hy.AI//伺服上下使能三个用例
	Test_ServoFollow(&stStGlobalParam);
	Test_ServoWhileMoving(&stStGlobalParam);
	Test_ServoNotAccepted(&stStGlobalParam);
	Test_HomeAndReturn(&stStGlobalParam);
	Test_HomeNoReturn(&stStGlobalParam);

	(void)printf("FIBER_MOVE_TEST_OK\n");
	return 0;
}
