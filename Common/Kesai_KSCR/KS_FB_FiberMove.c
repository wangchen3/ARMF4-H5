/*
 * KS_FB_FiberMove.c
 *
 *  Created on: Dec 16, 2026
 *      Author: 24556
 */
#include "KS_FB_FiberMove.h"

#if BSP_CPU_H5
#include "modbus485.h"//KSSetDataBit/KSGetDataBit

//@AI 2026.12.16.135747//xi.hy.AI//新建:光纤行走处理(H5行走归ARM),逻辑同人机F4的300ms"光纤行走处理"和100ms"计算光纤实时位置"
void KS_FB_FiberMove(uint8_t i_xHmiLinkOk,//人机链路正常
					StGlobalParam* i_pstStGlobalParam,//整机参数
					volatile uint16_t* i_puiTime_FiberMove)//光纤行走处理周期计时ms
{
	//(*临时变量*)
	//(*电机状态*)
	uint8_t xMotorAlarm_In=0;//电机报警
	uint8_t xMotorIdle_In=0;//电机空闲
	uint8_t xMotorForLimit_In=0;//电机正限位
	uint8_t xMotorRevLimit_In=0;//电机负限位
	float rDis1Cycle=0;//一圈的距离mm
	uint32_t dwPulse1Cycle=0;//一圈的脉冲
	int32_t diDelta=0;//编码器变化量
	int32_t diPosTotal=0;//脉冲总数@有正负
	float rPosHmi=0;//位置的显示值
	//300ms"光纤行走处理"用
	float rPos_Pulse=0;//位置脉冲值
	float rVel_PPS=0;//速度值p/s
	float rVel_PPS_Cur=0;//速度模式启动速度值p/s
	uint8_t byRunMode=0;//运动模式@主站发下来
	uint8_t byRunMode_Use=0;//运动模式@当前使用
	uint8_t byRunDirection=0;//运动方向@控制的方向
	float rVel_Use=0;//速度mm/s
	float rPos_Use=0;//位置mm
	uint8_t xDir=0;//方向@初期调试确定的方向
	float rMm2Pulse=0;//p/mm
	uint8_t xMoveEn=0;//运动使能
	uint8_t byMoveType=0;//0定长 1速度 2回正限位零点 3回负限位零点
	uint8_t xExchangeServoSts=0;
	float rDisRun_Act=0;//本次实际运动的距离
	float rDisRun_Tar=0;//本次应该运动的距离
	float rAcc=0;
	//人机按钮
	uint8_t xStopFiberMoveBtn=0;
	uint8_t xGoHomeForBtn=0;
	uint8_t xGoHomeRevBtn=0;
	uint8_t xFiberMoveDisBtn_Local=0;
	uint8_t xFiberMoveLeft=0;
	uint8_t xFiberMoveRight=0;
	uint8_t xDisableOffline_FiberMove=0;
	uint8_t xBasePosDone=0;
	uint8_t xBasePosLocating=0;
	//300ms"光纤行走处理"的数据对象
	static int16_t iCtlSts=0;//行走状态控制
	static uint8_t bySetParamCnt=0;//设置参数等待周期计数
	static uint8_t byTimeOutCnt=0;//控制超时周期计数
	static int16_t iCount_ConstVel=0;
	static uint32_t dwMovePulseCmd=0;//需要运动的脉冲数
	static uint32_t dwVelCmd=0;//需要运动速度脉冲每秒
	static float rPos_Start=0;
	static uint8_t xStartGoHome_FiberMove=0;
	static uint8_t byFlag_HomeToDisRun=0;//回零后返回位置倒数周期数
	static uint8_t xFiberMoveDisBtn_Ret=0;//回零后返回位置:1=当前这次定长是返回运动
	static float rDis_GoHome_FiberMove=0;//回零运动的距离mm
	//100ms"计算光纤实时位置"的数据对象
	static int32_t diPulse_FiberMove=0;//编码器累计脉冲
	static uint16_t wPulse_Bak_FiberMove=0;//上个周期编码器值
	static int32_t diPulseHomeZero_FiberMove=0;//回零完成时的编码器累计脉冲
	static int32_t diPulse_GoHome_FiberMove=0;//回零运动累计脉冲
	static int32_t diPulseGoHome_Bak_FiberMove=0;
	static uint32_t dwEncRdCnt_Pre=0;//上个周期的编码器采样计数

	//一圈的距离 一圈的脉冲@主站没给就按40mm 6000脉冲
	rDis1Cycle=i_pstStGlobalParam->rDistancePerCycle_FiberMove;
	if(rDis1Cycle<=0)
	{
		rDis1Cycle=40;
	}
	dwPulse1Cycle=i_pstStGlobalParam->uiPulsePerCycle_FiberMove;
	if(dwPulse1Cycle<=0)
	{
		dwPulse1Cycle=6000;
	}

	//(*获取状态字*)@到位且读完状态字之后编码器没动过才算空闲
	xMotorAlarm_In=KSGetDataBit(&i_pstStGlobalParam->wSts_FiberMove,0)||KSGetDataBit(&i_pstStGlobalParam->wSts_FiberMove,1);//过流或者过压
	xMotorIdle_In=KSGetDataBit(&i_pstStGlobalParam->wSts_FiberMove,2)&&!i_pstStGlobalParam->xEncMove_FiberMove;
	xMotorForLimit_In=KSGetDataBit(&i_pstStGlobalParam->wSts_FiberMove,4);//正限位
	xMotorRevLimit_In=KSGetDataBit(&i_pstStGlobalParam->wSts_FiberMove,5);//负限位
	//状态字:行走电机运动中 回零完成 正限位有效
	KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,!xMotorIdle_In,0);
	KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,i_pstStGlobalParam->wHomeCmd_FiberMove==HOMECMD_DONE,5);
	KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,xMotorForLimit_In,7);
	//发送到主站的报警标志
	i_pstStGlobalParam->wAlarm_FiberMove=xMotorAlarm_In;

	//@AI 2026.12.17.105100//xi.hy.AI//伺服上下使能慢半秒:使能跟随脱机开关改成每圈做,不再等300ms节拍
	//闲着时伺服使能跟随脱机开关
	if(iCtlSts==0)
	{
		i_pstStGlobalParam->wEn_FiberMove=!KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,7);
	}

	//计算光纤实时位置@每来一个编码器采样总计一次
	if(i_pstStGlobalParam->dwEncRdCnt_FiberMove!=dwEncRdCnt_Pre)
	{
		if(dwEncRdCnt_Pre!=0)//首个采样只记基准不累计
		{
			//原始变化量
			diDelta=(int16_t)(i_pstStGlobalParam->wEncPos_FiberMove-wPulse_Bak_FiberMove);
			//处理过圈
			if(diDelta>2000)
			{
				diDelta=diDelta-4000;
			}
			else
			{
				if(diDelta<-2000)
				{
					diDelta=diDelta+4000;
				}
			}
			//累计脉冲
			diPulse_FiberMove=diPulse_FiberMove+diDelta;
		}
		dwEncRdCnt_Pre=i_pstStGlobalParam->dwEncRdCnt_FiberMove;
		//记录上个周期值
		wPulse_Bak_FiberMove=i_pstStGlobalParam->wEncPos_FiberMove;
	}
	//计算当前位置@闭环用编码器累计 不取反@开环用脉冲总数 取反同人机
	if(KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,3))
	{
		i_pstStGlobalParam->rPosCur_FiberMove=(float)(diPulse_FiberMove-diPulseHomeZero_FiberMove)*rDis1Cycle/4000;
	}
	else
	{
		//高16位和低16位拼成有符号32位
		diPosTotal=(int32_t)(((uint32_t)i_pstStGlobalParam->wEncPosOpenLoop_H_FiberMove<<16)|i_pstStGlobalParam->wEncPosOpenLoop_L_FiberMove);
		i_pstStGlobalParam->rPosCur_FiberMove=(float)diPosTotal*rDis1Cycle/(float)dwPulse1Cycle*-1;
	}
	//人机显示位置:整数mm
	rPosHmi=i_pstStGlobalParam->rPosCur_FiberMove;
	if(rPosHmi>32767)
	{
		rPosHmi=32767;
	}
	else
	{
		if(rPosHmi<-32768)
		{
			rPosHmi=-32768;
		}
	}
	i_pstStGlobalParam->iPosCurHmi_FiberMove=(int16_t)KS_ROUND_S(rPosHmi);

	//光纤行走处理@300ms一次
	if(*i_puiTime_FiberMove<gc_Time_FiberMove)
	{
		return;
	}
	*i_puiTime_FiberMove=0;

	//人机按钮@人机链路断了左右移按松开算
	xFiberMoveLeft=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0)&&i_xHmiLinkOk;
	xFiberMoveRight=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,1)&&i_xHmiLinkOk;
	xFiberMoveDisBtn_Local=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,2)||xFiberMoveDisBtn_Ret;
	xGoHomeForBtn=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,3);
	xGoHomeRevBtn=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,4);
	xStopFiberMoveBtn=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,5);
	xDisableOffline_FiberMove=KSGetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,7);
	xBasePosDone=KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0);
	xBasePosLocating=KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,1);
	//获取运动方向,运动模式
	byRunDirection=i_pstStGlobalParam->wDirAndMode_FiberMove&0x00FF;//低8位方向
	byRunMode=(i_pstStGlobalParam->wDirAndMode_FiberMove>>8)&0x00FF;//高8位模式:0不运动 1连续运动 2定长运动 3正限位回零 4负限位回零
	xDir=1;//方向切换
	rMm2Pulse=(float)dwPulse1Cycle/rDis1Cycle;//一圈40mm 6000脉冲

	//组合动作逻辑
	byRunMode_Use=byRunMode;//主站通讯的模式
	//停止运动按钮
	if(xStopFiberMoveBtn)
	{
		xGoHomeForBtn=0;
		xGoHomeRevBtn=0;
		xFiberMoveDisBtn_Local=0;
		xFiberMoveLeft=0;
		xFiberMoveRight=0;
		xStopFiberMoveBtn=0;
		xStartGoHome_FiberMove=0;
		byFlag_HomeToDisRun=0;//回零后的返回也取消
		//强制停机
		if(!xMotorIdle_In)//处于运动中就停止
		{
			i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_STOP;
		}
	}

	//回零处理
	if(xGoHomeForBtn)//正向回零
	{
		byRunMode_Use=3;
	}
	else if(xGoHomeRevBtn)//反向回零
	{
		byRunMode_Use=4;
	}
	//定长运动优先于左右走的速度运动
	if(xFiberMoveDisBtn_Local)
	{
		byRunMode_Use=2;//定长运动
	}
	else if(xFiberMoveLeft||xFiberMoveRight)
	{
		byRunMode_Use=1;//速度模式
	}
	xMoveEn=byRunMode_Use!=0;//运动使能
	//@AI 2026.12.17.105100//xi.hy.AI//运动请求的强制使能挪到下面进入操作态那里
	if(byRunMode_Use==1)//连续运动
	{
		byMoveType=1;
	}
	else if(byRunMode_Use==2)//定长运动
	{
		byMoveType=0;
	}
	else if(byRunMode_Use==3)//正限位回零
	{
		byMoveType=2;
	}
	else if(byRunMode_Use==4)//负限位回零
	{
		byMoveType=3;
	}

	//速度和位置
	rVel_Use=i_pstStGlobalParam->rVel_FiberMove;//mm/s
	if(rVel_Use==0)
	{
		rVel_Use=40;
	}
	//@AI 2026.12.16.170100//xi.hy.AI//定长距离每拍直读人机输入,回零距离只给回零后返回那一程用
	if(xFiberMoveDisBtn_Local)//定长
	{
		if(xFiberMoveDisBtn_Ret)//回零后返回位置:这一程用回零距离
		{
			rPos_Use=rDis_GoHome_FiberMove;//mm
		}
		else//人机输入的距离@每拍直接读
		{
			rPos_Use=i_pstStGlobalParam->rDistanceIn_FiberMove;//mm
		}
	}
	else if(xFiberMoveLeft)//左边速度模式移动
	{
		rVel_Use=rVel_Use*-1;//取反
	}
	else if(!xFiberMoveRight)//右走速度不变@都不是就是主站控制的数据
	{
		rPos_Use=i_pstStGlobalParam->rDistanceOut_FiberMove;//mm
		//方向处理 匹配主站逻辑
		if(byRunDirection==1)
		{
			if(rPos_Use>0)
			{
				rPos_Use=rPos_Use*-1;
			}
			//主站控制速度模式方向处理
			if(rVel_Use>0)
			{
				rVel_Use=rVel_Use*-1;
			}
		}
	}
	//伺服切换
	xExchangeServoSts=xDisableOffline_FiberMove;

	//(*运动逻辑*)
	if(xDir)
	{
		rPos_Use=rPos_Use*-1;
		rVel_Use=rVel_Use*-1;
	}
	rPos_Pulse=ABS(rPos_Use*rMm2Pulse);
	rVel_PPS=ABS(rVel_Use*rMm2Pulse);
	//速度模式的起始速度
	rVel_PPS_Cur=ABS(gc_VelStart_FiberMove*rMm2Pulse);

	if(iCtlSts==0)//(*闲着呢*)
	{
		//@AI 2026.12.17.105100//xi.hy.AI//有运动请求也能启动
		if(xMotorIdle_In && !xMotorAlarm_In && i_pstStGlobalParam->xLinkOk_FiberMove && (i_pstStGlobalParam->wEn_FiberMove||xMoveEn))//电机闲着 没报警 串口3链路通 已使能或有运动请求
		{
			if(xMoveEn)//需要运动
			{
				if(byMoveType==0)//定长方式
				{
					iCtlSts=1;//进入定长运动状态
					dwMovePulseCmd=(uint32_t)rPos_Pulse;
					dwVelCmd=(uint32_t)rVel_PPS;
				}
				else if(byMoveType==1)//速度模式
				{
					iCtlSts=2;//进入速度运动状态
					dwMovePulseCmd=0;
					dwVelCmd=(uint32_t)rVel_PPS_Cur;//写入一个起始速度
					iCount_ConstVel=0;
				}
				else if(byMoveType==2)//回正限位零点
				{
					iCtlSts=3;
				}
				else if(byMoveType==3)//回负限位零点
				{
					iCtlSts=4;
				}
				if(iCtlSts==3||iCtlSts==4)//回零:标志清除 回零距离从头累计
				{
					xStartGoHome_FiberMove=0;
					diPulse_GoHome_FiberMove=0;
				}
			}
		}
		else
		{
			//UR42断链或报警:有运动请求也走不起来 按超时报
			if(xMoveEn && (!i_pstStGlobalParam->xLinkOk_FiberMove||xMotorAlarm_In))
			{
				iCtlSts=777;
			}
			xFiberMoveDisBtn_Local=0;//没启动就清除吧 本地按钮
			xGoHomeRevBtn=0;
			xGoHomeForBtn=0;
		}
		//(*进入操作态*)
		if(iCtlSts!=0)
		{
			i_pstStGlobalParam->wEn_FiberMove=1;//@AI 2026.12.17.105100//xi.hy.AI//有运动请求就强制使能
			bySetParamCnt=1;
			byTimeOutCnt=0;
		}
	}
	else//(*进入运动流程了*)
	{
		if(!xMoveEn||xMotorAlarm_In)//取消使能了 报警了
		{
			if(!xMotorAlarm_In)
			{
				i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_STOP;
				iCtlSts=0;
				xStartGoHome_FiberMove=0;//运动被取消 回零标志跟着清
			}
		}
	}

	//输出@放在运动模式前面 否则速度位置更新前电机已经在运动了
	i_pstStGlobalParam->dwVelCmd_FiberMove=dwVelCmd;
	i_pstStGlobalParam->dwMovePulseCmd_FiberMove=dwMovePulseCmd;

	//(*定长运动状态*)
	if(iCtlSts==1)
	{
		//获取运动开始前的起始位置
		rPos_Start=i_pstStGlobalParam->rPosCur_FiberMove;
		if(bySetParamCnt>=gc_SetParamDelayNum_FiberMove)//等待参数写入后执行控制字写入
		{
			if(rPos_Use>0)
			{
				if(!xMotorForLimit_In)//未限位
				{
					i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_POSMOD_FOR;
					iCtlSts=10;//等待运动开始
				}
				else
				{
					iCtlSts=666;
				}
			}
			else if(rPos_Use<0)
			{
				if(!xMotorRevLimit_In)//未限位
				{
					i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_POSMOD_REV;
					iCtlSts=10;//等待运动开始
				}
				else
				{
					iCtlSts=666;
				}
			}
			else
			{
				iCtlSts=666;//进入完成状态
			}
		}
		else
		{
			bySetParamCnt=bySetParamCnt+1;
		}
	}
	else if(iCtlSts==10)//等待运动开始
	{
		if(!xMotorIdle_In)//开始运动了
		{
			iCtlSts=11;//等待结束
		}
		else
		{
			//距离到位也认为运动结束
			rDisRun_Act=ABS(i_pstStGlobalParam->rPosCur_FiberMove-rPos_Start);//本次实际运动的距离
			rDisRun_Tar=ABS(rPos_Use)-0.5;//本次应该运动的距离
			if(rDisRun_Act>=rDisRun_Tar)
			{
				iCtlSts=666;//运动完成
			}
			else
			{
				byTimeOutCnt=byTimeOutCnt+1;
				if(byTimeOutCnt>gc_TimeOutNum_FiberMove)
				{
					iCtlSts=777;//运动超时
				}
			}
		}
	}
	if(iCtlSts==11)
	{
		if(xMotorIdle_In)//运动结束了
		{
			iCtlSts=666;//运动完成
		}
	}

	//(*速度运动状态*)
	if(iCtlSts==2)
	{
		if(bySetParamCnt>=gc_SetParamDelayNum_FiberMove)//等待参数写入后执行控制字写入
		{
			if(rVel_Use>0)
			{
				if(!xMotorForLimit_In)//未限位
				{
					i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_VELMOD_FOR;
					iCtlSts=20;//等待运动开始
				}
				else
				{
					iCtlSts=666;
				}
			}
			else if(rVel_Use<0)
			{
				if(!xMotorRevLimit_In)//未限位
				{
					i_pstStGlobalParam->wMoveCmd_FiberMove=MOVECMD_VELMOD_REV;
					iCtlSts=20;//等待运动开始
				}
				else
				{
					iCtlSts=666;
				}
			}
			else
			{
				iCtlSts=666;//进入完成状态
			}
		}
		else
		{
			bySetParamCnt=bySetParamCnt+1;
		}
	}
	else if(iCtlSts==20)//等待运动开始
	{
		if(!xMotorIdle_In)//开始运动了
		{
			iCtlSts=21;//等待结束
		}
		else
		{
			byTimeOutCnt=byTimeOutCnt+1;
			if(byTimeOutCnt>gc_TimeOutNum_FiberMove)
			{
				iCtlSts=777;//运动超时
			}
		}
	}
	if(iCtlSts==21)
	{
		//速度规划@策略周期300ms@匀速一段距离后直接使用最大速度
		if((float)iCount_ConstVel>=gc_DisConstVel_FiberMove*1000/gc_VelStart_FiberMove/300)
		{
			rAcc=rVel_PPS*300/gc_TimeAcc_FiberMove;
			dwVelCmd=(uint32_t)(dwVelCmd+rAcc);
			if(dwVelCmd>rVel_PPS)
			{
				dwVelCmd=(uint32_t)rVel_PPS;
			}
		}
		else
		{
			iCount_ConstVel=iCount_ConstVel+1;
		}
		if(xMotorIdle_In)//运动结束了
		{
			iCtlSts=666;//运动完成
		}
	}

	//(*正限位回零运动状态*)
	//(*负限位回零运动状态*)
	if(iCtlSts==3||iCtlSts==4)//需要回零
	{
		if(xStartGoHome_FiberMove==0)
		{
			xStartGoHome_FiberMove=1;//开始回零
		}
		else
		{
			if(iCtlSts==3)
			{
				i_pstStGlobalParam->wHomeCmd_FiberMove=HOMECMD_FORLIMIT;
			}
			else
			{
				i_pstStGlobalParam->wHomeCmd_FiberMove=HOMECMD_REVLIMIT;
			}
			iCtlSts=30;//等待运动开始
		}
	}
	else if(iCtlSts==30)//等待运动开始
	{
		if(!xMotorIdle_In)//开始运动了
		{
			iCtlSts=31;//等待结束
		}
		else
		{
			byTimeOutCnt=byTimeOutCnt+1;
			if(byTimeOutCnt>gc_TimeOutNum_FiberMove)
			{
				iCtlSts=777;//运动超时
			}
		}
	}
	if(iCtlSts==31)
	{
		if(xMotorIdle_In)//运动结束了
		{
			//记下零点@位置从这算
			diPulseHomeZero_FiberMove=diPulse_FiberMove;
			iCtlSts=666;//运动完成
		}
	}

	if(iCtlSts==666||iCtlSts==777)
	{
		xFiberMoveDisBtn_Local=0;
		xGoHomeRevBtn=0;
		xGoHomeForBtn=0;
		//回零状态中
		if(xStartGoHome_FiberMove==1)
		{
			//回零完成才返回位置(超时不返回) 非行走调试模式 回零后返回位置开关打开
			if(iCtlSts==666 && !KSGetDataBit(&i_pstStGlobalParam->wState_FiberMove,10) && KSGetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,2))
			{
				byFlag_HomeToDisRun=5;//回零后返回位置@倒数5个周期再执行
			}
			xStartGoHome_FiberMove=0;
		}
	}

	if(xStartGoHome_FiberMove||byFlag_HomeToDisRun!=0)//回零期间和返回前5个周期一直累计
	{
		//原始变化量
		diDelta=diPulse_FiberMove-diPulseGoHome_Bak_FiberMove;
		//累计脉冲
		diPulse_GoHome_FiberMove=diPulse_GoHome_FiberMove+diDelta;
		//换算成距离
		rDis_GoHome_FiberMove=ABS(diPulse_GoHome_FiberMove)*rDis1Cycle/4000;
	}
	else
	{
		diPulse_GoHome_FiberMove=0;
	}
	//记录上一次的值
	diPulseGoHome_Bak_FiberMove=diPulse_FiberMove;
	//回零累计的距离发给人机@mm*10
	i_pstStGlobalParam->iHomeDis_FiberMove=(int16_t)KS_ROUND_S(rDis_GoHome_FiberMove*10);

	//回零完成后返回回零前的物理位置
	if(byFlag_HomeToDisRun!=0)//需要回到记录值的位置
	{
		if(byFlag_HomeToDisRun!=1)//延时标志
		{
			byFlag_HomeToDisRun=byFlag_HomeToDisRun-1;
		}
		else
		{
			//在返回原位置前向主站发送基准位置
			if(xBasePosDone==1)
			{
				i_pstStGlobalParam->rFiberMoveBasePosFromSlave=rDis_GoHome_FiberMove;
				KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,1,1);
				xBasePosDone=0;
				xBasePosLocating=0;
			}
			//计算本次回零运动的距离
			if(iCtlSts==0)//空闲时处理回零后的运动
			{
				xFiberMoveDisBtn_Local=1;//自己按一下定长键@距离用上面的回零距离,人机输入的距离不动
				xFiberMoveDisBtn_Ret=1;//这一下不是人机按的
				byFlag_HomeToDisRun=0;
			}
		}
	}

	//@AI 2026.12.17.105100//xi.hy.AI//闲着时的使能跟随挪到函数前面每圈做,这里只留运动中不许脱机
	//(*切换伺服状态*)
	if(iCtlSts!=0)
	{
		if(xExchangeServoSts==1)//运动中不许脱机
		{
			xDisableOffline_FiberMove=0;
			xExchangeServoSts=0;
		}
	}

	//逻辑清掉的按钮位写回人机@只清不置
	if(!xFiberMoveLeft)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,0);
	}
	if(!xFiberMoveRight)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,1);
	}
	if(!xFiberMoveDisBtn_Local)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,2);
	}
	if(!xGoHomeForBtn)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,3);
	}
	if(!xGoHomeRevBtn)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,4);
	}
	if(!xStopFiberMoveBtn)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,5);
	}
	if(!xDisableOffline_FiberMove)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn_FiberMove,0,7);
	}
	if(!xBasePosDone)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0,0);
	}
	if(!xBasePosLocating)
	{
		KSSetDataBit(&i_pstStGlobalParam->wBtn2_FiberMove,0,1);
	}
	if(!xFiberMoveDisBtn_Local)
	{
		xFiberMoveDisBtn_Ret=0;//定长结束或被清掉@返回标志跟着清
	}
	//行走状态
	i_pstStGlobalParam->iStsSlave_FiberMove=iCtlSts;
}

#endif
