/*
 * app.c
 *
 * 火眼系统F4/H5共享业务层，从原F4 main.c机械迁移。
 */

#include "app.h"
#include "bsp.h"/*@AI 2026.10.10/共享业务按目标获得HAL基础类型 */
#include "sys.h"
#include "led.h"
#include "KesaiAPI.h"
#include "comm.h"
#include "base.h" /* 基本结构 */
#include "bsp_iap_guard.h"/*@AI liu.yt.AI/2026.10.16.101500/查询升级芯片不匹配错误 */
#include "stdio.h"
#include "stdafx.h"
#include "modbus485.h"
#include "KS_FB_ProSample.h"/* 采样处理及计算误�??? */
#include "ks_fb_prosample_v2.h"
#include "KS_FB_RoundSample.h"/*粗采样处理及显示处理*/
#include "KS_FB_DACOutCtl.h"/*光纤电眼DAC输出*/
#include "KS_FB_OffsetLightAuto.h"
#include "calcerr.h"
#include "calcbase.h"
/* 2024.02.01.110058 同步 liu.yt */
#include "StRingNet.h"  /* 2024.1.18.153154/han.dp/+ */
#include "StFileOp.h"
#include "bin_upgrade.h"
#include "KS_FB_VISU.h"
//2025.7.25.155612+
#include "ks_somefunc.h"
//全自动套印色标检测(总开关USE_MARK_DETECTION在markDetection.h,F4默认0整体不编译,H5默认1;
//include必须无条件保留——宏定义在头文件内,若此处也加#if会把宏锁死在未定义(恒0),启用失效)
//|全自动套印封编译宏(为置信度腾F4 FLASH) 2026.12.07
#include "markDetection.h"
#include "ks_dwt_time.h"/*DWT耗时测量: 误差检测链路(精采样标志=1→误差产出)@纯头文件无需改工程|自F4&H5_using合并 2026.12.8*/
#if BSP_CPU_H5
#include "usart3_comm.h"/*@AI 2026.11.04.095820//xi.hy.AI//串口3(USART3)同步:UR42光纤行走485主站模块(moonboxpro平移,H5专属) */
#include "adc.h"/*@AI ADC1采样(仅H5): PC2/IN12(pt100)电压采样, 接口KS_Adc1Poll|liu.yt.AI/2026.12.7.150828(moonboxpro_H5平移)|自F4&H5_using合并 2026.12.8 */
#endif

/*@AI liu.yt.AI/2026.10.13.101530/按基准恢复采样架构开关：1=V2，0=旧版。 */
#define USE_PROSAMPLE_V2  0

/* ==================== 共享软件计时器 ==================== */
/*@AI 2026.10.10/TIM3中断写、主循环读，全部volatile防轮询值被缓存 */
static volatile uint16_t g_wCount_CaseBase;
static volatile uint16_t g_wCount_FeedDog;
static volatile uint16_t g_wCount_Comm;
static volatile uint32_t g_dwTimeCount_10ms;
static volatile uint16_t g_uiDelayTime_Init;
static volatile uint16_t g_uiTime_DigitalTubes;
static volatile uint16_t g_uiTime_OffsetAutoCtl;
static volatile uint16_t g_uiTime_xBaseDone_OffsetAutoCtl;
static volatile uint32_t g_dwRemainTime_OffsetCtl;
#if BSP_CPU_H5
static volatile BYTE g_xAdc1SampleTick = 0;/* @AI ADC1采样10ms节拍标志(仅H5): App_OnTick10ms(TIM3中断)
											每10ms置1, 主循环消费清0后执行ADC采样链; volatile跨流(TIM3写主循环读写)|自F4&H5_using合并 2026.12.8 */
#endif

/* ==================== DWT耗时测量全局变量(加到Live Expressions观察) ==================== */
/*@测量区间: 精采样标志位==1起始→KS_FB_ProSample返回(误差已产出)终止|见ks_dwt_time.h@2026.12.8|自F4&H5_using合并 2026.12.8 */
volatile uint32_t g_uiCalcErr_StartCyc = 0;//起点CYCCNT快照|调试用
volatile uint32_t g_uiCalcErr_Cyc = 0;//最近一次耗时|DWT周期数(cycles/100=ms@100MHz可手算对拍)
volatile float g_rCalcErr_ms = 0;//最近一次耗时ms|主观察变量
volatile float g_rCalcErr_MaxMs = 0;//历史最大耗时ms
volatile float g_rCalcErr_MinMs = 0;//历史最小耗时ms|首次测量后有效
volatile uint32_t g_uiCalcErr_Count = 0;//累计测量次数(配合判断live watch是否在刷新)
volatile uint8_t g_byCalcErr_DwtInited = 0;//DWT初始化完成标志
volatile uint8_t g_byCalcErr_DwtFail = 0;//DWT自检失败标志|1=CYCCNT不走字, 测量值不可信

/* ==================== 原main.c业务全局对象 ==================== */

extern uint32_t g_dwRoundSampleThreshold;/* 主站接收到的粗采样阈值 */
StRxpacketInfo G_pStRxpacketInfo;/* 环网中断到业务层的接收包对象 */
//移动到全局
StGlobalParam stStGlobalParam;								//整机参数
StParam_PDU_Dn	stStParam_PDU_Dn;							//通讯数据|Dn
StParam_PDU_Up	stStParam_PDU_Up;							//通讯数据|UP
StSyncWithServerOut stStSyncWithServerOut;									/* 通讯相关变量 */
StPdu_Dn_91 stStPdu_Dn_91;
StPdu_Dn_92 stStPdu_Dn_92;
StPdu_Dn_93 stStPdu_Dn_93;
StPdu_Dn_94 stStPdu_Dn_94;
StPdu_Dn_95 stStPdu_Dn_95;

// 2025.8.01.101515|wei.n|+
StParam_Mailbox stStParam_Mailbox_Input;
StParam_Mailbox stStParam_Mailbox_Output;
StPdu_Up_05 stStPdu_Up_05;


//2026.12.7.141459 同步|自F4&H5_using合并 2026.12.8
//解析arm宏定义版本为ringnet 版本结构体格式
StVersion KS_ArmVerStr2RingNetVerStr()
{
	uint32_t dwVersion = DWVERSION,dwtmp = 0;
	uint16_t uiYear = 2000 , uiMonthDay = 0;//应该活不到2100年！哈哈，就不管了！
	StVersion stRingNetVersion;
	dwtmp =  dwVersion / 100;//处理个位和十位
	dwtmp =  dwtmp % 1000000;//取后6位

	uiYear += dwtmp / 10000;//年
	uiMonthDay = dwtmp % 10000;//月日

	stRingNetVersion.usDeviceMesg = 0xFFFF;//写成非法值
	stRingNetVersion.usVersion = 0xFFFF;//写成非法值
	stRingNetVersion.usYear = DEC2BCD16(uiYear);
	stRingNetVersion.usMonthDay = DEC2BCD16(uiMonthDay);
	stRingNetVersion.usAddInfA = 0;
	stRingNetVersion.usAddInfB = 0;

	return stRingNetVersion;
}


#if KS_USE_OFFSET_LIGHT_AUTO
/* 仅在主循环调用。旧自调执行期间 bit4/9 任一置位均优先让出控制权。 */
uint32_t App_OLA_Tick(void) { return g_dwTimeCount_10ms; }

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
static uint8_t App_OLA_Process(uint8_t online)
{
    static uint8_t wasEnabled;
    if (!g_byOLA_Enable && !wasEnabled && !g_byOLA_Command) return 0;
    wasEnabled = g_byOLA_Enable;
    StGlobalParam *p = &stStGlobalParam;
    KS_OLA_ControlInput in = {0};
    KS_OLA_ControlOutput out;
    in.now = g_dwTimeCount_10ms;
    in.online = online;
    in.smallSignalMask = KS_SMALL_SIGNAL_MASK(p->dwFlag_Ctl);
    in.legacyBusy = (p->uiSomeCtlBit_RW & ((1u<<4)|(1u<<9))) != 0;
    in.offset[0] = p->rOffset_T1;
    in.offset[1] = p->rOffset_T2;
    in.light[0] = p->rSource_Light_T1;
    in.light[1] = p->rSource_Light_T2;
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_Selection *s = &in.selection[ch];
        s->device = p->xFlag_SlaveUseCmm_Pro;
        s->rgb = GET_CUR_CHANNEL_RGB(p->bySignalSelect, ch+1);
        s->bipolar = (p->dwFlag_Ctl >> 9) & 1u;
        s->width = p->iGateWidthFnPt;
        s->total = p->iGateWidthFinePt_Act;
        s->start = p->iGateSa;
        s->gateCount = 1;
        if (p->xFlag_Gate_Double) {
            s->secondStart = p->iGateSaEx;
            s->gateCount = 0;
            if ((p->dwFlag_Sts & ((1u<<12)|(1u<<9))) &&
                (p->byMarkArrangeModal==MARK_ARRANGE_VFOR || p->byMarkArrangeModal==MARK_ARRANGE_VREV)) {
                s->gateCount = 2;
                s->gate = p->byMarkArrangeModal==MARK_ARRANGE_VFOR ? 1-ch : ch;
            }
        }
        /* 第二阶段只使用当前套色链算出的门内特征。V2 未接入，门内基线至少需 250 点。 */
        if (USE_PROSAMPLE_V2 || p->byArcFineSampleType || s->total<=0 ||
            ((p->dwFlag_Ctl & (1u<<1)) && s->width<250) ||
            (unsigned)s->width > sizeof(((StSignalParsingGroupDetail *)0)->auiFSampData_Filtered[0])/sizeof(uint16_t) ||
            (unsigned)s->total>sizeof p->auiFSDataT1 / sizeof p->auiFSDataT1[0]) s->gateCount=0;
        s->reverse = ((p->dwFlag_Ctl >> ((s->gate ? 11 : 2)+ch)) & 1u) ^ !s->device;
    }
    KS_OLA_Process(&in,&out);
    if (out.action[0]==OLA_OFFSET) p->rOffset_T1=out.volts[0];
    if (out.action[0]==OLA_LIGHT)  p->rSource_Light_T1=out.volts[0];
    if (out.action[1]==OLA_OFFSET) p->rOffset_T2=out.volts[1];
    if (out.action[1]==OLA_LIGHT)  p->rSource_Light_T2=out.volts[1];
    return out.owned;
}
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
#endif

/*@AI 2026.10.10/10ms计时入口：只递增计数，保持原TIM3中断节拍 */
void App_OnTick10ms(void)
{
	g_wCount_CaseBase = g_wCount_CaseBase + 1;
	g_wCount_FeedDog = g_wCount_FeedDog + 1;
	g_wCount_Comm = g_wCount_Comm + 1;
	g_dwTimeCount_10ms = g_dwTimeCount_10ms + 1;
	g_uiDelayTime_Init += 10;
	g_uiCycleCommTimer = g_uiCycleCommTimer + 10;
	g_uiTimeOutTimer += 10;
	g_uiPollTimer += 10;
	g_uiTime_DigitalTubes = g_uiTime_DigitalTubes + 10;
	g_uiTime_OffsetAutoCtl += 10;
	g_uiTime_xBaseDone_OffsetAutoCtl += 10;
	g_dwRemainTime_OffsetCtl += 10;
#if BSP_CPU_H5
	g_wUsart3CommTimer += 10;/*@AI 2026.11.04.095820//xi.hy.AI//串口3 Modbus轮询计时(TIM3节拍,moonboxpro平移) */
	g_wUsart3TimeoutTimer += 10;/*@AI 2026.11.04.095820//xi.hy.AI//串口3 Modbus帧应答超时计时 */
	g_xAdc1SampleTick = 1;/* @AI ADC1采样节拍: 每10ms置1, 主循环消费(执行节奏门控, 不快于10ms)|自F4&H5_using合并 2026.12.8 */
#endif
}

/*@AI 2026.10.10/EXTI包入口：目标层清完芯片标志后只执行业务线程 */
void App_OnExtiPacket(uint16_t i_usPin)
{
	(void)i_usPin;
	RingNetRxPacketThread(&G_pStRxpacketInfo);
}

/*@AI 2026.11.19.153000//xi.hy.AI//整机本地参数上电默认值, 后续新增默认值都放本函数 */
void KS_InitDefaultParam(StGlobalParam* i_pstStGlobalParam)
{
	i_pstStGlobalParam->wFiberBtn2_FiberMove = 0x000Cu;//回零后返回位置/闭环位置功能上电默认打开
}

/*@AI 2026.10.10/火眼共享主循环：目标层完成时钟/外设/FPGA初始化后调用 */
void App_Run(void)
{
	//�??部变量定�??
	uint16_t wtmp;
 	int16_t iRtnRdID = 0;
	static uint8_t byStationId=240;  //站号获取
	static uint16_t wArmResetCountAdr=0x500;					/* 看门狗复位计数地�???? */
	static uint16_t wArmResetCount;								/* 看门狗复位计�???? */
	static uint16_t wFeedDogAdr=0x054;							/* 喂狗地址*/
	static uint16_t wFeedDog=0x5555;							/* 喂狗�????*/
	uint8_t*	pbyRoundData1;									/*粗采样第�???路信号地�???*/
	uint8_t*	pbyRoundData2;									/*粗采样第二路信号地址*/
	uint8_t*	pbyRoundData3;									/*粗采样第�???路信号地�???*/
	uint8_t*	pbyRoundData4;									/*粗采样第二路信号地址*/
	uint8_t*	pbyRoundData5;									/*粗采样第�???路信号地�???*/
	uint8_t*	pbyRoundData6;									/*粗采样第二路信号地址*/
	int16_t iRoundSampleFlag;									/* 实际粗采样数据采集到�?????? */
	//static uint8_t bySignal10VCoef=0;								//±10V光电眼IO控制
	//uint8_t bySample_Interval=5;									//采样间隔-放大�?2，不放大5
	static float alrBase[2]={0};									/*两路波形的基�??? */
	uint8_t* pbyFineData2;										/* 粗采样第二路信号地址 */
	uint8_t* pbyFineData1;										/* 粗采样第�???路信号地�??? */
	static float alrBase_Fs[2]={0};									/* 精采样计算基�??? */
	static uint8_t byFineSampleSaveFlag={0};						/* 主站下发的保存采样按�???*/
	int16_t iFineSampleFlag=0;									/* 实际精采样数据采集到�??? */
	int16_t aiError_V[40] = {0};
	int16_t aiError_H[40] = {0};
	static uint8_t byFlag_SingleMode=0;

	static int16_t aiFineSample_Data[9]={0};						/* 通讯给主站的波形细节 */
	//static uint8_t byOK_PosConfirmed=0;							/* 单标记位置确�??? */
	uint8_t byOK_FromMaster=0;										/*控制返回哪一路精采样*/
	static float alrThreshold[2]={0};										/* 采样显示�???�??? */
	int32_t diFineSampleStart=0;
	uint8_t byFlag_Timeouts_Sync=0;								//主从通讯超时标志
	static uint8_t bySignalSelect_Pre;
	bySignalSelect_Pre = stStGlobalParam.bySignalSelect +1 ;//上电后写入一次
	static uint32_t dwTIMEOUTS_COMM_SYNC=600;								//主从通讯超时时间，3s
	//2025.8.9.091342+ by Liu.yt
	uint8_t xCalcBaseLine = FALSE;
	uint8_t xUpdateRsData_Hmi = FALSE;//更新界面粗采样数据标志
	uint8_t xDealRsData = FALSE;
	uint8 byRoundId = 0;//粗采样轮询id
	uint8_t bySignalSelect_Cur = 0;//当前轮询RGB通道
	uint8_t byChannel_T1T2_Cur = 0;//当前轮询T1 T2通道
	uint8_t xDealRsDataDne = FALSE;
	static uint16_t ChangeRGBAdr = 0x5040;							//切换RGB通道的地址
	uint16_t uiValue_RGB = 0;
	uint8 xFlag_CopyFromMaster = FALSE;
//	stStGlobalParam.xFlag_CoarseMove_Triggered = 0;
//	stStGlobalParam.xFlag_StartStateMachine = 0;
	//static uint8_t last_manu_adjust_state = 0;
	//2025.7.25.162924|wei.n|+
	//在20ms周期任务中执行@2025.6.11.124050+
	//油墨槽脉冲输出控制变量定义
	//uint8_t xPulseCtlEn = FALSE;//脉冲控制使能
	//uint8_t xPulseOutEn_Act = FALSE;//脉冲输出使能了
	//uint8_t xMoveDir_Act = FALSE;//运动方向
	//uint8_t xPulseCtlMode_Act = FALSE;//脉冲控制模式
	//uint8_t xVelMod_Run_Act = FALSE;//速度模式,速度使能标志
	//float rVelMod_Vel_Act = 0;//速度模式下的速度
	//uint16_t wPosMod_Pulse_Act = 0;//位置模式下实际的脉冲数
	//uint16_t wPulse_1r = 0;//1圈的脉冲数
	//uint16_t wTmp = 0;
	//DINT diThisMovePluse = 0;//2025.6.11.232404 本次运动的距离
	//Lp_StInkGrooveCtl pstStInkGrooveCtl = 0;

	// 2025.8.01.104432|wei.n|+
	uint8_t xFlag_Master_Change = 0;
	uint8_t byNum_Pdu = 0;
	uint8_t byNum_Pdu_Up  = 0;
	//uint8_t wFlag_ReCfgSampleParam = 0;
	uint32_t dwFlags_Comm_Done;
	int32_t diArgumentToXW;
	StSampleParam stStSampleParam;
	static uint8_t xFlag_ResetCfg;
	static uint8_t byCount_SamCfg;
	static uint8_t byPreIndex;

 // HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_2);/* 设置系统中断优先级分�???2 */
//  MX_LED_Init();									 /* LED初始�??? */
  wtmp = 0;

  while(byStationId<1 || byStationId>=240)				/* 站号读取成功 */
  {
	  if(g_uiDelayTime_Init >= 1000)//超过1s后执行 EEROM启动有点慢 临时处理@针对月光宝盒\月光宝盒pro|2025.7.25.160355
	  {
		 // g_uiDelayTime_Init = 1000;//防止溢出
		  iRtnRdID= GT_RN_GetLocalID(&byStationId);
		  if(iRtnRdID==0);
	  }

  }

  while( (wtmp & 0x4000) == 0x0000)					/* 读取主站DSP启动标志 */
  {
	  if(GT_RN_MailRdMultReg(2, &wtmp, 1, 1, 0))
	  {
		  wtmp = 0;
	  }
	  /* 从站等待主站响应过程中，�????直喂�????*/
	  GT_RN_WriteFPGA(wFeedDogAdr, &wFeedDog);
  }

  //用于看门狗计�???
  GT_RN_ReadFPGA(wArmResetCountAdr,&wArmResetCount);							/* 从FPGA中先读出计数�??????? */
  wArmResetCount=wArmResetCount+1;
  GT_RN_WriteFPGA(wArmResetCountAdr,&wArmResetCount);							/* +1后再写入进去 */

  /*�???活本地采�???? */
  KS_InitSample(byStationId);
#if BSP_CPU_H5
  KS_Usart3Modbus_Init();/*@AI 2026.11.04.095820//xi.hy.AI//串口3通讯初始化:4区镜像轮询+TIM4发送延时定时器(moonboxpro平移) */
#endif
#if KS_USE_OFFSET_LIGHT_AUTO
  KS_OLA_Init();
#endif
  KS_InitDefaultParam(&stStGlobalParam);//整机本地参数上电默认值
//  StateMachine_Init(&stStGlobalParam);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

//

//  uint8_t last_flag_state = 1;          // 初始为常态1（匹配你的硬件）
//  bool is_waiting_sync_complete = false;// 标记：是否处于“用户按确认后，等待光纤移动完成”的状态
  while (1)
  {
//	  uint32_t testWr=8623;
//	  uint32_t testRd;
//	  iRtnRdID=GT_RN_DeviceLocalPcRamWr(&testWr,0,1);
//	  iRtnRdID=GT_RN_DeviceLocalPcRamRd(&testRd,0,1);
//	  iRtnRdID=GT_RN_DevicePcMailComRd(&testRd,0,0,1,0x5);
//	  iRtnRdID=GT_RN_DevicePcMailComWr(&testWr,0,0,1,0x1,0);
//	  iRtnRdID=GT_RN_UserPCWrNetFPGA(&testWr,0,0,1);
//	  iRtnRdID=GT_RN_UserPCRdLocalFPGA(&testRd,0,0,1);

	  //门内基线赋值
//	  uint8_t tempVal=KSGetDataBit(&stStGlobalParam.uiSomeCtlBit_RW,5);
//	  KSSetDataBit(&stStGlobalParam.dwFlag_Ctl,tempVal,1);
	  stStGlobalParam.byStationId= byStationId;
	  //2025.09.06.151737//xi.hy//数码管显示站号处理
	  KS_ShowId_DigitalTubes(byStationId,
			  	  	  	  	  &g_uiTime_DigitalTubes,
							  xFlag_CopyFromMaster,
							  IapGuard_GetChipIdError());/*@AI liu.yt.AI/2026.10.16.101500/芯片不匹配时站号500ms亮/500ms灭 */

	 // GT_RN_SetSenceDO((uint16_t)bySignal10VCoef);								/* ±10V光电眼两路IO控制 */

	  /* 主 ? 辑里面500ms喂一次狗 */
	  if(g_wCount_FeedDog>=gc_Count_FeedDogNum)
	  {
		  GT_RN_WriteFPGA(wFeedDogAdr, &wFeedDog);
		  g_wCount_FeedDog=0;
	  }

	  //
/*------------------------------------------------------------------粗采样处理Start--------------------------------------------------------------------------------------*/
	  //读取粗采样数据有效标 ?
	  //2025.12.22.144653|增加月光宝盒粗采样处理，选择月光宝盒时/强制为T1/T2的R通道，只处理前两路波形
	  //2025.12.30.85156
	  stStGlobalParam.xFlag_SlaveUseCmm_Pro= GetBit_DWORD(stStGlobalParam.dwFlag_Ctl,28);//2026.1.16.134804//从站标准，由主站控制
	  G_pStRxpacketInfo.slaveModuleType= stStGlobalParam.xFlag_SlaveUseCmm_Pro;//2025.12.30.110647 将从站类型以全局结构体形式传入采样线程 || shi.jw
	  if(stStGlobalParam.xFlag_SlaveUseCmm_Pro)//月光宝盒PRO时不需要强制
	  {;}
	  else
	  {
		  //2026.07.20.111607
		  stStGlobalParam.bySignalSelect= 0x0;//只处理R通道的采样包括后面的通讯也是

	  }
	  GT_RN_SampleGetRoundData((void**)&pbyRoundData1, (void**)&pbyRoundData2, (void**)&pbyRoundData3, (void**)&pbyRoundData4, (void**)&pbyRoundData5, (void**)&pbyRoundData6, &iRoundSampleFlag);
	  //粗采样处理
	  /*
	   * 1.计算基线
	   * 2.处理HMI曲线显示
	   * */
	  if(iRoundSampleFlag==1 && !xDealRsData)//2025.09.02.121249 增加处理粗采样标志无效时再次进入
	  {
		stStGlobalParam.uiRSampleCounter +=1;
		iRoundSampleFlag = 0;
		//xUpdateRsData_Hmi = TRUE;//更新粗采样界面数据
		xDealRsData = TRUE;//处理粗采样数据@2025.8.6.183048+

		  //粗采样数据处理@计算基线+抽点输出
		 //xCalcBaseLine =FALSE;
		  if(g_wCount_CaseBase>=gc_Count_CalcBaseNum)
		  {
			  xCalcBaseLine = TRUE;
			  g_wCount_CaseBase = 0;//重新计时
		  }
#if KS_USE_OFFSET_LIGHT_AUTO
          /* 粗调期间每圈复用原有 T1/T2 基线计算，保留常规刷新计时。 */
          if (KS_OLA_NeedsRoundBaseline()) xCalcBaseLine = TRUE;
#endif
//2026.1.16.134006
			if(stStGlobalParam.xFlag_SlaveUseCmm_Pro)//PRO
			{
				;
			}
			else//2026.01.12.105816//宝盒
			{
				memcpy(pbyRoundData1,pbyRoundData6,MAX_ROUND_POINT);
				memcpy(pbyRoundData3,pbyRoundData6,MAX_ROUND_POINT);

				memcpy(pbyRoundData2,pbyRoundData5,MAX_ROUND_POINT);
				memcpy(pbyRoundData4,pbyRoundData5,MAX_ROUND_POINT);
			}


//
//		  KsGetSampleInf(&stStGlobalParam,
//				  	  xCalcBaseLine,//计算基线使能
//						alrBase_Fs,					//精采样基线
//						pbyRoundData1,				//粗采样T1_R起始地址
//						pbyRoundData2,				//粗采样T2_R起始地址
//						pbyRoundData3,				//粗采样T1_G起始地址
//						pbyRoundData4,				//粗采样T2_G起始地址
//						pbyRoundData5,				//粗采样T1_B起始地址
//						pbyRoundData6);				//粗采样T2_B起始地址)

	  }

	  //全自动套印代码
	  //USE_MARK_DETECTION=0(F4)时调用点一并编译剔除(模块零RAM/Flash,见markDetection.h
	  //开关说明——F4的app区FLASH 128K放不下本模块+置信度,H5默认1保留功能)
	  //|全自动套印封编译宏(为置信度腾F4 FLASH) 2026.12.07
#if USE_MARK_DETECTION
	  KsAutoFindSignal(pbyRoundData1,				//粗采样T1_R起始地址
			pbyRoundData2,				//粗采样T2_R起始地址
			pbyRoundData3,				//粗采样T1_G起始地址
			pbyRoundData4,				//粗采样T2_G起始地址
			pbyRoundData5,				//粗采样T1_B起始地址
			pbyRoundData6,				//粗采样T2_B起始地址
			stStGlobalParam.xFlag_AutoAdj_En,
			&stStGlobalParam,
			xDealRsData
			);
#endif

	  //V2一个周期只处理一路@减小循环次数@单次4-5ms
	  KsGetSampleInf_V2(&xDealRsData,//轮询处理完后复位
					  &stStGlobalParam,
					 // &stStAxisParam,
					&xCalcBaseLine,//计算基线使能
					alrBase_Fs,					//精采样基线
					pbyRoundData1,					//粗采样T1_R起始地址
					pbyRoundData2,				//粗采样T2_R起始地址
					pbyRoundData3,				//粗采样T1_G起始地址
					pbyRoundData4,				//粗采样T2_G起始地址
					pbyRoundData5,				//粗采样T1_B起始地址
					pbyRoundData6,				//粗采样T2_B起始地址)
					&byRoundId,//轮询的id
					&bySignalSelect_Cur,//当前轮询RGB通道
					&byChannel_T1T2_Cur,//当前轮询T1 T2通道
					&xDealRsDataDne);//粗采样处理完成了


#if KS_USE_OFFSET_LIGHT_AUTO
      /* KsGetSampleInf_V2 每拍处理一路，返回 1/2 时分别已完成当前 T1/T2。
       * wBaseLineVer 在不重算的圈也递增，只有 xCalcBaseLine 有效才使用本圈基线。 */
      if (xDealRsData) {
          static uint8_t t1Rgb, t1Bipolar;
          uint8_t bipolar=(stStGlobalParam.dwFlag_Ctl>>9)&1u;
          if (byRoundId==1) {
              t1Rgb=bySignalSelect_Cur;
              t1Bipolar=bipolar;
          } else if (byRoundId==2 && g_byOLA_Enable && t1Bipolar==bipolar &&
                     t1Rgb==GET_CUR_CHANNEL_RGB(stStGlobalParam.bySignalSelect,1)) {
              static uint32_t sequence;
              const uint8_t *rgb[] = {pbyRoundData1,pbyRoundData2,pbyRoundData3,
                                      pbyRoundData4,pbyRoundData5,pbyRoundData6};
              unsigned t2=bySignalSelect_Cur;
              KS_OLA_RoundInput frame = {
                  .now=g_dwTimeCount_10ms, .sequence=++sequence,
                  .samples={t1Rgb<3 ? rgb[2*t1Rgb] : NULL, t2<3 ? rgb[2*t2+1] : NULL},
                  .length=MAX_ROUND_POINT, .baselineFresh=xCalcBaseLine,
                  .baseline={(uint8_t)stStGlobalParam.fBaseLine_T1_OffsetCtl,
                             (uint8_t)stStGlobalParam.fBaseLine_T2_OffsetCtl}
              };
              KS_OLA_InputRound(&frame);
          }
      }
#endif

	  //在处理粗采样的时候按照当前轮询的id处理
	  xUpdateRsData_Hmi = FALSE;
	  if(xDealRsData || xDealRsDataDne)//xDealRsData标志在最后一个通道会清零,但是会置位完成标志
	  {
		  xDealRsDataDne = FALSE;//复位处理完成标志
		  xUpdateRsData_Hmi = TRUE;//更新粗采样界面数据
	  }

	//粗采样通道屏蔽处理
	KsRGBChannelCtl((uint8_t)(stStGlobalParam.uiSomeCtlBit_RW & 0x0007));

	//计算界面上波门宽度值
	if(xFlag_CopyFromMaster)//主从通讯正常了才能处理
	{
		//计算波门宽度占据的粗采样点数
		stStGlobalParam.iGateWidthRdPt = stStGlobalParam.iGateWidthPhy / stStGlobalParam.rGirth_Sam * MAX_ROUND_POINT;
		stStGlobalParam.iGateWidthRdPt_Hmi =
			KSGetGateWidth_Hmi(
					stStGlobalParam.iGateWidthRdPt,
					stStGlobalParam.iScalPoints_HorScal,
					KSGetDataBit(&stStGlobalParam.uiSomeCtlBit_RW,3));
	}



/*------------------------------------------------------------------粗采样处理End--------------------------------------------------------------------------------------*/

/*------------------------------------------------------------------精采样处理Start------------------------------------------------------------------------------------*/
	/* 获取两路精采样地 ???，用于方便处理正 ???10V信号 */
		//pbyFineData1 = (uint8_t*)&aiFineData1[0];
		//pbyFineData2 = (uint8_t*)&aiFineData2[0];

		pbyFineData1 = (uint8_t*) stStGlobalParam.auiFSDataT1;
		pbyFineData2 = (uint8_t*) stStGlobalParam.auiFSDataT2;
		/* 读取精采样数据有效标 ??? */
		if(byFineSampleSaveFlag==0)														/* 非采样保存过程中读取精采样数 ??? */
		{
			//切换精采样数据
			if(stStGlobalParam.bySignalSelect!= bySignalSelect_Pre)
			{
				//写入到fpga@s2025.7.26.155811 修改rgb通道切换控制方式
				uiValue_RGB = (uint16_t)stStGlobalParam.bySignalSelect;	//低4bit是控制T1当前rgb(b通道)|高4bit是控制T2当前rgb(a通道)
				iRtnRdID = GT_RN_WriteFPGA(ChangeRGBAdr, &uiValue_RGB);
			}

			bySignalSelect_Pre=stStGlobalParam.bySignalSelect;

			//2026.10.28.141045//月光宝盒精采样T1、T2路指针取反
			if(stStGlobalParam.xFlag_SlaveUseCmm_Pro)
			{
				GT_RN_SampleGetFineData( pbyFineData1, pbyFineData2, &iFineSampleFlag );
			}
			else//月光宝盒
			{
				GT_RN_SampleGetFineData( pbyFineData2, pbyFineData1, &iFineSampleFlag );
			}


		}
		else
			bySignalSelect_Pre = stStGlobalParam.bySignalSelect + 1;//保证下次进入的时候可以配置

		if(iFineSampleFlag==1)
		{
			//DWT耗时测量: 起点|精采样标志位==1这一拍起算@2026.12.8|自F4&H5_using合并 2026.12.8
			KS_TIME_TEST_START();

#if GET_NET_TIME
			stStGlobalParam.udiNetTime_GetFineSample = KS_GetNetTime();//2026.12.5.131616+|自F4&H5_using合并 2026.12.8
#endif
			alrBase[0] = stStGlobalParam.fBaseLine_T1;
			alrBase[1] = stStGlobalParam.fBaseLine_T2;
			byOK_FromMaster = GetBit((uint16_t)stStGlobalParam.dwControlBits,4);


			#if USE_PROSAMPLE_V2
			    // 新版 V2
			    KS_FB_ProSample_V2(&stStParam_PDU_Up,
			        (uint16_t*)pbyFineData1,
			        (uint16_t*)pbyFineData2,
			        iFineSampleFlag,
			        &stStGlobalParam,
			        alrBase,
			        aiError_V,
			        aiError_H,
			        aiFineSample_Data,
			        &stStGlobalParam.xOK_PosConfirmed,
			        byOK_FromMaster,
			        alrThreshold,
			        alrBase_Fs,
			        byFlag_SingleMode,
					//2026.5.27.104253//设备类型使用主站通讯值
					stStGlobalParam.xFlag_SlaveUseCmm_Pro);
			#else
			    // 旧版
			    KS_FB_ProSample(&stStParam_PDU_Up,
			        (uint16_t*)pbyFineData1,
			        (uint16_t*)pbyFineData2,
			        iFineSampleFlag,
			        &stStGlobalParam,
			        alrBase,
			        aiError_V,
			        aiError_H,
			        aiFineSample_Data,
			        &stStGlobalParam.xOK_PosConfirmed,
			        byOK_FromMaster,
			        alrThreshold,
			        alrBase_Fs,
			        byFlag_SingleMode,
					//2026.5.27.104043//设备类型使用主站通讯值
					stStGlobalParam.xFlag_SlaveUseCmm_Pro);
			#endif

			//DWT耗时测量: 终点|KS_FB_ProSample/V2返回=误差已产出@2026.12.8|自F4&H5_using合并 2026.12.8
			KS_TIME_TEST_STOP();

#if GET_NET_TIME
	stStGlobalParam.udiNetTime_CalcErr = KS_GetNetTime();//2026.12.5.131616+|自F4&H5_using合并 2026.12.8
#endif

//			if (IsStateMachineActive()) {
//				// 状态机运行时才执行这些操作
//				StateMachine_CheckTimeout();
//				KS_FB_ProSample_Wrapper(&stStParam_PDU_Up,
//										(uint16_t*)pbyFineData1,
//										(uint16_t*)pbyFineData2,
//										iFineSampleFlag,
//										&stStGlobalParam,
//										alrBase,
//										aiError_V,
//										aiError_H,
//										aiFineSample_Data,
//										&byOK_PosConfirmed,
//										byOK_FromMaster,
//										alrThreshold,
//										alrBase_Fs,
//										byFlag_SingleMode,
//										0);
//			} else {
//				// 状态机不运行时，只调用原始函数（无包装开销）
//				KS_FB_ProSample(&stStParam_PDU_Up,
//							   (uint16_t*)pbyFineData1,
//							   (uint16_t*)pbyFineData2,
//							   iFineSampleFlag,
//							   &stStGlobalParam,
//							   alrBase,
//							   aiError_V,
//							   aiError_H,
//							   aiFineSample_Data,
//							   &byOK_PosConfirmed,
//							   byOK_FromMaster,
//							   alrThreshold,
//							   alrBase_Fs,
//							   byFlag_SingleMode,
//							   0);
//			}
//			uint8_t current_flag = KSGetDataBit(&stStGlobalParam.wState_FiberMove, 8);
//			if (current_flag == 0 && last_flag_state == 1)
//			    {
//			        // 标记：用户已按确认，等待光纤移动完成（0→1）
//			        is_waiting_sync_complete = true;
//			        // 提前解锁触发标志，防止之前的异常导致锁死（加临界区！）
//			        //ENTER_CRITICAL();
//			        stStGlobalParam.xFlag_CoarseMove_Triggered = 0;
//			        //EXIT_CRITICAL();
//			    }
//			if (current_flag == 1 && last_flag_state == 0 && is_waiting_sync_complete)
//			    {
//			        //ENTER_CRITICAL();
//			        uint8_t triggered = stStGlobalParam.xFlag_CoarseMove_Triggered;
//			        //EXIT_CRITICAL();
//			        if (triggered == 0 && !IsStateMachineActive())
//			        {
//			            //ENTER_CRITICAL();
//			            stStGlobalParam.xFlag_CoarseMove_Triggered = 1;
//			            //EXIT_CRITICAL();
//
//			            // 启动状态机
//			            StartSamplingTask();
//
//			            // 重置等待标记，避免重复触发
//			            is_waiting_sync_complete = false;
//			        }
//			    }
//
//			last_flag_state = current_flag;
			// --- 简单的调试触发逻辑 ---
//			uint8_t current_manu_state = stStGlobalParam.xPreCurManuAdjust;
//			if (current_manu_state == 1 && last_manu_adjust_state == 0) {
//				stStGlobalParam.xFlag_StartStateMachine = 1;
//			}
//			last_manu_adjust_state = current_manu_state;
//			if (stStGlobalParam.xFlag_StartStateMachine == 1 && !IsStateMachineActive()) {
//				stStGlobalParam.xFlag_StartStateMachine = 0; // 立即清零，防止重复触发
//
//			    // 解锁（保险起见）
//			    stStGlobalParam.xFlag_CoarseMove_Triggered = 0;
//
//			    // 启动状态机！
//			    StartSamplingTask();
//			}

		if(byOK_FromMaster){
			byOK_FromMaster=0;
			stStGlobalParam.dwControlBits &= ~(1<<4);//清除bit4
			}
		}

/*------------------------------------------------------------------精采样处理End--------------------------------------------------------------------------------------*/

		//2025.7.22.182037同步
		//485通讯赋值处理
		if(xFlag_CopyFromMaster)
		{
			KSGetScreenSaverId(&stStGlobalParam,stStGlobalParam.byStsV);//获取屏保id



			KS_SetData_485(//参数处理
							xUpdateRsData_Hmi,
							bySignalSelect_Cur,
							byChannel_T1T2_Cur,
							&stStGlobalParam,
							//&stStAxisParam,
							//&stStGrpParam,
							&g_stVisuCommData,
							aiError_V,
							aiError_H);
			KSModbusHmiComm();//通讯

#if KS_USE_OFFSET_LIGHT_AUTO
        }
        /* 即使断链也执行停止检查。原控制器仅在 bit4=0 时允许新模块接管，
         * 接管首拍仍走原来的未启动分支，清除旧计时器和二分握手。 */
        static uint8_t olaOwned;
        uint8_t wasOwned=olaOwned;
        olaOwned=App_OLA_Process(xFlag_CopyFromMaster);
        if (xFlag_CopyFromMaster)
        {
            if (wasOwned) {
                g_uiTime_OffsetAutoCtl=0;
                g_uiTime_xBaseDone_OffsetAutoCtl=0;
                g_dwRemainTime_OffsetCtl=0;
            }
            if (!olaOwned || !wasOwned) {
#endif
			KS_AutoFocusCtl_MoonPro(1,
									&stStGlobalParam,
									&g_uiTime_OffsetAutoCtl,//偏移自调控制时间计数
									&g_uiTime_xBaseDone_OffsetAutoCtl,//基线稳定多久计数
									&g_dwRemainTime_OffsetCtl//本次调整持续时间计数
									);

#if KS_USE_OFFSET_LIGHT_AUTO
            }
#endif
			//光纤参数处理
			KS_FB_DacOutCtl(stStGlobalParam.rOffset_T1,
					stStGlobalParam.rSource_Light_T1,
					stStGlobalParam.rBias_T1,
					stStGlobalParam.rBrightness_Light_T1,
					stStGlobalParam.rOffset_T2,
					stStGlobalParam.rSource_Light_T2,
					stStGlobalParam.rBias_T2,
					stStGlobalParam.rBrightness_Light_T2);

#if BSP_CPU_H5
			/*@AI 2026.11.06.143305//xi.hy.AI//批1入口1: 主站光纤行走命令直接解析(原经人机300ms脚本中转, 现wDirAndMode自PDU直达)。
			 *放xFlag_CopyFromMaster块内=主站PDU新鲜度门控(断链冻结解析防陈旧电平命令重触发, 电机侧由串口3模块
			 *失联闭环兜底——与"Poll不受xFlag门控"红线不冲突: 那是轮询/停止, 这是命令源新鲜度)。
			 *换算参数同步(0135/0136→SetConv, <=0兜底6000/40)随解析同拍执行 */
			KS_Usart3Fiber_ParseMasterCmd(stStGlobalParam.wDirAndMode_FiberMove,
										   stStGlobalParam.rVel_FiberMove,
										   stStGlobalParam.rDistanceOut_FiberMove);
			KS_Usart3Fiber_SetConv(stStGlobalParam.uiPulsePerCycle_FiberMove,
									stStGlobalParam.rDistancePerCycle_FiberMove);
#endif

		}
#if BSP_CPU_H5
		KS_Usart3Modbus_Poll(&stStGlobalParam);/*@AI 2026.11.04.095820//xi.hy.AI//串口3轮询(内部50ms门控)。评审定案:必须在xFlag_CopyFromMaster块外无条件调用——该标志被主站PDU断链3s清零(comm.c),块内调用会让串口3整体(光纤行走状态机/停止消费/失联判定/四区轮询)随之冻结,速度模式下UR42持续运转且H5侧无停止手段;485人机与UR42两个故障域不共享生死开关(moonboxpro平移) */

		/* @AI ADC1 PC2电压(pt100调理信号)采样: 消费App_OnTick10ms的10ms节拍标志(g_xAdc1SampleTick),
		 * 主循环上下文执行(实际节拍=主循环圈速, 不快于10ms)——每拍推进一步采样(收上拍转换+发起新转换),
		 * FIFO滑动窗口均值码值(0~4095, 0xFFFF=尚无值)直接写入FPGA的pt100数据通道|自F4&H5_using合并 2026.12.8 */
		if (g_xAdc1SampleTick != 0)
		{
			g_xAdc1SampleTick = 0;
			KS_WrPt100Value2FPGA(KS_Adc1Poll());
		}
#endif
/*------------------------------------------------------------------主从通讯处理Start----------------------------------------------------------------------------------*/
		if(g_wCount_Comm>=gc_Count_CommNum)
		{
			// 2025.8.01.161839|wei.n|+
			/*
			KS_FB_FE_COMM_MASTER_INT(   &stStGlobalParam,
										&stStParam_Mailbox_Input,
										&stStPdu_Up_05,
										&byNum_Pdu_Up);
										*/
			//2026.12.7.174225+ 逻辑兼容多种pdu up数据(V2: 载荷写入由旧_INT的局部结构体memcpy改为动态轮询5#/6#直写)|自F4&H5_using合并 2026.12.8
			KS_FB_FE_COMM_MASTER_INT_V2(  &stStGlobalParam,
										&stStParam_Mailbox_Input,
										stStParam_PDU_Up.abyPayload,
										&byNum_Pdu_Up);

			//2026.12.7.141610 同步|通过Ringnetversion函数上传arm版本给固高|自F4&H5_using合并 2026.12.8
			{
				static StVersion stArmversion;
				stArmversion = KS_ArmVerStr2RingNetVerStr();
				KS_SetArmVer2RingNetVerFunc(&stArmversion);
			}
			KS_FB_FE_COMM_MASTER(
									1,
									byStationId,
									&g_dwTimeCount_10ms,
									dwTIMEOUTS_COMM_SYNC,
									&byFlag_Timeouts_Sync,
									&stStParam_PDU_Up,
									&stStGlobalParam,
									&stStParam_Mailbox_Input,
									&stStParam_Mailbox_Output,
									&xFlag_Master_Change,
									&byNum_Pdu,
									byNum_Pdu_Up,
									&stStPdu_Dn_91,
									&stStPdu_Dn_92,
									&stStPdu_Dn_93,
									&stStPdu_Dn_94,
									&stStPdu_Dn_95,
									stStPdu_Up_05,
									&dwFlags_Comm_Done);
			//获取主从通讯完成的标志
			  xFlag_CopyFromMaster =
					KSGetDataBit(&dwFlags_Comm_Done,0) &&
					KSGetDataBit(&dwFlags_Comm_Done,1) &&
					KSGetDataBit(&dwFlags_Comm_Done,2) &&
					KSGetDataBit(&dwFlags_Comm_Done,3) &&
					KSGetDataBit(&dwFlags_Comm_Done,4) &&
					KSGetDataBit(&dwFlags_Comm_Done,31);


			//2025.8.01.161933|wei.n|+
			KS_FB_FE_COMM_MASTER_OUT(	&stStGlobalParam,
										&stStParam_Mailbox_Output,
										xFlag_Master_Change,
										byNum_Pdu,
										stStPdu_Dn_91,
										stStPdu_Dn_92,
										stStPdu_Dn_93,
										stStPdu_Dn_94,
										stStPdu_Dn_95);
			//2025.09.26.163938//xi.hy//主站参数同步完成后再配置采样,仿照凹印程序修改
			//2025.11.12.170859||使能不能一直清零||niu.j
			static uint8_t xFlag_CopyFromMasterPre=0;
			static uint8_t xEn_CfgSample=0;
			if(xFlag_CopyFromMaster)
			{
				if(!xFlag_CopyFromMasterPre)//从未同步到同步
				{
					xEn_CfgSample=1;
				}
			}
			else
				xEn_CfgSample=0;
			xFlag_CopyFromMasterPre=xFlag_CopyFromMaster;
			//end@2025.09.28.101543

			if(xEn_CfgSample)//允许配置采样后@xi.hy+
			{
				if(stStGlobalParam.iCompanyId == CUSTOMERNAME_QINHUA)
				{
					//2026.1.7.183912增加5幅配采样逻辑
					//static uint8_t byCount_SamCfg;
					//static uint8_t byPreIndex;
					if(stStParam_PDU_Up.byIDX_V!=byPreIndex)
					{
						byCount_SamCfg++;
						byPreIndex=stStParam_PDU_Up.byIDX_V;
					}
					if(byCount_SamCfg>=5)
					{
						stStGlobalParam.iSampleCfgParam_Ctl= stStGlobalParam.iSampleCfgParam_Ctl-1;
					}
				}
				KS_CfgAxisSampleParam_Input(
											 &stStGlobalParam,
											 &stStSampleParam,
											 &diFineSampleStart,
											 &diArgumentToXW,
											 &xFlag_ResetCfg);
			}


			if(xFlag_ResetCfg)
			{
				if(byCount_SamCfg>=5)
				{byCount_SamCfg=0;}
				KS_CfgAxisSampleParam(stStSampleParam);
			}
			g_wCount_Comm=0;
/*				KS_CfgAxisSampleParam_Input(
											 &stStGlobalParam,
											 &stStSampleParam,
											 &diFineSampleStart,
											 &diArgumentToXW,
											 &xFlag_ResetCfg);
			}


			if(xFlag_ResetCfg)
			{
				KS_CfgAxisSampleParam(stStSampleParam);
			}
			g_wCount_Comm=0;
*/

//		  //获取主从通讯标志@2025.8.9.091653 by Liu.yt
//		  xFlag_CopyFromMaster =
//				KSGetDataBit(&dwFlags_Comm_Done,0) &&
//				KSGetDataBit(&dwFlags_Comm_Done,1) &&
//				KSGetDataBit(&dwFlags_Comm_Done,2) &&
//				KSGetDataBit(&dwFlags_Comm_Done,3) &&
//				KSGetDataBit(&dwFlags_Comm_Done,4) &&
//				KSGetDataBit(&dwFlags_Comm_Done,31);
//
//
//			//在20ms周期任务中执行@2025.6.11.124050+
//			//油墨槽脉冲输出控制
//			pstStInkGrooveCtl = &stStGlobalParam.stStInkGrooveCtl;//地址获取
//
//			//获取通讯的数据@主->arm
//			wTmp = (WORD)stStGlobalParam.byPulseCtlBit;//低8bit是有效的
//			xPulseCtlEn = GetBit(wTmp,0);//脉冲控制使能
//			pstStInkGrooveCtl->byMovingSts = GetBit(wTmp,1);
//			pstStInkGrooveCtl->xMoveDir = GetBit(wTmp,2);
//			pstStInkGrooveCtl->xCtlMode = GetBit(wTmp,3);
//			if(pstStInkGrooveCtl->xCtlMode)//位置模式
//				pstStInkGrooveCtl->rMoveDis = (REAL)stStGlobalParam.wPulseCtlInf / 100;//mm
//			else//速度模式
//				pstStInkGrooveCtl->rVel = (REAL)stStGlobalParam.wPulseCtlInf / 10;//r/min
//
//			stStGlobalParam.rInkGroovePosPPulse = (REAL)stStGlobalParam.byPulseCtl_DisPerPulse/100000;//单位脉冲运动的距离@mm
//			pstStInkGrooveCtl->diMoveDis_Pulse = (DINT)(pstStInkGrooveCtl->rMoveDis / stStGlobalParam.rInkGroovePosPPulse) ;//需要运动的脉冲数
//			wPulse_1r = stStGlobalParam.wPulse_1r;
//			if(wPulse_1r==0) wPulse_1r = 6000;
//			//将上位机的控制信息重新处理
//			KS_ReDealCtlCommand(
//				pstStInkGrooveCtl,//通讯获取相关控制内容
//				stStGlobalParam.byPulseOutSts,//脉冲输出函数反馈@通讯到主站
//				&xPulseOutEn_Act,
//				&xMoveDir_Act,
//				&xPulseCtlMode_Act,
//				&xVelMod_Run_Act,
//				&rVelMod_Vel_Act,
//				&wPosMod_Pulse_Act,
//				&stStGlobalParam.xInkGrooveInPos);//通讯到主站
//
//			//控制脉冲输出
//			KS_PulseOutCtl(
//				xPulseOutEn_Act,//控制脉冲输出
//				xPulseCtlEn,//脉冲控制使能
//				FALSE,//(*清理实际的脉冲数*)
//				10,//超时计数值
//				wPulse_1r,//1圈的脉冲数
//				xPulseCtlMode_Act,//控制模式
//				xVelMod_Run_Act,//速度模式 运动使能
//				xMoveDir_Act,//方向
//				(WORD)10,//起始转速没有通讯下来,写10吧
//				(WORD)rVelMod_Vel_Act,//速度模式速度值
//				100,//加速时间也没有通讯下来，写成100ms
//				&wPosMod_Pulse_Act,//需要写入的脉冲数@0->非零才会执行
//				(WORD*)&stStGlobalParam.wPulse_Rd,//脉冲个数
//				(BYTE*)&stStGlobalParam.xPulse_Outing,//脉冲输出中标志@通讯到主站
//				(BYTE*)&stStGlobalParam.byPulseOutSts,//脉冲输出状态@通讯到主站
//				0,
//				(DINT*)&pstStInkGrooveCtl->diThisMovedPulse);//本次运动的脉冲数
		}
/*------------------------------------------------------------------主从通讯处理End------------------------------------------------------------------------------------*/

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
