/*
 * KS_FB_ProSample.c
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */
#include "calcerr.h"
#include "base.h"
#include "KS_FB_ProSample.h"
#include "KS_FB_OffsetLightAuto.h"
#include "comm.h"
#include "KesaiAPI.h"
#include "led.h"
#include "calcbase.h"
#include "KS_FB_VISU.h"
//双置信度计算模块(总开关KS_USE_CONF_ERR在此头文件内;自moonboxpro移植,本工程仅
//每圈计算置信度分数记录于rConfLastRevV/H等变量,不接入误差链)|置信度移植(仅计算) 2026.12.07
#include "ks_conf_err.h"
#include "ks_phase_template.h"

//计算误差输入明细
StCalcParam_In stStCalcParam_In;
//计算误差输出明细
StCalcParam_Out stStCalcParam_Out;
#if KS_USE_OFFSET_LIGHT_AUTO
extern uint32_t App_OLA_Tick(void);

/* 使用本圈误差链选中的波门。丢标时只要完成了特征计算，也要把弱信号送给自调。
 * 此处原始点已完成双极性转换，仍未滤波，仅用于检查饱和与门内形状。 */
static void KsOlaFeedRegistration(const StGlobalParam *p, const uint16_t *t1,
                                  const uint16_t *t2, uint8_t gate1, uint8_t gate2)
{
    static uint32_t sequence;
    int n=p->iGateWidthFinePt_Act;
    KS_OLA_FineInput frame={
        .now=App_OLA_Tick(), .sequence=++sequence, .samples={t1,t2},
        .length=(n>0 && (unsigned)n<=sizeof p->auiFSDataT1/sizeof(uint16_t)) ? n : 0,
        .gate={gate1,gate2}
    };
    for (int ch=0; ch<2; ++ch) {
        const StSignalParsingGroupDetail *detail=&stStCalcParam_Out.astStSignalParsingGroupDetail[frame.gate[ch]];
        frame.baseline[ch]=detail->alrBase[ch];
        frame.amplitude[ch]=detail->alrSignalEffectiveScope[ch];
    }
    KS_OLA_InputFine(&frame);
}
#endif

//飞点剔除输入明细
StPickOutFakePointIn stStPickOutFakePointIn;

//StCalcParam_Use_New stStCalcParam_Use_New;

//
//float CalculateOffset(float current_width) {
//    return 3.0 - current_width;
//}

#if defined(STM32F412Zx) && defined(__GNUC__) && !defined(__clang__)
/* F4 应用区为 128 KiB，精采样调度函数按尺寸优化。 */
__attribute__((optimize("Os")))
#endif
void KS_FB_ProSample(StParam_PDU_Up* i_pstStParam_PDU_Up,
	uint16_t* i_puiFineData1,										//精采样数据起始地址T1
	uint16_t* i_puiFineData2,										//精采样数据起始地址T2
	int16_t i_iFineSampleFlag,										//精采样数据采集到位
	StGlobalParam* i_pstStGlobalParam,								//系参数
	float i_alrBase[2],
	int16_t o_aiError_V[40],//2022.3.21.110119
	int16_t o_aiError_H[40],
	int16_t aiFineSample_Data[9],
	uint8_t* i_pxOK_PosConfirmed,
	uint8_t i_xOK_FromMaster,
	float o_alrThreshold[2],
	float o_alrBase_Fs[2],
	uint8_t i_xFlag_SingleMode,
	uint8_t i_byType_Device/*设备类型@1:月光宝盒pro 0:月光宝盒*/)

{
	static uint16_t uiFSampleCount;//精采样幅数
	int16_t iN;
	uint8_t byTemp;
	uint8_t xFlag_HorEn = 0;//横向开关
	uint8_t byInclNegative10vSignal =0;
	int16_t* piItem1;
	int16_t* piItem2;

//	uint8_t xFlag_Follow_Other_V = FALSE;//纵向跟任意色
//	uint8_t xFlag_Follow_Other_H = FALSE;//横向跟任意色2023.4.25.161302
	float rSysPrecision =0.02;
	uint32_t dwAdrStCalcParam_In;
	uint32_t dwAdrStCalcParam_Out;
	//2025.08.23.102325//xi.hy//发送给人机的纵横向误差中间变量
	int16_t iErr_V_ToHmi =0;
	int16_t iErr_H_ToHmi =0;
#if KS_PHASE_REPORT_V_RAW_1
#if KS_PHASE_FUSION_ENABLE
	float phaseErrorSilk = gc_iValueReferToLost;
#else
	int16_t phaseErrorSilk = gc_iValueReferToLost;
#endif
#endif
	int16_t iGateWidthFinedPt;

	// Yang.zj + 传递宽度信号初始化
	static uint8_t xFlagTrigger = 0;           // 触发标志
	//static uint16_t uiTriggerSamplecount = 0;  // 触发时的精采样圈数
	static uint8_t uiWaitCount = 0;


	//----------------------------定义变量结束---------------------------//
	//byInclNegative10vSignal = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,9);//获取双极性开关标志
	// 2025.7.28.162708|wei.n|+
	stStCalcParam_In.Flag_Ctl.dwFlag=i_pstStGlobalParam->dwFlag_Ctl;
	const uint8_t phaseEnabled = KS_PHASE_ENABLED(stStCalcParam_In.Flag_Ctl.dwFlag);

	byInclNegative10vSignal= stStCalcParam_In.Flag_Ctl.Bits32_Sets.Type_Sensor;
	if( byInclNegative10vSignal )												/* 处理±10V电眼信号 */
	{
		piItem1 = (int16_t*)i_puiFineData1;
		piItem2 = (int16_t*)i_puiFineData2;
		//这里应该用实际的采样总点数2025.11.15.091143
		iGateWidthFinedPt= i_pstStGlobalParam->iGateWidthFinePt_Act;
		for( iN=0; iN<iGateWidthFinedPt; iN++ )
		{
			*piItem1 = *piItem1 + 32768;
			piItem1 = piItem1 + 1;

			*piItem2 = *piItem2 + 32768;
			piItem2 = piItem2 + 1;
		}
	}
	//标志位|门内基线|极性
	stStCalcParam_In.i_wParsingKeyWord=0;
	// 小信号判标由主站控制，独立于偏移和光源自调。
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T1_SmallSignal; // dwFlag_Ctl bit13
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 10);
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T2_SmallSignal; // dwFlag_Ctl bit14
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 11);

	//byTemp = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,1);
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.Baseline_Gate; // 2025.7.28.162643|wei.n|+
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 15);

	stStCalcParam_In.i_wParsingKeyWord|= 1<<14;//(*基线多校正一次|*)

	//byTemp = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,12); //T2信号第2个门内是反极性
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T2Antipolarity_2;//2025.7.28.163050|wei.n
	//2026.04.09.184916 还是遗漏了
	//2026.5.27.104823//使用设备类型处理正反极性
	if(i_byType_Device)//使用月光宝盒Pro
	{
		;
	}
	else//月光宝盒
	{
		if(byTemp == 0)
		{
			byTemp = 1;
		}
		else if(byTemp == 1)
		{
			byTemp = 0;
		}
	}
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 7);

	//byTemp = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,11);//T1信号第2个门内是反极性
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T1Antipolarity_2;// 2025.7.28.165410|wei.n|+
	//2026.5.27.104823//使用设备类型处理正反极性
	if(i_byType_Device)//使用月光宝盒Pro
	{
		;
	}
	else//月光宝盒
	{
		if(byTemp == 0)
		{
			byTemp = 1;
		}
		else if(byTemp == 1)
		{
			byTemp = 0;
		}
	}
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 6);

	//byTemp = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,3);//T2信号第1个门内是反极性
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T2_Antipolarity;// 2025.7.28.165537|wei.n|+
	//2026.5.27.104823//使用设备类型处理正反极性
	if(i_byType_Device)//使用月光宝盒Pro
	{
		;
	}
	else//月光宝盒
	{
		if(byTemp == 0)
		{
			byTemp = 1;
		}
		else if(byTemp == 1)
		{
			byTemp = 0;
		}
	}
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 5);

	//byTemp = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,2);//T1信号第1个门内是反极性
	byTemp = stStCalcParam_In.Flag_Ctl.Bits32_Sets.T1_Antipolarity;//2025.7.28.165555|wei.n|+
	//2026.5.27.104823//使用设备类型处理正反极性
	if(i_byType_Device)//使用月光宝盒Pro
	{
		;
	}
	else//月光宝盒
	{
		if(byTemp == 0)
		{
			byTemp = 1;
		}
		else if(byTemp == 1)
		{
			byTemp = 0;
		}
	}
	stStCalcParam_In.i_wParsingKeyWord = SetBit(byTemp, stStCalcParam_In.i_wParsingKeyWord, 4);
	//屏蔽下面赋值，统一在跨色处理的地方赋值|2024.2.17.093347

	stStCalcParam_In.i_byAverage_h=i_pstStGlobalParam->byAverage_H;//横向误差平均
	stStCalcParam_In.i_byAverage_v=i_pstStGlobalParam->byAverage_V;//纵向误差平均
	stStCalcParam_In.i_diGateAbsOffsetPhy=i_pstStGlobalParam->diArgumentTo_Double; //双波门需要知道只读色标间距
	/*@AI 2026.11.18.100800//xi.hy.AI//自标准ARM(2026.11.06.183551)合入: ×100转int改带符号四舍五入
	(原裸cast向零截断丢1计数, 11-06定案未实施案——标准侧已修, 随宏一并合入) */
	stStCalcParam_In.i_iAdjustH=(int16_t)KS_ROUND_S(i_pstStGlobalParam->rAdjust_H*100);//横向误差修正量
	stStCalcParam_In.i_iAdjustV=(int16_t)KS_ROUND_S(i_pstStGlobalParam->rAdjust_V*100);//纵向误差修正量
	stStCalcParam_In.i_iEachGatePointsNr=i_pstStGlobalParam->iGateWidthFnPt;//波门占据精采样点数
	stStCalcParam_In.i_iFilterPoints=3;//滤波次数
	stStCalcParam_In.i_iGateSa=i_pstStGlobalParam->iGateSa;//波门起始地址
	stStCalcParam_In.i_iGateSaEx=i_pstStGlobalParam->iGateSaEx;
	stStCalcParam_In.i_iGateWidthPhy=i_pstStGlobalParam->iGateWidthPhy;//波门宽度
	stStCalcParam_In.i_iMarkArrangeId=i_pstStGlobalParam->byMarkArrangeModal;//标记排列形式
	stStCalcParam_In.i_iMarkHLen=i_pstStGlobalParam->byTriMark_SideB;//梯形标记底边
	stStCalcParam_In.i_iMarkTypId=i_pstStGlobalParam->byMarkTypeId;//标记形式
	stStCalcParam_In.i_iMarkVLen=i_pstStGlobalParam->byTriMark_SideC;//梯形标记斜边//2024.8.29.142300严重bug
	stStCalcParam_In.i_iRSamplePointsNum=4000;//粗采样点数
	stStCalcParam_In.i_iStandardMarkSpacings=2000;
	//2025.11.15.134004增加精采样滤波方式输入；
	stStCalcParam_In.byMode_FineSamData_Filter= i_pstStGlobalParam->byMode_FineSamData_Filter;
	stStCalcParam_In.uilowpasscutoff_hz= i_pstStGlobalParam->uilowpasscutoff_hz;
	rSysPrecision= 0.02;
	//实际使用的精度值在非双波门情况下也使用。@2023.08.03.173658
	if( i_pstStGlobalParam->rInversedPrecision!=0)
	{rSysPrecision= (i_pstStGlobalParam->rInversedPrecision);}
	stStCalcParam_In.i_rSysPrecision= rSysPrecision;

	stStCalcParam_In.i_iThresNum=3;//阀值线数量
	stStCalcParam_In.i_lrGirth=i_pstStGlobalParam->rGirth_Sam;//版周长
	//2024.02.26.111525 小信号阀值
	//008光电眼@10v供电	0--65535 对应0--10v
	//012光电眼@+-10v供电，0--65535 对应-10v--10v
	//使用双极性是否打开进行判断

	//byInclNegative10vSignal = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,9);//获取双极性开关标志
	byInclNegative10vSignal=stStCalcParam_In.Flag_Ctl.Bits32_Sets.Type_Sensor;// 2025.7.28.165653|wei.n|+
	if(byInclNegative10vSignal)
	{//双极性
		//2025.09.20.131701//xi.hy//根据设备类型进行区分，先直接用数字，后续增加宏
		if(i_byType_Device==1)//月光宝盒Pro
		{
			stStCalcParam_In.i_lrMinimumLimitSampVal=1986;//1986=0.2V/6.6*65535;
			stStCalcParam_In.i_lrSmallSignalValue=4965;//4965=0.5V/6.6*65535;
		}
		else//月光宝盒
		{
			stStCalcParam_In.i_lrMinimumLimitSampVal=655;//655=0.2V/20*65535; 		//1598;
			stStCalcParam_In.i_lrSmallSignalValue=1638;//1638=0.5V/10*65535;		//3994;
		}
	}
	else
	{//单极性
		stStCalcParam_In.i_lrMinimumLimitSampVal=1311;//1311=0.2V/10*65535;     //1598;
		stStCalcParam_In.i_lrSmallSignalValue=3277;//3277=0.5V/10*65535;        //3994;
	}
	stStCalcParam_In.i_alrBase[0]= i_alrBase[0];
	stStCalcParam_In.i_alrBase[1]= i_alrBase[1];

	stStCalcParam_In.alrScopeLevelRatio[0]=0.5;
	stStCalcParam_In.alrScopeLevelRatio[1]=0.25;
	stStCalcParam_In.alrScopeLevelRatio[2]=0.75;
	//2023.5.24.102713去地址2023.5.24.102719
	dwAdrStCalcParam_In= (uint32_t)&stStCalcParam_In;
	dwAdrStCalcParam_Out= (uint32_t)&stStCalcParam_Out;

	//单标记||2020.6.24.160749||niu.j|使用单元盒的处理
	stStCalcParam_In.i_xOMK0_PosConfirmed = (*i_pxOK_PosConfirmed) | i_xOK_FromMaster;//单标记误差确认
	//增加跨色印刷部分处理|2024.2.17.092907
	//stStCalcParam_In.i_byColorId_Cur-1 的含义已经变成了当前色和跟踪色间隔的距离了@+1是因为在使用的时候-1 了
	if(i_pstStGlobalParam->byColorIdCur>i_pstStGlobalParam->byColorIdFollow && i_pstStGlobalParam->byColorIdFollow!=0)
	{//增加条件@2024.02.19.103034
		//2025.11.17.105443修复bug
		stStCalcParam_In.i_byColorId_Cur = i_pstStGlobalParam->byColorIdCur - i_pstStGlobalParam->byColorIdFollow + 1;
	}
	else if(i_pstStGlobalParam->byColorIdFollow==0)
	{//跟踪的id=0 赋值为当前色序
										//@在主站打开双波门的时候,是原来的跟踪给第一色(解决在主站未同步更新的时候可能存在的问题)
		stStCalcParam_In.i_byColorId_Cur = i_pstStGlobalParam->byColorIdCur;
	}
	stStCalcParam_In.i_xFlag_Gate_double = i_pstStGlobalParam->xFlag_Gate_Double;//双波门时候需要计算多组误差，单波门只计算一组
	stStCalcParam_In.i_xFlag_Follow_Other_V= GetBit(i_pstStGlobalParam->dwFlag_Sts,12);//2023.09.18.140856 wStatuRef.8作为了开关.12作为使用标志@liu.yt
	stStCalcParam_In.i_xFlag_Follow_Other_H= GetBit(i_pstStGlobalParam->dwFlag_Sts,9);
	stStCalcParam_In.rVel_Axis= i_pstStGlobalParam->rVelocity;
	//2025.06.17.094848//xi.hy//注释
//	//以上为计算误差锁需要的所有输入全部重新整理2023.5.24.102741
//	pstStCMD_05= (StCMD_05*)&i_pstStPara_PduBroadcastUp->abyPayload[0];//(*2018.8.22.180717\修复bug|*);

	if(i_iFineSampleFlag)//开始计算误差
	{
		if(i_xFlag_SingleMode)//2022.5.17.152932
		{
			;//全部重新处理2024.8.17.152423|niu.j
		}
		else
		{
			if (phaseEnabled)
			{
				KsPhaseTemplateDirection direction = KS_PHASE_TEMPLATE_UNSUPPORTED;
				switch (stStCalcParam_In.i_iMarkTypId)
				{
					case MARK_TYPE_TRAPE_VFLP:
					case MARK_TYPE_TRAPE_VFLN:
					case MARK_TYPE_TRIANGLE_R:
						direction = KS_PHASE_TEMPLATE_STRAIGHT_FIRST;
						break;
					case MARK_TYPE_TRAPE_VBLP:
					case MARK_TPYE_TRAPE_VBLN:
					case MARK_TYPE_TRIANGLE_L:
						direction = KS_PHASE_TEMPLATE_STRAIGHT_LAST;
						break;
				}
				/* 92# 的 C 沿扫描方向，B 垂直于扫描方向。 */
				KS_PhaseTemplatePrepare(direction,
						stStCalcParam_In.i_iMarkVLen, stStCalcParam_In.i_iMarkHLen);
			}
			//重新调用新的计算误差
			const int16_t iCalcResult = KS_CalcError_ARC(
					i_puiFineData1,
					i_puiFineData2,
					dwAdrStCalcParam_In,
					dwAdrStCalcParam_Out);
#if KS_PHASE_REPORT_V_RAW_1
			if (phaseEnabled && iCalcResult > 0 && g_stKsPhaseShadow.Valid)
			{
#if KS_PHASE_FUSION_ENABLE
				phaseErrorSilk = g_stKsPhaseShadow.ErrorSilk;
#else
				phaseErrorSilk = g_stKsPhaseShadow.NewError;
#endif
			}
#else
			(void)iCalcResult;
#endif
#if KS_USE_CONF_ERR
			//双置信度:每圈老链计算完成后计算置信度分数(CK/Qn/F,信号源为本圈
			//stStCalcParam_Out的detail结构,详见ks_conf_err.c文件头);本工程仅计算
			//分数记录于rConfLastRevV/H等变量供观测,不接入误差链——上报主站的
			//iErr_V/H_Raw与送人机的o_iVResult/o_iHResult均保持原值
			//|置信度移植(仅计算) 2026.12.07
			KS_ConfErr_Process(i_pstStGlobalParam->byColorIdCur,
							i_pstStGlobalParam->byColorIdFollow,
							&stStCalcParam_In,
							&stStCalcParam_Out);
#endif

			//2025.7.26.091142+写入到轴参数中
			i_pstStGlobalParam->arBase_use[0] = stStCalcParam_Out.arBase_use[0];
			i_pstStGlobalParam->arBase_use[1] = stStCalcParam_Out.arBase_use[1];
			uint8_t index_t1 = 0,index_t2 = 0;//2025.7.30.092726+色标信息索引获取
			uint8_t index_T = 0;

			if(i_pstStGlobalParam->xFlag_Gate_Double)
			{
				if(stStCalcParam_In.i_xFlag_Follow_Other_V || stStCalcParam_In.i_xFlag_Follow_Other_H)//有跟踪任意色需求
				{
					if(i_pstStGlobalParam->byMarkArrangeModal== MARK_ARRANGE_VFOR )
					{
						//2025.8.8.154539+
						index_t1 = 1;
						index_t2 = 0;

						o_alrThreshold[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[1].alrThreshold[0][0]/256;
						o_alrThreshold[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrThreshold[1][0]/256;
						o_alrBase_Fs[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[1].alrBase[0]/256;
						o_alrBase_Fs[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrBase[1]/256;
					}
					else if(i_pstStGlobalParam->byMarkArrangeModal== MARK_ARRANGE_VREV)
					{
						//2025.8.8.154552+
						index_t1 = 0;
						index_t2 = 1;

						o_alrThreshold[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrThreshold[0][0]/256;
						o_alrThreshold[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[1].alrThreshold[1][0]/256;
						o_alrBase_Fs[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrBase[0]/256;
						o_alrBase_Fs[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[1].alrBase[1]/256;
					}
				}
			}
			else
			{
				o_alrThreshold[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrThreshold[0][0]/256;
				o_alrThreshold[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrThreshold[1][0]/256;
				o_alrBase_Fs[0] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrBase[0]/256;
				o_alrBase_Fs[1] = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrBase[1]/256;
			}
#if KS_USE_OFFSET_LIGHT_AUTO
            if (g_byOLA_Enable && i_iFineSampleFlag==1 && iCalcResult>0)
                KsOlaFeedRegistration(i_pstStGlobalParam,i_puiFineData1,i_puiFineData2,index_t1,index_t2);
#endif
			i_pstStGlobalParam->aiVerror_Gate[0]= stStCalcParam_Out.aiVerror_Gate[0];
			i_pstStGlobalParam->aiVerror_Gate[1]= stStCalcParam_Out.aiVerror_Gate[1];
			i_pstStGlobalParam->aiHerror_Gate[0]= stStCalcParam_Out.aiHerror_Gate[0];
			i_pstStGlobalParam->aiHerror_Gate[1]= stStCalcParam_Out.aiHerror_Gate[1];

			//获取峰值到轴数据@2025.7.30.092643+
			i_pstStGlobalParam->uiPeakValue_t1 = stStCalcParam_Out.astStSignalParsingGroupDetail[index_t1].auiMaxValue[0];
			i_pstStGlobalParam->uiPeakValue_t2 = stStCalcParam_Out.astStSignalParsingGroupDetail[index_t2].auiMaxValue[1];
			i_pstStGlobalParam->auiBase_Use[0]= o_alrBase_Fs[0];
			i_pstStGlobalParam->auiBase_Use[1]= o_alrBase_Fs[1];

			// 获取色标宽度信息
			if (stStCalcParam_In.i_iMarkArrangeId == MARK_ARRANGE_VFOR || stStCalcParam_In.i_iMarkArrangeId ==MARK_ARRANGE_HFOR || stStCalcParam_In.i_iMarkArrangeId ==MARK_ARRANGE_OMK){
				index_T = 0; // 顺序用T1
			}
			else if(stStCalcParam_In.i_iMarkArrangeId == MARK_ARRANGE_VREV || stStCalcParam_In.i_iMarkArrangeId ==MARK_ARRANGE_HREV){
				index_T = 1; // 逆序用T2
			}
			i_pstStGlobalParam->WaveWidth = stStCalcParam_Out.astStSignalParsingGroupDetail[0].alrWidthOfThresholdLevel[index_T][0] * stStCalcParam_In.i_rSysPrecision;
		}
		}


		if(*i_pxOK_PosConfirmed)
		{
			*i_pxOK_PosConfirmed = 0;//单标记误差清零

			if(i_pstStGlobalParam->byMarkArrangeModal==MARK_ARRANGE_OMK)//单标记方式下-误差确认按钮同时清零修正量
			{
				i_pstStGlobalParam->rAdjust_V=0;//2024.03.11.135417 确认的时候强制将修正量写0
			}
		}

		//		(*byStsV/H位定义:
		//		* bit0: 报警|
		//		* bit1: 丢失|
		//		* bit2: 飞点|
		//		* bit3: 让料头|
		//		|*)
		//2025.08.23.100250//xi.hy//上报给主站的为原始误差,发送给人机的是叠加修正量的
		if(stStCalcParam_Out.o_iRtn_V!=0)//丢失
		{
			i_pstStParam_PDU_Up->iErr_V_Raw= -32768;
			i_pstStParam_PDU_Up->iErr_V_Raw_1 = gc_iValueReferToLost; /* 关补全后不残留上一圈结果 */
			iErr_V_ToHmi=-32768;//发送给人机的
		}
		else
		{
			if(stStCalcParam_In.i_xFlag_Follow_Other_V)//纵向跟任意色
			{
				i_pstStParam_PDU_Up->iErr_V_Raw=stStCalcParam_Out.aiVerror_Gate[1];
				/*2026.09.15.084524//xi.hy//增加跟前一色纵向误差的上传*/
				i_pstStParam_PDU_Up->iErr_V_Raw_1=stStCalcParam_Out.aiVerror_Gate[0];
			}
			else//纵向跟前一色
			{
				i_pstStParam_PDU_Up->iErr_V_Raw=stStCalcParam_Out.aiVerror_Gate[0];
				/*2026.09.15.084524//xi.hy//增加跟一色纵向误差的上传*/
				i_pstStParam_PDU_Up->iErr_V_Raw_1=stStCalcParam_Out.aiVerror_Gate[1];
			}

			iErr_V_ToHmi=stStCalcParam_Out.o_iVResult;//发送给人机的

		}

#if KS_PHASE_REPORT_V_RAW_1
		/* 只覆盖副字段。关时保留另一跟踪色，开时 V3 匹配失败报丢标。 */
		if (phaseEnabled && i_iFineSampleFlag)
		{
#if KS_PHASE_FUSION_ENABLE
			/* 每帧使用最近一次有效的参数，参数更新不改变测量基准。 */
			const KsFusionKey key = {
				.Color = i_pstStGlobalParam->byColorIdCur,
				.Follow = i_pstStGlobalParam->byColorIdFollow,
				.Signal = i_pstStGlobalParam->bySignalSelect,
				.Polarity = (stStCalcParam_In.i_wParsingKeyWord >> 4) & 0x0f,
				.MarkType = stStCalcParam_In.i_iMarkTypId,
				.Arrange = stStCalcParam_In.i_iMarkArrangeId,
				.Width = stStCalcParam_In.i_iMarkVLen,
				.Height = stStCalcParam_In.i_iMarkHLen,
				.DoubleGate = stStCalcParam_In.i_xFlag_Gate_double,
				.FollowOther = stStCalcParam_In.i_xFlag_Follow_Other_V,
				.Bipolar = byInclNegative10vSignal,
				.Device = i_byType_Device
			};
			uint8_t paused = i_xFlag_SingleMode;
#if KS_USE_OFFSET_LIGHT_AUTO
			paused = paused || g_stOLA_Debug[0].active || g_stOLA_Debug[1].active;
#endif
			phaseErrorSilk = KS_PhaseFusionProcess(KS_PhaseFusionParams(), &key, phaseErrorSilk, paused);
#endif
			i_pstStParam_PDU_Up->iErr_V_Raw_1 = (int16_t)phaseErrorSilk;
		}
#endif

		if(stStCalcParam_Out.o_iRtn_H!=0)//丢失
		{
			i_pstStParam_PDU_Up->iErr_H_Raw= -32768;
			iErr_H_ToHmi=-32768;//发送给人机的
		}
		else
		{
			if(stStCalcParam_In.i_xFlag_Follow_Other_H)//横向跟任意色
			{
				i_pstStParam_PDU_Up->iErr_H_Raw=stStCalcParam_Out.aiHerror_Gate[1];
				/*2026.09.15.084842//xi.hy//增加跟前一色横向误差的上传*/
				i_pstStParam_PDU_Up->iErr_H_Raw_1=stStCalcParam_Out.aiHerror_Gate[0];
			}
			else//横向跟前一色
			{
				i_pstStParam_PDU_Up->iErr_H_Raw=stStCalcParam_Out.aiHerror_Gate[0];
				/*2026.09.15.084842//xi.hy//增加跟一色横向误差的上传*/
				i_pstStParam_PDU_Up->iErr_H_Raw_1=stStCalcParam_Out.aiHerror_Gate[1];
			}
			iErr_H_ToHmi=stStCalcParam_Out.o_iHResult;//发送给人机的
		}
		//2020.6.10.200429||niu.j||横向开关关闭，误差上报为0
		//xFlag_HorEn = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl, 0);//横向开关
		xFlag_HorEn=stStCalcParam_In.Flag_Ctl.Bits32_Sets.Switch_H;// 2025.7.28.165817|wei.n|+
		if(xFlag_HorEn==0)
		{
			i_pstStParam_PDU_Up->iErr_H_Raw=0;
			iErr_H_ToHmi=0;//发送给人机的

		}
		//误差存储数据|2020.05.04.171602|niu.j///////////////////////////
		for( iN=39; iN>=1; iN-- )//2022.3.21.110202更新为数组40
		{
			o_aiError_V[iN] = o_aiError_V[iN-1];
			o_aiError_H[iN] = o_aiError_H[iN-1];
		}
		o_aiError_V[0] = iErr_V_ToHmi;
		o_aiError_H[0] = iErr_H_ToHmi;

		//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>end>>>>>>>>>>>>>>>>>>>>

		//	(*han.dp@2017-04-20 18:01:19\继续准备上报的附加信息|*)
//		i_pstStPara_PduBroadcastUp->byIndexV= i_pstStPara_PduBroadcastUp->byIndexV+1;//(*误差索引必须变更才会被主站处理*)
//		i_pstStPara_PduBroadcastUp->byIndexH= i_pstStPara_PduBroadcastUp->byIndexH+1;//(*和纵向是同一幅*)
		i_pstStParam_PDU_Up->byIDX_V=i_pstStParam_PDU_Up->byIDX_V+1;
		i_pstStParam_PDU_Up->byIDX_H=i_pstStParam_PDU_Up->byIDX_H+1;


		static BYTE xPreFlag_AutoAdj_En = 0; //记录上一次的值，进行一次初始化模版
		if (xPreFlag_AutoAdj_En == 0 && i_pstStGlobalParam->xFlag_AutoAdj_En == 1)
			{
				i_pstStGlobalParam->xFlag_AskWaveWidth =0;
				i_pstStGlobalParam->xFlag_GiveWaveWidth = 0;
				xFlagTrigger =0 ;
			}

		// Yang.zj+ 传递宽度
		if(i_pstStGlobalParam->xFlag_AskWaveWidth && xFlagTrigger == 0){
			xFlagTrigger = 1;
			//uiTriggerSamplecount = i_pstStGlobalParam->uiFSampleCounter + 1;
			uiWaitCount = 2;
			i_pstStGlobalParam->xFlag_GiveWaveWidth = 0;
		}

//		if(xFlagTrigger == 1 && i_pstStGlobalParam->uiFSampleCounter >= uiTriggerSamplecount + 1){
//			i_pstStGlobalParam->rWaveWidth = i_pstStGlobalParam->WaveWidth;
//			//i_pstStGlobalParam->xFlag_GiveWaveWidth = !i_pstStGlobalParam->xFlag_GiveWaveWidth;
//			i_pstStGlobalParam->xFlag_GiveWaveWidth =1;
//			xFlagTrigger = 0;
//		}
		if(xFlagTrigger == 1){
			uiWaitCount--;
			if(uiWaitCount ==0){
				i_pstStGlobalParam->rWaveWidth = i_pstStGlobalParam->WaveWidth;
				i_pstStGlobalParam->xFlag_GiveWaveWidth =1;
				xFlagTrigger = 0;
			}
		}
		xPreFlag_AutoAdj_En = i_pstStGlobalParam->xFlag_AutoAdj_En;
		uiFSampleCount= uiFSampleCount+1;//精采样计数值递增
		//2023.09.19.151629 移动位置@增加了6号命令以后这里的赋值会有问题,uiFSampleCounter修改为轴变量
		//pstStCMD_05->byIndexV= i_pstStPara_PduBroadcastUp->byIndexV;//纵向误差索引@没啥用就不管了
		//pstStCMD_05->byIndexH= i_pstStPara_PduBroadcastUp->byIndexH;//横向误差索引@没啥用就不管了
		//pstStCMD_05->uiFSampleCounter= uiFSampleCount;//计圈
		i_pstStGlobalParam->uiFSampleCounter= uiFSampleCount;//计圈@赋值到轴参数中|2023.09.19.163852
		//2026.08.07.095900
		i_pstStParam_PDU_Up->uiFSampleCounter=uiFSampleCount;

	}


		
//
////2025.07.17.103432//xi.hy//切换精采样数据通道
//void KS_Switch_FSChannel(uint8_t* pbySignalSelect, //当前选择的通道
//						uint8_t bySignalSelect_Pre) //上一次的通道选择
//{
//	uint16_t uiValue_RGB=0; //需要写入FPGA的值
//	//int16_t iRtnRdID = 0;
//	if(*pbySignalSelect != bySignalSelect_Pre) //变了才会写
//	{
//		switch(*pbySignalSelect)
//		{
//		case CURR_VISU_G:
//			uiValue_RGB = 1;
//			break;
//		case CURR_VISU_B:
//			uiValue_RGB = 2;
//			break;
//		default:
//			uiValue_RGB = 0;
//			*pbySignalSelect = CURR_VISU_R;
//			break;
//		}
//
//		//iRtnRdID = GT_RN_WriteFPGA(SWITCH_FS_ADR, &uiValue_RGB);
//		GT_RN_WriteFPGA(SWITCH_FS_ADR, &uiValue_RGB);//2025.9.9.114751 优化警告 by liu.yt
//	}
//}









