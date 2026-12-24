/*
 * comm.c
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */
#ifdef __LINUX
#include "linux_com.h"
#else
#include "stdafx.h"
#endif


#include "comm.h"
#include "ks_phase_template.h"
#include <stddef.h>

_Static_assert(sizeof(StParam_PDU_Dn) == 60 && offsetof(StParam_PDU_Dn, wCHK) == 58,
               "Downlink PDU layout mismatch");
_Static_assert(sizeof(StPdu_Dn_95) == 57 && offsetof(StPdu_Dn_95, iWA_RefJitter_Grp) == 38
               && offsetof(StPdu_Dn_95, iWA_FuseRadius_Grp) == 40, "PDU 95 layout mismatch");
#include "gt_rn_struct.h"
#include "calcerr.h"
#include "KesaiAPI.h"
#include "base.h"
#include "led.h"
#include "gt_rn_struct_private.h"
#include "StRingNet.h"
#include "gt_rtn_def.h"
#include "PCIOperate.h"
#include "KS_FB_VISU.h"
#include "modbus485.h"
#include "digital_tubes.h"/*@AI liu.yt.AI/2026.10.16.101500/数码管错误闪烁相位 */
#include "ks_somefunc.h"//2026.12.7.143831+|KS_GetNetTime(网络时钟)@自F4&H5_using合并 2026.12.8

StRingNet Gc_RingNet;
StRingNet* Gc_pRingNet = &Gc_RingNet;
//StSampleParam stStSampleParam;
StSampleParam stStSampleParam_UpParam;
StSampleParam stStSampleParam_Updata;
StSampleParam stStSampleParam_GN;
//uint32_t g_dwRoundSampleThreshold;

int16_t aiCfgData[32];
int16_t aiCfgData_UpParam[32];
int16_t aiCfgData_Updata[32];
int16_t aiCfgData_GN[32];

/*2025.09.06.141803//xi.hy//数码管控制*/
void KS_DigitalTubesCtl(
		uint16_t i_uinumDisplay,	 //需要显示的值
		uint8_t i_xpointDisplay,	 //是否需要显示右下角的点
		uint8_t i_byClose_DigitalTubes//关闭数码管显示
		)
{
	//初始化值
	uint16_t iCode=0;
	//int16_t iRtnRdID=0;

	if(!i_byClose_DigitalTubes)//没有关闭数码管显示，数码管按照正常输入显示
	{
	    switch (i_uinumDisplay)
	    {
			case 0: iCode = (1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<4)|(1<<5); break;
			case 1: iCode = (1<<1)|(1<<2); break;
			case 2: iCode = (1<<0)|(1<<1)|(1<<3)|(1<<4)|(1<<6); break;
			case 3: iCode = (1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<6); break;
			case 4: iCode = (1<<1)|(1<<2)|(1<<5)|(1<<6); break;
			case 5: iCode = (1<<0)|(1<<2)|(1<<3)|(1<<5)|(1<<6); break;
			case 6: iCode = (1<<0)|(1<<2)|(1<<3)|(1<<4)|(1<<5)|(1<<6); break;
			case 7: iCode = (1<<0)|(1<<1)|(1<<2); break;
			case 8: iCode = (1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<4)|(1<<5)|(1<<6); break;
			case 9: iCode = (1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<5)|(1<<6); break;
			case 10: iCode = (1<<0)|(1<<1)|(1<<2)|(1<<4)|(1<<5)|(1<<6); break;   // A
			case 11: iCode = (1<<2)|(1<<3)|(1<<4)|(1<<5)|(1<<6); break;          // b	小写b和d便于区分
			case 12: iCode = (1<<0)|(1<<3)|(1<<4)|(1<<5); break;          		 // C
			case 13: iCode = (1<<1)|(1<<2)|(1<<3)|(1<<4)|(1<<6); break;          // d	小写b和d便于区分
			case 14: iCode = (1<<0)|(1<<3)|(1<<4)|(1<<5)|(1<<6); break;          // E
			case 15: iCode = (1<<0)|(1<<4)|(1<<5)|(1<<6); break;          		 // F
			default: iCode = (1<<6);; // 输入不是0-15，显示"-",应该不会到达这里
	    }

	    if(i_xpointDisplay) iCode |= (1<<7); //点亮右下角的点
	}
	else //关闭数码管显示
	{
		iCode=0;
	}

    //iRtnRdID = GT_RN_WriteFPGA(SMG_ADR, &iCode);
    GT_RN_WriteFPGA(SMG_ADR, &iCode);//2025.9.9.114135 处理警告 by liu.yt
}

//2025.09.06.151119//xi.hy//数码管显示站号
void KS_ShowId_DigitalTubes(uint16_t i_uiStationId,//站号
						   volatile uint16_t* i_puiTime_DigitalTubes,//数码管显示的中断时间计数
						   uint8_t i_xpointDisplay,//是否需要显示右下角的点
						   uint8_t i_xChipIdErrorFlick)/*@AI liu.yt.AI/2026.10.16.101500/=1时按500ms亮/500ms灭闪烁 */
{
	//初始化一些局部变量
	uint16_t uiTime_DigitalTubes=*i_puiTime_DigitalTubes;//数码管时间计数值
	uint8_t byPos = 0;//当前处理到的位置
	uint8_t byShift = 12;//需要右移的位数
	uint8_t byVal = 0; //取出的当前这四位的值
	static uint8_t byIndex_DigitalTubes=0;//当前数码管显示值的索引
	uint8_t byCount_DigitalTubes=0;//本次数码管显示的有效位数
	static uint8_t byDelay_DigitalTubes=0;//是否进入中间熄灭状态的标志
	static uint8_t byErrorFlickOff_DigitalTubes=0;//芯片不匹配错误的熄灭相位
	uint8_t byCode_Temp=0;//当前数码管轮询到哪个值
	uint8_t abyChar_Valid[4]; // 有效字符缓存：0~F

	//拆分需要显示的值
	do{
		byVal=(i_uiStationId>>byShift) & 0x0F;
		if(byPos//在此之前已经更高位已经出现过有效值，那么这一位0或非0都要保留
			||byVal //这一位非0，保留
			||byShift==0)//最低位0或非0都要保留
			abyChar_Valid[byPos++]=byVal;//保存有效位的值
		byShift -=4;//偏移位变化
	}while(byShift<=12);

	byCount_DigitalTubes=byPos;//本次数码管显示的有效位数

	/*@AI 2026.12.07.110000//xi.hy.AI//按需写FPGA(用户定): 芯片不匹配闪烁/多位数轮播/单位数静止三形态.
	 *单位数且芯片匹配: 静止显示——上电首拍或小数点状态翻转时写一次, 其余拍零FPGA访问 */
	if(byCount_DigitalTubes<=1 && i_xChipIdErrorFlick==0u)
	{
		static uint8_t byPoint_Pre = 0xFFu;/*上拍小数点状态(初值0xFF强制首拍必写) */
		if(byPoint_Pre != i_xpointDisplay)
		{
			byPoint_Pre = i_xpointDisplay;
			KS_DigitalTubesCtl(abyChar_Valid[0], i_xpointDisplay, 0);
		}
		return;
	}

	/*@AI liu.yt.AI/2026.10.16.101500/芯片不匹配错误优先显示: 500ms亮/500ms灭 */
	if(i_xChipIdErrorFlick != 0u)
	{
		if(uiTime_DigitalTubes >= 500u)
		{
			byErrorFlickOff_DigitalTubes =
					KS_DigitalTubesNextErrorPhase(byErrorFlickOff_DigitalTubes,
							uiTime_DigitalTubes);
			*i_puiTime_DigitalTubes = 0u;
		}

		byCode_Temp = abyChar_Valid[byIndex_DigitalTubes];
		KS_DigitalTubesCtl(byCode_Temp,
							i_xpointDisplay,
							byErrorFlickOff_DigitalTubes);
		return;
	}
	else if(byErrorFlickOff_DigitalTubes != 0u)
	{
		byErrorFlickOff_DigitalTubes = 0u;
	}

	//数码管显示的值按周期轮询的处理
	if(!byDelay_DigitalTubes)
	{
		if(uiTime_DigitalTubes>=500)//500ms切换下一位
		{
			if(byCount_DigitalTubes>1)
				byIndex_DigitalTubes=(byIndex_DigitalTubes+1) % byCount_DigitalTubes;
			else
				byIndex_DigitalTubes=0;

			if(byIndex_DigitalTubes==0 && byCount_DigitalTubes>1)//判断是否刷完整组,并且有效位数大于1才进入闪烁
				byDelay_DigitalTubes=1;

			*i_puiTime_DigitalTubes=0;
		}
	}
	else//进入组之间的熄灭阶段
	{
		if(uiTime_DigitalTubes>=2000)//2s熄灭
		{
			byDelay_DigitalTubes=0;
			*i_puiTime_DigitalTubes=0;
		}
	}
	//当前轮询到哪个值
	byCode_Temp=abyChar_Valid[byIndex_DigitalTubes];

	//最终显示
	KS_DigitalTubesCtl(byCode_Temp,
						i_xpointDisplay,
						byDelay_DigitalTubes);
}

 uint16_t Get_SampleParamUpda(int16_t axis, int16_t *cfg_data)
 {
 	 StPci pci;
	 uint16_t i;
//	 if(cfg_data[15] != 5) //it not support the resolution_set in new driver. it can be realized by cfg the drvier's param .
//	 {
//		 return RTN_PARAM_OVERFLOW;
//	 }
	_ENTER_CRITICAL_SECTION(NULL);
	 pci.baseAddr = Gc_pRingNet->m_pci.baseAddr - ADDR_GLINKII_BYTE_BASE + ADDR_KESAI_SAMPLE_DSP_BASE;
	 for(i = 0; i < 14; i++) //reference th document "GTSD13 register discription document"
	 {
		 PciReadData16(pci, i, &cfg_data[i]);
	 }
	_EXIT_CTRITCAL_SECTION(NULL);
	return RTN_SUCCESS;
 }

int16_t KS_InitSample(int16_t i_iStationId)//激活本地采样
{
	GT_RN_SampleSetLocalShowDeviceId(i_iStationId);
	GT_RN_SampleRoundUpdata();
	return 1;
}

//----------------------------------------------------------------------------
//	2025.7.29.114341|wei.n|+
void KS_CfgAxisSampleParam_Input(
									StGlobalParam* i_pstStGlobalParam,
									StSampleParam* i_pstStSampleParam,
									int32_t* i_pdiFineSampleStart,
									int32_t* i_pdiArgumentToArc,
									uint8_t* i_pxFlag_ResetCfg)
{
	float lrPPR_PrintRoller		;
	float lrN					;
	float lrInversedPrecision	;
	int8_t sN					;
	int32_t diN					;
	int16_t	iLocalGateSa1		;
	int16_t	iLocalGateSa2		;
	int16_t	iGateSaRoundPtOffset;


	int16_t iStationId = i_pstStGlobalParam->byStationId;

	if (i_pstStGlobalParam!=0 && i_pxFlag_ResetCfg!=0 )
	{
		//2025.06.19.094156//xi.hy//重新配置采样
		static float rGirth_Sam_Bak = 0;
		static int16_t iGateSa_Bak = 0 , iGateSaEx_Bak = 0;
		static uint8_t xFlag_Gate_Double_Bak = 0;
		static int16_t iGateWidthPhy_Bak = 0 , iSampleCfgParam_Ctl_Bak  =0;
		uint16_t wFlag_ReCfgSampleParam;
		wFlag_ReCfgSampleParam=0;
		//int16_t iGateWidthFnPtTmp = 1000;
		if(i_pstStGlobalParam->rGirth_Sam!=rGirth_Sam_Bak)
		{
			wFlag_ReCfgSampleParam=1;
		}
		rGirth_Sam_Bak = i_pstStGlobalParam->rGirth_Sam;

		if(i_pstStGlobalParam->iGateSa!=iGateSa_Bak|| i_pstStGlobalParam->iGateSaEx!=iGateSaEx_Bak)
		{
			wFlag_ReCfgSampleParam=1;
		}
		iGateSa_Bak = i_pstStGlobalParam->iGateSa;
		iGateSaEx_Bak = i_pstStGlobalParam->iGateSaEx;

		if(i_pstStGlobalParam->xFlag_Gate_Double!=xFlag_Gate_Double_Bak ||
		i_pstStGlobalParam->iGateWidthPhy!= iGateWidthPhy_Bak ||
		i_pstStGlobalParam->iSampleCfgParam_Ctl!=iSampleCfgParam_Ctl_Bak)
		{
			wFlag_ReCfgSampleParam=1;
		}
		xFlag_Gate_Double_Bak = i_pstStGlobalParam->xFlag_Gate_Double;
		iGateWidthPhy_Bak = i_pstStGlobalParam->iGateWidthPhy;
		iSampleCfgParam_Ctl_Bak = i_pstStGlobalParam->iSampleCfgParam_Ctl;
		*i_pxFlag_ResetCfg						= 0;//2025.08.19.113856 初始化
		if(iStationId>=0 && iStationId < MAX_STATION_NUM) //站id有效
		{
			if(wFlag_ReCfgSampleParam!=0)
			{
				*i_pxFlag_ResetCfg						= 1;
				i_pstStSampleParam->ctl 				= i_pstStGlobalParam->iSampleCfgParam_Ctl;
				i_pstStSampleParam->rsvd0   			= 0 ;
				i_pstStSampleParam->motorPulse  		= 4194304;//(*采样位数|*);
				i_pstStSampleParam->printerN			= i_pstStGlobalParam->uiNum_Sam;//(*减速比电机侧|*) ;
				i_pstStSampleParam->motorM				= i_pstStGlobalParam->uiDen_Sam;//(*减速比负载侧|*) ;
				i_pstStSampleParam->rollorperimeter 	= i_pstStGlobalParam->rGirth_Sam/1000;//采样周长 ;
				i_pstStSampleParam->precisionbit		= 5;//(*精度位|*) ;
				i_pstStSampleParam->systemPrecision		= (double)i_pstStGlobalParam->bySysSamplePrecision / 100.0;//(*采样物理精度(单位:mm)|*) ;

				if (i_pstStSampleParam->systemPrecision<=0)
				{
					i_pstStSampleParam->systemPrecision = 0.02;//出错处理@2024.8.14.093748
				}

				//2025.9.9.112751 增加计算精采样点数值的计算,不从主站通讯获取。 by liu.yt
				//用整形计算吧
				if(i_pstStGlobalParam->bySysSamplePrecision !=0)
					i_pstStGlobalParam->iGateWidthFnPt=//分子分母都是丝单位
									(int16_t)(((uint32_t)i_pstStGlobalParam->iGateWidthPhy*100)/i_pstStGlobalParam->bySysSamplePrecision);
				else
					i_pstStGlobalParam->iGateWidthFnPt=1000;

				i_pstStGlobalParam->rInversedPrecision	= i_pstStSampleParam->systemPrecision;
				i_pstStSampleParam->maxRollorSpeed 		= 600 ;
				i_pstStSampleParam->roundSamplePoint	= 4000 ; //(*粗采样点数|*)
				if(i_pstStSampleParam->motorM==0 || i_pstStSampleParam->rollorperimeter==0)
				{
					return;//除0处理
				}
				lrPPR_PrintRoller = ((float)(i_pstStSampleParam->printerN)/i_pstStSampleParam->motorM)*i_pstStSampleParam->motorPulse;//(*印版一圈对应电机的脉冲数|*);
				//分子
				lrN = i_pstStSampleParam->systemPrecision*i_pstStSampleParam->motorPulse*(float)(i_pstStSampleParam->printerN);
				lrN= lrN/(float)(i_pstStSampleParam->motorM)/i_pstStSampleParam->rollorperimeter/32.0/1000.0;
				sN= (int8_t)(lrN);
				diN= (int32_t)(sN); //(*换算出整数的分子*)
				//(*分母*)
				lrN= i_pstStSampleParam->motorPulse*(float)(i_pstStSampleParam->printerN);
				lrN= lrN/(float)(i_pstStSampleParam->motorM)/i_pstStSampleParam->rollorperimeter/32.0/1000.0;
				//(*系统采样精度*)
				lrInversedPrecision= (float)(diN)/lrN;
				i_pstStGlobalParam->rInversedPrecision= lrInversedPrecision;

				if(i_pstStGlobalParam->byArcFineSampleType) //采集整段精采用配置@2025.1.4.153245
				{
					//2024.8.21.191212重新处理一下采样2024.8.21.191223
					i_pstStSampleParam->fineSamplePoint= 4000;//2024.8.21.191356直接采样最大宽度
					//处理一下采样起始计算
					short iGateSaTmp;//波门起始地址
					iGateSaTmp= i_pstStGlobalParam->iGateSa;
					if( i_pstStGlobalParam->byMarkArrangeModal== MARK_ARRANGE_VFOR ||
							i_pstStGlobalParam->byMarkArrangeModal== MARK_ARRANGE_HFOR	)  //顺序
					{
						if(i_pstStGlobalParam->byColorIdCur>=2)
						{
							iGateSaTmp = i_pstStGlobalParam->iGateSa-
									(i_pstStGlobalParam->byColorIdCur-1)*(short)(20.0*4000.0/i_pstStGlobalParam->rGirth_Sam);
						}
						while(iGateSaTmp<0)
						{
							iGateSaTmp= iGateSaTmp+4000;
						}
					}
					i_pstStSampleParam->fineStartOffset= (int32_t)(((float)(iGateSaTmp)/i_pstStSampleParam->roundSamplePoint)*lrPPR_PrintRoller);
					*i_pdiFineSampleStart = i_pstStSampleParam->fineStartOffset;
					i_pstStSampleParam->secondStartOffset= 0;

					if(i_pdiArgumentToArc!=0)
					{
						*i_pdiArgumentToArc= 0;
					}
				}
				else
				{
					if(i_pstStGlobalParam->xFlag_Gate_Double)
					{
						switch(i_pstStGlobalParam->byMarkArrangeModal)
						{
						case MARK_ARRANGE_VREV:case MARK_ARRANGE_HREV: //(*逆序|*)
							iLocalGateSa1= i_pstStGlobalParam->iGateSa;//(*当前色|*)
							iLocalGateSa2= i_pstStGlobalParam->iGateSaEx;//(*要跟踪的色|*)
							break;
						default:
							iLocalGateSa1= i_pstStGlobalParam->iGateSaEx;//(*要跟踪的色|*)
							iLocalGateSa2= i_pstStGlobalParam->iGateSa;//(*当前色|*)
						}
						//(*Rev.
						//.han.dp@2017-04-06 17:19:07
						//.把波门间隔算出来.
						//*)
						iGateSaRoundPtOffset= iLocalGateSa2-iLocalGateSa1; //(*两个波门差*)
						while(iGateSaRoundPtOffset<0)
						{
							iGateSaRoundPtOffset= iGateSaRoundPtOffset+4000;
						}
						if(iGateSaRoundPtOffset<i_pstStGlobalParam->iGateWidthRdPt)//针对2色的情况，除去判断里面的等于限制，只有两个波门重合时候再说，2色也需要计算一个偏移量
							//(*如果波门间隔点数小于波门的宽度|直接采集两个波门宽度即可|2023.7.3.154735*)
						{
							i_pstStSampleParam->fineStartOffset= (DINT)(((REAL)(iLocalGateSa1)/i_pstStSampleParam->roundSamplePoint)*lrPPR_PrintRoller);
							i_pstStSampleParam->secondStartOffset= 0;
							iGateSaRoundPtOffset= i_pstStGlobalParam->iGateWidthRdPt;//(*波门的起点差是1个波门宽*)
							if(i_pdiArgumentToArc!=0)
							{
								//当两个波们重叠后，是连续采了2000个点，所以这个时候实际波们差=1000个点对应的物理距离
								//2023.08.02.193018||niu.j|单位：丝
								//*i_pdiArgumentToArc= (int32_t)((float)(iGateSaRoundPtOffset)*i_pstStGlobalParam->lrGirth*100/(float)(stStSampleParam.roundSamplePoint));
								*i_pdiArgumentToArc= i_pstStGlobalParam->iGateWidthFnPt *i_pstStGlobalParam->rInversedPrecision*100;
							}
						}
						else
						{
							i_pstStSampleParam->fineStartOffset= (int32_t)(((float)(iLocalGateSa1)/i_pstStSampleParam->roundSamplePoint)*lrPPR_PrintRoller);
							lrN= (float)(iGateSaRoundPtOffset);
							lrN= lrN * i_pstStGlobalParam->rGirth_Sam / (float)4000.0;
							//2024.8.22.173904
							//i_pstStGlobalParam->iGateWidthFnPt= (short)((float)i_pstStGlobalParam->iGateWidthPhy/lrInversedPrecision);
							//计算精采样点数使用临时变量@2025.9.9.112353 by Liu.yt
							//iGateWidthFnPtTmp= (short)((float)i_pstStGlobalParam->iGateWidthPhy/lrInversedPrecision);
							//2025.11.17.155245更新为-1000个点
							lrN= lrN/lrInversedPrecision- i_pstStGlobalParam->iGateWidthFnPt;//iGateWidthFnPtTmp;//i_pstStGlobalParam->iGateWidthFnPt;
							diN= (int32_t)(lrN+(float)0.5);//需要加0.5才能实现四舍五入2023.5.2.141554
							i_pstStSampleParam->secondStartOffset= (diN<<i_pstStSampleParam->precisionbit);
							//(*Rev. han.dp@2017-05-30 18:14:21
							//.到这里,色标的间距差是 iGateSaRoundPtOffset,单位:是粗采样点数
							//.直接换算成物理距离 输出到：io_diArgumentToXW，单位：0.01mm
							//*)2023.4.27.085507这里计算的距离信息需要在计算误差里应用
							if(i_pdiArgumentToArc!=0)
							{
								*i_pdiArgumentToArc= (int32_t)((float)(iGateSaRoundPtOffset)*i_pstStGlobalParam->rGirth_Sam*100/(float)(i_pstStSampleParam->roundSamplePoint));
							}
						}
						i_pstStSampleParam->fineSamplePoint= i_pstStGlobalParam->iGateWidthFnPt*2 ;
					}
					else //单波门@2025.1.4.153107+注释
					{
						i_pstStSampleParam->fineSamplePoint= i_pstStGlobalParam->iGateWidthFnPt;
						i_pstStSampleParam->fineStartOffset= (int32_t)(((float)(i_pstStGlobalParam->iGateSa)/i_pstStSampleParam->roundSamplePoint)*lrPPR_PrintRoller);
						*i_pdiFineSampleStart =i_pstStSampleParam->fineStartOffset;
						i_pstStSampleParam->secondStartOffset= 0;
						if(i_pdiArgumentToArc!=0)
						{
							*i_pdiArgumentToArc= 0;
						}
					}
				}
				i_pstStSampleParam->virtualPanPoint= 8000;
				//新增精采样点数输出2025.11.15.090618
				i_pstStGlobalParam->iGateWidthFinePt_Act = i_pstStSampleParam->fineSamplePoint;
				i_pstStSampleParam->posVirtualPan= 0;
				i_pstStSampleParam->rsed1=0;
				i_pstStGlobalParam->diArgumentTo_Double =*i_pdiArgumentToArc;
			}
		}
	}
}
//------------------------------end--------------------------------------------

void KS_CfgAxisSampleParam(StSampleParam i_stStSampleParam)//(*套色精采样方式@=0 原来的20mm采样| =1 双眼采样所有色标@单个波门*)
{

	int16_t iRtn,iRtn1,iRtn2;
	//i_stStSampleParam.ctl = 7;
	//i_stStSampleParam.motorPulse = 16777216;
	iRtn=GT_RN_SampleSetSampleParam(&i_stStSampleParam, aiCfgData);
	stStSampleParam_UpParam= i_stStSampleParam;

	//刷新采样参数
	iRtn1=GTD_SampleParamUpda(1, aiCfgData);//awTimeTest[2] = TIM2->CNT;
	stStSampleParam_Updata= i_stStSampleParam;

	iRtn2=GT_RN_SampleRoundUpdata();
	stStSampleParam_GN = i_stStSampleParam;

	//无意义，只是为了消除警告
	iRtn++;
	iRtn1++;
	iRtn2++;
}

uint16_t KS_CRC(uint8_t* i_pbyBuf,uint32_t i_dwLen,uint32_t* i_pdwSumResult)
{
	uint32_t dwN					;
	uint16_t wMask				;
	uint16_t wResult			;
	uint32_t dwSumResult		;
	uint8_t* pbyTemp			;
	//(* This mysterious table is just the CRC OF each possible uint8_t.  It can be
	///* computed using the standard bit-AT-a-TIME methods.  The polynomial can
	///* be seen in entry 128, 0x8408.  This corresponds TO x^0 + x^5 + x^12.
	///* ADD the implicit x^16, AND you have the standard CRC-CCITT.|*)
	uint16_t gc_awDictCRC[256]=
		{0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
		0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
		0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
		0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
		0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
		0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
		0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
		0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
		0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
		0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
		0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
		0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
		0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
		0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
		0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
		0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
		0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
		0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
		0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
		0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
		0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
		0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
		0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
		0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
		0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
		0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
		0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
		0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
		0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
		0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
		0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
		0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78};

//---------------------定义结束---------------------------//
	pbyTemp= i_pbyBuf;
	wResult= 0;
	dwSumResult= 0;//(*Rev. han.dp@2017年3月6日 14:47:20 增加一个文件的累加和,单字节累加存放到dword类型中,约最大15MB数据多*)
	for(dwN=0;dwN<i_dwLen;dwN++)
	{
		dwSumResult= dwSumResult+(*pbyTemp);//(*Rev. han.dp@2017年3月6日 14:48:51*)
		wMask= gc_awDictCRC[(int16_t)((wResult ^ (uint16_t)(*pbyTemp)) & 0xFF)];
		wResult= wMask ^ wResult>>8;
		pbyTemp= pbyTemp+1;
	}
	if(i_pdwSumResult!=0)
	{
		*i_pdwSumResult= dwSumResult;
	}
	return wResult;//CRC结果
}

uint16_t KS_GetNumOfDwordUsed(uint32_t i_dwBytesNum)
{
	uint16_t wResult;
	wResult=(uint16_t)(i_dwBytesNum>>2);
	if((i_dwBytesNum % sizeof(uint32_t))!=0)
	{
		wResult++;
	}
	return wResult;
}

uint8_t KS_IsValidUnitNR(int16_t i_iUnitNR)
{
	uint8_t xResult;
	xResult= (i_iUnitNR>=1 && i_iUnitNR<=16);
	return xResult;
}

//2025.7.29.180640|wei.n|+
void KS_FB_FE_COMM_MASTER_INT(	StGlobalParam* i_pstStGlobalParam,
								StParam_Mailbox* i_pstStParam_Mailbox_Input,
								StPdu_Up_05* i_pstStPdu_Up_05,
								unsigned char* i_pbyNum_Pdu_Up)
{
	if (i_pstStGlobalParam!=0)
	{
		//2025.8.01.151342|wei.n|

		i_pstStParam_Mailbox_Input->iGateSa = i_pstStGlobalParam->iGateSa;
		i_pstStParam_Mailbox_Input->iGateSaEx = i_pstStGlobalParam->iGateSaEx;
		i_pstStParam_Mailbox_Input->rAdjust_V = i_pstStGlobalParam->rAdjust_V;
		i_pstStParam_Mailbox_Input->rAdjust_H = i_pstStGlobalParam->rAdjust_H;
		i_pstStParam_Mailbox_Input->dwFlag_Ctl = i_pstStGlobalParam->dwFlag_Ctl;
		i_pstStParam_Mailbox_Input->dwFlag_Sts = i_pstStGlobalParam->dwFlag_Sts;
		i_pstStParam_Mailbox_Input->wButtonFun_Lamp = i_pstStGlobalParam->wButtonFun;
		//2025.11.07.151804//xi.hy+
		i_pstStParam_Mailbox_Input->wSwitchFun = i_pstStGlobalParam->wSwitchFun;
		i_pstStParam_Mailbox_Input->rStep_Pressure_Prn_Net = i_pstStGlobalParam->rStep_Pressure_Prn_Net;
		i_pstStParam_Mailbox_Input->rLong_Step_Roller_Pressure = i_pstStGlobalParam->rLong_Step_Roller_Pressure;
		i_pstStParam_Mailbox_Input->rShort_Step_Roller_Pressure = i_pstStGlobalParam->rShort_Step_Roller_Pressure;
		i_pstStParam_Mailbox_Input->wAirInletWindDoorValue = i_pstStGlobalParam->wAirInletWindDoorValue;
		i_pstStParam_Mailbox_Input->wAirExhaustWindDoorValue = i_pstStGlobalParam->wAirExhaustWindDoorValue;
		i_pstStParam_Mailbox_Input->wAirReturnWindDoorValue = i_pstStGlobalParam->wAirReturnWindDoorValue;
		i_pstStParam_Mailbox_Input->dwCtlBits_UnitBaseCraft = i_pstStGlobalParam->dwCtlBits_UnitBaseCraft;
		i_pstStParam_Mailbox_Input->wHz_UnitInkRoller_ManuallySet = i_pstStGlobalParam->wHz_UnitInkRoller_ManuallySet;
		i_pstStParam_Mailbox_Input->wCoeff_UnitInkRoller_Auto = i_pstStGlobalParam->wCoeff_UnitInkRoller_Auto;
		i_pstStParam_Mailbox_Input->wHz_UnitScraper_ManuallySet = i_pstStGlobalParam->wHz_UnitScraper_ManuallySet;
		i_pstStParam_Mailbox_Input->wCoeff_UnitScraper_Auto = i_pstStGlobalParam->wCoeff_UnitScraper_Auto;
		i_pstStParam_Mailbox_Input->wHz_UnitHotWind = i_pstStGlobalParam->wHz_UnitHotWind ;
		i_pstStParam_Mailbox_Input->wHz_UnitHotWind_2 = i_pstStGlobalParam->wHz_UnitHotWind_2;
		i_pstStParam_Mailbox_Input->wSV_UnitTemCtl = i_pstStGlobalParam->wSV_UnitTemCtl;
		i_pstStParam_Mailbox_Input->wUnit_output_I = i_pstStGlobalParam->wUnit_Output_I;
		i_pstStParam_Mailbox_Input->wUnit_output_II = i_pstStGlobalParam->wUnit_Output_II ;
		i_pstStParam_Mailbox_Input->bySignalSelect = i_pstStGlobalParam->bySignalSelect;
		i_pstStParam_Mailbox_Input->rOffset_T1 = i_pstStGlobalParam->rOffset_T1;
		i_pstStParam_Mailbox_Input->rSource_Light_T1 = i_pstStGlobalParam->rSource_Light_T1;
		i_pstStParam_Mailbox_Input->rBias_T1 = i_pstStGlobalParam->rBias_T1;
		i_pstStParam_Mailbox_Input->rBrightness_Light_T1 = i_pstStGlobalParam->rBrightness_Light_T1;
		i_pstStParam_Mailbox_Input->rOffset_T2 = i_pstStGlobalParam->rOffset_T2 ;
		i_pstStParam_Mailbox_Input->rSource_Light_T2 = i_pstStGlobalParam->rSource_Light_T2;
		i_pstStParam_Mailbox_Input->rBias_T2 = i_pstStGlobalParam->rBias_T2;
		i_pstStParam_Mailbox_Input->rBrightness_Light_T2 = i_pstStGlobalParam->rBrightness_Light_T2;
		//2026.06.30.102302屏蔽@主站已去掉，同步修改
		//2025.7.26.112125|wei.n|+
//		i_pstStParam_Mailbox_Input->wUpAdjButton_Count = i_pstStGlobalParam->wUpAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wDnAdjButton_Count = i_pstStGlobalParam->wDnAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wLeftAdjButton_Count = i_pstStGlobalParam->wLeftAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wRightAdjButton_Count = i_pstStGlobalParam->wRightAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wAlarmButton_Count = i_pstStGlobalParam->wAlarmButton_Count;
		//2021.10.27.093803新增奥特马兼容
		i_pstStParam_Mailbox_Input->rHz_AxisAirBlowning_ManuallySet = i_pstStGlobalParam->wHz_AxisAirBlowning_ManuallySet/100.0;
		i_pstStParam_Mailbox_Input->rHz_AxisAirExhaust_ManuallySet = i_pstStGlobalParam->wHz_AxisAirExhaust_ManuallySet/100.0;
		//2026.06.30.102302屏蔽@主站已去掉，同步修改
//		i_pstStParam_Mailbox_Input->wAccButton_Count = i_pstStGlobalParam->wAccButton_Count;
//		i_pstStParam_Mailbox_Input->wDecButton_Count = i_pstStGlobalParam->wDecButton_Count;

		//2026.2.2.195653+
		i_pstStParam_Mailbox_Input->wSlaveBtn_HMI = i_pstStGlobalParam->wSlaveBtn_HMI;
		i_pstStParam_Mailbox_Input->wSlaveBtn_HMI2 = i_pstStGlobalParam->wSlaveBtn_HMI2;
		i_pstStParam_Mailbox_Input->wButtonAndSwitch_ChaoXu = i_pstStGlobalParam->wButtonAndSwitch_ChaoXu;
		//2026.02.07.145316+
		i_pstStParam_Mailbox_Input->rStep_Pressure_Prn_Net = i_pstStGlobalParam->rStep_Pressure_Prn_Net;
		//2026.02.10.111303
		i_pstStParam_Mailbox_Input->iStep_HorMove_Use = i_pstStGlobalParam->iStep_HorMove_Use;
		//2026.03.18.151546 xi.hy
		//(*2026.04.01.164300||wang.xy屏蔽i_pstStGlobalParam->xFlag_GiveWaveWidth做在从站发送里*)
		//KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,i_pstStGlobalParam->xFlag_GiveWaveWidth,6);
		i_pstStParam_Mailbox_Input->wState_FiberMove = i_pstStGlobalParam->wState_FiberMove;
		i_pstStParam_Mailbox_Input->wAlarm_FiberMove = i_pstStGlobalParam->wAlarm_FiberMove;
		i_pstStParam_Mailbox_Input->iFiberMoveDistanceIn = (int16_t)(i_pstStGlobalParam->rDistanceIn_FiberMove*10.0);
		/*@AI 2026.11.17.160000//1632: 主站邮箱边界显式饱和(原裸cast超程float→int16为未定义行为/回绕,
		 * ×10口径±3276.7mm=邮箱int16物理极限, 与人机通道同款夹紧) */
		{
			float fPosUp = i_pstStGlobalParam->rPosCur_FiberMove * 10.0f;
			if (fPosUp > 32767.0f)
				fPosUp = 32767.0f;
			else if (fPosUp < -32768.0f)
				fPosUp = -32768.0f;
			i_pstStParam_Mailbox_Input->iPosCur_FiberMove = (int16_t)fPosUp;
		}
		//2026.12.22 密度法挪动量借用本邮箱字(主站 rWidth_FindMarkCenter): xFlag_ShiftValid=1(随PDU05 bit7上传)时放 点数-DENSITY_MAILBOX_BIAS(恒为负), 否则发原来的rWaveWidth(mm×100)
		i_pstStParam_Mailbox_Input->iWidth_FindMarkCenter = i_pstStGlobalParam->xFlag_ShiftValid
			? (int16_t)(i_pstStGlobalParam->nShiftToSparse - DENSITY_MAILBOX_BIAS)
			: (int16_t)(i_pstStGlobalParam->rWaveWidth*100.0);
		//2026.05.08.102319
		i_pstStParam_Mailbox_Input->iStsSlave_FiberMove=i_pstStGlobalParam->iStsSlave_FiberMove;
		//2026.05.28.183558
		i_pstStParam_Mailbox_Input->iFiberMoveBasePosFromSlave=(int16_t)(i_pstStGlobalParam->rFiberMoveBasePosFromSlave*10.0);

		//2025.09.12.162419//xi.hy//增加纵向、横向快速对版量通讯值
		//横向快速对版
		int16_t iJourney_HorzRapidAdjust_Tmp=0;
		uint32_t dwPlateAdjustmentProf_Tmp =0;
		if(i_pstStGlobalParam->iJourney_HorzRapidAdjust!=0)
		{
			iJourney_HorzRapidAdjust_Tmp= i_pstStGlobalParam->iJourney_HorzRapidAdjust;
			i_pstStGlobalParam->iJourney_HorzRapidAdjust= 0;
		}
		//纵向快速对版
		if(i_pstStGlobalParam->dwPlateAdjustmentProf!=0)
		{
			dwPlateAdjustmentProf_Tmp=((i_pstStGlobalParam->dwPlateAdjustmentProf)<<8)|((uint32_t)(i_pstStGlobalParam->byAxisId));
			i_pstStGlobalParam->dwPlateAdjustmentProf=0;
		}
		i_pstStParam_Mailbox_Input->dwPlateAdjustmentProf=dwPlateAdjustmentProf_Tmp;

		i_pstStParam_Mailbox_Input->iRapidAdjProf_h=iJourney_HorzRapidAdjust_Tmp;


		if (i_pbyNum_Pdu_Up!=0 &&i_pstStPdu_Up_05!=0)
		{
			*i_pbyNum_Pdu_Up=5;
			i_pstStPdu_Up_05->dwSlaveVer= DWVERSION;
			i_pstStPdu_Up_05->wHz_UnitInkRoller_CurrrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitInkRoller_CurrRD;
			i_pstStPdu_Up_05->wSts_UnitInkRoller= i_pstStGlobalParam->wSts_UnitInkRoller;
			i_pstStPdu_Up_05->wHz_UnitScraper_CurrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitScraper_CurrRD;
			i_pstStPdu_Up_05->wSTS_UnitScraper= i_pstStGlobalParam->wSts_UnitScraper;
			i_pstStPdu_Up_05->wHz_UnitHotWind_CurrRD= (uint16_t)i_pstStGlobalParam->rHz_UnitHotWind_CurrRD;
			i_pstStPdu_Up_05->wSTS_UnitHotWind= i_pstStGlobalParam->wSts_UnitHotWind;
			i_pstStPdu_Up_05->wHz_UnitHotWind2_CurrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitHotWind2_CurrRD;
			i_pstStPdu_Up_05->wSTS_UnitHotWind_2= i_pstStGlobalParam->wSts_UnitHotWind_2;
			i_pstStGlobalParam->byCnt_Comm++;
			i_pstStPdu_Up_05->byCnt_Comm= i_pstStGlobalParam->byCnt_Comm;
			// -----------------------------------------------------------------
			// 2025.7.26.141658|wei.n|+
			i_pstStPdu_Up_05->iEncValue_Hor=i_pstStGlobalParam->iEncValue_Hor;
			//2025.6.5.142719+ 通讯内容修改
			uint16_t wTmpSts = 0;
			SetBit(i_pstStGlobalParam->xEncValueIsValid,wTmpSts,0); //写入到第0bit
			i_pstStPdu_Up_05->byStsBit2=(uint8_t)wTmpSts;

			uint16_t wTemp = 0;
			wTemp = SetBit(i_pstStGlobalParam->xPulse_Outing,wTemp,0);//函数只支持word的写入bit@脉冲输出中
			wTemp = SetBit(i_pstStGlobalParam->xInkGrooveInPos,wTemp,1);//函数只支持word的写入bit@到位标志
			//将输出状态写入到.\2 .\3为(0--3)
			if(i_pstStGlobalParam->byPulseOutSts == 0)
			{
				wTemp = SetBit(FALSE,wTemp,2);
				wTemp = SetBit(FALSE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 1 || i_pstStGlobalParam->byPulseOutSts == 255)
			{
				wTemp = SetBit(TRUE,wTemp,2);
				wTemp = SetBit(FALSE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 2)
			{
				wTemp = SetBit(FALSE,wTemp,2);
				wTemp = SetBit(TRUE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 3)
			{
				wTemp = SetBit(TRUE,wTemp,2);
				wTemp = SetBit(TRUE,wTemp,3);
			}
			i_pstStPdu_Up_05->byStsBit=(uint8_t)wTemp;//只取低8bit;
			i_pstStPdu_Up_05->wPulse_Rd=i_pstStGlobalParam->wPulse_Rd;
			//----------------------------------------------------------------------

			//2025.11.13.102259|增加基线、峰值上传
			i_pstStPdu_Up_05->uiBaseUse_t1= i_pstStGlobalParam->auiBase_Use[0];
			i_pstStPdu_Up_05->uiBaseUse_t2= i_pstStGlobalParam->auiBase_Use[1];
			i_pstStPdu_Up_05->uiPeakValue_t1= i_pstStGlobalParam->uiPeakValue_t1;
			i_pstStPdu_Up_05->uiPeakValue_t2= i_pstStGlobalParam->uiPeakValue_t2;

			/*@AI 2026.12.07.170000//纵横向置信度上传主站(主站计算用, 用户令横纵向都发):
			 *ARM算出的置信度是纵/横拼接的打包字dynaData_WO_Ex.wConfPack(高8位=纵向|低8位=横向, 各0~100),
			 *整字直传不再拆包, 主站自行拆字节: 纵=值>>8, 横=值&0xFF;
			 *打包字由KS_SetData_485每拍先于本函数刷新(app.c:569先于618, 时序保证新鲜), 见modbus485.c置信度段;
			 *置信度模块关闭(KS_USE_CONF_ERR=0)时打包字恒0→本字段发0, 与人机显示口径一致;
			 *值域0x0000~0x6464, int16强转无溢出; 整结构体memcpy上线(见KS_FB_FE_COMM_MASTER), 字段位置未动=线上字节布局不变 */
			i_pstStPdu_Up_05->iConfpackVH= (int16_t)g_stVisuCommData.dynaData_WO_Ex.wConfPack;

			//(*2026.01.27.151431||wang.xy全自动套印*)
			i_pstStPdu_Up_05->iCurLabelPos = i_pstStGlobalParam->iCurLabelPos;
			i_pstStPdu_Up_05->iPreLabelPos = i_pstStGlobalParam->iPreLabelPos;
			wTemp = 0;
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindFirstSuccess,wTemp,0);//写入到第0bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindPreSuccess,wTemp,1);//写入到第1bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindCurDone,wTemp,2);//写入到第2bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_GiveWaveWidth,wTemp,3);//宽度得到完成
			wTemp = SetBit(i_pstStGlobalParam ->xFind_IDLE,wTemp,4);//当前状态机空闲
			wTemp = SetBit(i_pstStGlobalParam->xFlag_ShiftValid,wTemp,7);//2026.12.22 密度法挪动量有效(主站看到本位才去读邮箱 rWidth_FindMarkCenter)
			i_pstStPdu_Up_05->byFlag_CommFromSlave = wTemp;
			i_pstStPdu_Up_05->byDetectedSignalCount = i_pstStGlobalParam->byDetectedSignalCount;
			i_pstStPdu_Up_05->byMarkStep = i_pstStGlobalParam->byMarkStep;//当前全自动套印步骤
			i_pstStPdu_Up_05->byWidthRS = i_pstStGlobalParam->byWidthRS;
		}
	}
}

//2026.12.7.170738 调整接口函数@兼容多种pdu up数据
void KS_FB_FE_COMM_MASTER_INT_V2(	StGlobalParam* i_pstStGlobalParam,
								StParam_Mailbox* i_pstStParam_Mailbox_Input,
								uint8_t i_pauiPduUpPayload[],//pdu上行动态数据
								unsigned char* i_pbyNum_Pdu_Up)
{
	//mail数据处理
	if (i_pstStGlobalParam!=0)
	{
		//2025.8.01.151342|wei.n|

		i_pstStParam_Mailbox_Input->iGateSa = i_pstStGlobalParam->iGateSa;
		i_pstStParam_Mailbox_Input->iGateSaEx = i_pstStGlobalParam->iGateSaEx;
		i_pstStParam_Mailbox_Input->rAdjust_V = i_pstStGlobalParam->rAdjust_V;
		i_pstStParam_Mailbox_Input->rAdjust_H = i_pstStGlobalParam->rAdjust_H;
		i_pstStParam_Mailbox_Input->dwFlag_Ctl = i_pstStGlobalParam->dwFlag_Ctl;
		i_pstStParam_Mailbox_Input->dwFlag_Sts = i_pstStGlobalParam->dwFlag_Sts;
		i_pstStParam_Mailbox_Input->wButtonFun_Lamp = i_pstStGlobalParam->wButtonFun;
		//2025.11.07.151804//xi.hy+
		i_pstStParam_Mailbox_Input->wSwitchFun = i_pstStGlobalParam->wSwitchFun;
		i_pstStParam_Mailbox_Input->rStep_Pressure_Prn_Net = i_pstStGlobalParam->rStep_Pressure_Prn_Net;
		i_pstStParam_Mailbox_Input->rLong_Step_Roller_Pressure = i_pstStGlobalParam->rLong_Step_Roller_Pressure;
		i_pstStParam_Mailbox_Input->rShort_Step_Roller_Pressure = i_pstStGlobalParam->rShort_Step_Roller_Pressure;
		i_pstStParam_Mailbox_Input->wAirInletWindDoorValue = i_pstStGlobalParam->wAirInletWindDoorValue;
		i_pstStParam_Mailbox_Input->wAirExhaustWindDoorValue = i_pstStGlobalParam->wAirExhaustWindDoorValue;
		i_pstStParam_Mailbox_Input->wAirReturnWindDoorValue = i_pstStGlobalParam->wAirReturnWindDoorValue;
		i_pstStParam_Mailbox_Input->dwCtlBits_UnitBaseCraft = i_pstStGlobalParam->dwCtlBits_UnitBaseCraft;
		i_pstStParam_Mailbox_Input->wHz_UnitInkRoller_ManuallySet = i_pstStGlobalParam->wHz_UnitInkRoller_ManuallySet;
		i_pstStParam_Mailbox_Input->wCoeff_UnitInkRoller_Auto = i_pstStGlobalParam->wCoeff_UnitInkRoller_Auto;
		i_pstStParam_Mailbox_Input->wHz_UnitScraper_ManuallySet = i_pstStGlobalParam->wHz_UnitScraper_ManuallySet;
		i_pstStParam_Mailbox_Input->wCoeff_UnitScraper_Auto = i_pstStGlobalParam->wCoeff_UnitScraper_Auto;
		i_pstStParam_Mailbox_Input->wHz_UnitHotWind = i_pstStGlobalParam->wHz_UnitHotWind ;
		i_pstStParam_Mailbox_Input->wHz_UnitHotWind_2 = i_pstStGlobalParam->wHz_UnitHotWind_2;
		i_pstStParam_Mailbox_Input->wSV_UnitTemCtl = i_pstStGlobalParam->wSV_UnitTemCtl;
		i_pstStParam_Mailbox_Input->wUnit_output_I = i_pstStGlobalParam->wUnit_Output_I;
		i_pstStParam_Mailbox_Input->wUnit_output_II = i_pstStGlobalParam->wUnit_Output_II ;
		i_pstStParam_Mailbox_Input->bySignalSelect = i_pstStGlobalParam->bySignalSelect;
		i_pstStParam_Mailbox_Input->rOffset_T1 = i_pstStGlobalParam->rOffset_T1;
		i_pstStParam_Mailbox_Input->rSource_Light_T1 = i_pstStGlobalParam->rSource_Light_T1;
		i_pstStParam_Mailbox_Input->rBias_T1 = i_pstStGlobalParam->rBias_T1;
		i_pstStParam_Mailbox_Input->rBrightness_Light_T1 = i_pstStGlobalParam->rBrightness_Light_T1;
		i_pstStParam_Mailbox_Input->rOffset_T2 = i_pstStGlobalParam->rOffset_T2 ;
		i_pstStParam_Mailbox_Input->rSource_Light_T2 = i_pstStGlobalParam->rSource_Light_T2;
		i_pstStParam_Mailbox_Input->rBias_T2 = i_pstStGlobalParam->rBias_T2;
		i_pstStParam_Mailbox_Input->rBrightness_Light_T2 = i_pstStGlobalParam->rBrightness_Light_T2;
		//2026.06.30.102302屏蔽@主站已去掉，同步修改
		//2025.7.26.112125|wei.n|+
//		i_pstStParam_Mailbox_Input->wUpAdjButton_Count = i_pstStGlobalParam->wUpAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wDnAdjButton_Count = i_pstStGlobalParam->wDnAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wLeftAdjButton_Count = i_pstStGlobalParam->wLeftAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wRightAdjButton_Count = i_pstStGlobalParam->wRightAdjButton_Count;
//		i_pstStParam_Mailbox_Input->wAlarmButton_Count = i_pstStGlobalParam->wAlarmButton_Count;
		//2021.10.27.093803新增奥特马兼容
		i_pstStParam_Mailbox_Input->rHz_AxisAirBlowning_ManuallySet = i_pstStGlobalParam->wHz_AxisAirBlowning_ManuallySet/100.0;
		i_pstStParam_Mailbox_Input->rHz_AxisAirExhaust_ManuallySet = i_pstStGlobalParam->wHz_AxisAirExhaust_ManuallySet/100.0;
		//2026.06.30.102302屏蔽@主站已去掉，同步修改
//		i_pstStParam_Mailbox_Input->wAccButton_Count = i_pstStGlobalParam->wAccButton_Count;
//		i_pstStParam_Mailbox_Input->wDecButton_Count = i_pstStGlobalParam->wDecButton_Count;

		//2026.2.2.195653+
		i_pstStParam_Mailbox_Input->wSlaveBtn_HMI = i_pstStGlobalParam->wSlaveBtn_HMI;
		i_pstStParam_Mailbox_Input->wSlaveBtn_HMI2 = i_pstStGlobalParam->wSlaveBtn_HMI2;
		i_pstStParam_Mailbox_Input->wButtonAndSwitch_ChaoXu = i_pstStGlobalParam->wButtonAndSwitch_ChaoXu;
		//2026.02.07.145316+
		i_pstStParam_Mailbox_Input->rStep_Pressure_Prn_Net = i_pstStGlobalParam->rStep_Pressure_Prn_Net;
		//2026.02.10.111303
		i_pstStParam_Mailbox_Input->iStep_HorMove_Use = i_pstStGlobalParam->iStep_HorMove_Use;
		//2026.03.18.151546 xi.hy
		//(*2026.04.01.164300||wang.xy屏蔽i_pstStGlobalParam->xFlag_GiveWaveWidth做在从站发送里*)
		//KSSetDataBit(&i_pstStGlobalParam->wState_FiberMove,i_pstStGlobalParam->xFlag_GiveWaveWidth,6);
		i_pstStParam_Mailbox_Input->wState_FiberMove = i_pstStGlobalParam->wState_FiberMove;
		i_pstStParam_Mailbox_Input->wAlarm_FiberMove = i_pstStGlobalParam->wAlarm_FiberMove;
		i_pstStParam_Mailbox_Input->iFiberMoveDistanceIn = (int16_t)(i_pstStGlobalParam->rDistanceIn_FiberMove*10.0);
		/*@AI 2026.11.17.160000//1632: 主站邮箱边界显式饱和(原裸cast超程float→int16为未定义行为/回绕,
		 * ×10口径±3276.7mm=邮箱int16物理极限, 与人机通道同款夹紧) */
		{
			float fPosUp = i_pstStGlobalParam->rPosCur_FiberMove * 10.0f;
			if (fPosUp > 32767.0f)
				fPosUp = 32767.0f;
			else if (fPosUp < -32768.0f)
				fPosUp = -32768.0f;
			i_pstStParam_Mailbox_Input->iPosCur_FiberMove = (int16_t)fPosUp;
		}
		//2026.12.22 密度法挪动量借用本邮箱字(主站 rWidth_FindMarkCenter): xFlag_ShiftValid=1(随PDU05 bit7上传)时放 点数-DENSITY_MAILBOX_BIAS(恒为负), 否则发原来的rWaveWidth(mm×100)
		i_pstStParam_Mailbox_Input->iWidth_FindMarkCenter = i_pstStGlobalParam->xFlag_ShiftValid
			? (int16_t)(i_pstStGlobalParam->nShiftToSparse - DENSITY_MAILBOX_BIAS)
			: (int16_t)(i_pstStGlobalParam->rWaveWidth*100.0);
		//2026.05.08.102319
		i_pstStParam_Mailbox_Input->iStsSlave_FiberMove=i_pstStGlobalParam->iStsSlave_FiberMove;
		//2026.05.28.183558
		i_pstStParam_Mailbox_Input->iFiberMoveBasePosFromSlave=(int16_t)(i_pstStGlobalParam->rFiberMoveBasePosFromSlave*10.0);

		//2025.09.12.162419//xi.hy//增加纵向、横向快速对版量通讯值
		//横向快速对版
		int16_t iJourney_HorzRapidAdjust_Tmp=0;
		uint32_t dwPlateAdjustmentProf_Tmp =0;
		if(i_pstStGlobalParam->iJourney_HorzRapidAdjust!=0)
		{
			iJourney_HorzRapidAdjust_Tmp= i_pstStGlobalParam->iJourney_HorzRapidAdjust;
			i_pstStGlobalParam->iJourney_HorzRapidAdjust= 0;
		}
		//纵向快速对版
		if(i_pstStGlobalParam->dwPlateAdjustmentProf!=0)
		{
			dwPlateAdjustmentProf_Tmp=((i_pstStGlobalParam->dwPlateAdjustmentProf)<<8)|((uint32_t)(i_pstStGlobalParam->byAxisId));
			i_pstStGlobalParam->dwPlateAdjustmentProf=0;
		}
		i_pstStParam_Mailbox_Input->dwPlateAdjustmentProf=dwPlateAdjustmentProf_Tmp;

		i_pstStParam_Mailbox_Input->iRapidAdjProf_h=iJourney_HorzRapidAdjust_Tmp;


		//pdu up 数据处理
		static uint8_t byCmdIdIndex = 0;//轮询索引@切忌多次调用。
		uint8_t abyPduUpIdList[2] = {5,6};//先支持2个 后面再说
		uint8_t byCmdNum = sizeof(abyPduUpIdList) / sizeof(abyPduUpIdList[0]);//命令的个数
		uint8_t byCmdId = 0;
		LP_StPdu_Up_05 pstStPdu_Up_05 = NULL;
		LP_StPdu_Up_06 pstStPdu_Up_06 = NULL;

		//轮询处理
		byCmdIdIndex += 1;
		if(byCmdIdIndex >= byCmdNum)
			byCmdIdIndex = 0;

		byCmdId = abyPduUpIdList[byCmdIdIndex];//byCmdIdIndex确保是合法的
		if(i_pbyNum_Pdu_Up != 0)
			*i_pbyNum_Pdu_Up=byCmdId;//输出

		//数据写入
		if(byCmdId == 5)//5#命令
		{
			pstStPdu_Up_05 = (LP_StPdu_Up_05) i_pauiPduUpPayload;

			pstStPdu_Up_05->dwSlaveVer= DWVERSION;
			pstStPdu_Up_05->wHz_UnitInkRoller_CurrrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitInkRoller_CurrRD;
			pstStPdu_Up_05->wSts_UnitInkRoller= i_pstStGlobalParam->wSts_UnitInkRoller;
			pstStPdu_Up_05->wHz_UnitScraper_CurrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitScraper_CurrRD;
			pstStPdu_Up_05->wSTS_UnitScraper= i_pstStGlobalParam->wSts_UnitScraper;
			pstStPdu_Up_05->wHz_UnitHotWind_CurrRD= (uint16_t)i_pstStGlobalParam->rHz_UnitHotWind_CurrRD;
			pstStPdu_Up_05->wSTS_UnitHotWind= i_pstStGlobalParam->wSts_UnitHotWind;
			pstStPdu_Up_05->wHz_UnitHotWind2_CurrRD=(uint16_t)i_pstStGlobalParam->rHz_UnitHotWind2_CurrRD;
			pstStPdu_Up_05->wSTS_UnitHotWind_2= i_pstStGlobalParam->wSts_UnitHotWind_2;
			i_pstStGlobalParam->byCnt_Comm++;
			pstStPdu_Up_05->byCnt_Comm= i_pstStGlobalParam->byCnt_Comm;
			// -----------------------------------------------------------------
			// 2025.7.26.141658|wei.n|+
			pstStPdu_Up_05->iEncValue_Hor=i_pstStGlobalParam->iEncValue_Hor;
			//2025.6.5.142719+ 通讯内容修改
			uint16_t wTmpSts = 0;
			SetBit(i_pstStGlobalParam->xEncValueIsValid,wTmpSts,0); //写入到第0bit
			pstStPdu_Up_05->byStsBit2=(uint8_t)wTmpSts;

			uint16_t wTemp = 0;
			wTemp = SetBit(i_pstStGlobalParam->xPulse_Outing,wTemp,0);//函数只支持word的写入bit@脉冲输出中
			wTemp = SetBit(i_pstStGlobalParam->xInkGrooveInPos,wTemp,1);//函数只支持word的写入bit@到位标志
			//将输出状态写入到.\2 .\3为(0--3)
			if(i_pstStGlobalParam->byPulseOutSts == 0)
			{
				wTemp = SetBit(FALSE,wTemp,2);
				wTemp = SetBit(FALSE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 1 || i_pstStGlobalParam->byPulseOutSts == 255)
			{
				wTemp = SetBit(TRUE,wTemp,2);
				wTemp = SetBit(FALSE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 2)
			{
				wTemp = SetBit(FALSE,wTemp,2);
				wTemp = SetBit(TRUE,wTemp,3);
			}
			else if (i_pstStGlobalParam->byPulseOutSts == 3)
			{
				wTemp = SetBit(TRUE,wTemp,2);
				wTemp = SetBit(TRUE,wTemp,3);
			}
			pstStPdu_Up_05->byStsBit=(uint8_t)wTemp;//只取低8bit;
			pstStPdu_Up_05->wPulse_Rd=i_pstStGlobalParam->wPulse_Rd;
			//----------------------------------------------------------------------

			//2025.11.13.102259|增加基线、峰值上传
			pstStPdu_Up_05->uiBaseUse_t1= i_pstStGlobalParam->auiBase_Use[0];
			pstStPdu_Up_05->uiBaseUse_t2= i_pstStGlobalParam->auiBase_Use[1];
			pstStPdu_Up_05->uiPeakValue_t1= i_pstStGlobalParam->uiPeakValue_t1;
			pstStPdu_Up_05->uiPeakValue_t2= i_pstStGlobalParam->uiPeakValue_t2;

			/*@AI 2026.12.07.170000//纵横向置信度上传主站(V2版: 与旧_INT同款填充, 自F4&H5_using合并V2后随迁至此——
			 *V2为现行调用路径, 旧_INT保留未调; 主站计算用, 用户令横纵向都发):
			 *整字直传打包字dynaData_WO_Ex.wConfPack(高8位=纵向|低8位=横向, 各0~100), 主站拆字节: 纵=值>>8, 横=值&0xFF */
			pstStPdu_Up_05->iConfpackVH= (int16_t)g_stVisuCommData.dynaData_WO_Ex.wConfPack;

			//(*2026.01.27.151431||wang.xy全自动套印*)
			pstStPdu_Up_05->iCurLabelPos = i_pstStGlobalParam->iCurLabelPos;
			pstStPdu_Up_05->iPreLabelPos = i_pstStGlobalParam->iPreLabelPos;
			wTemp = 0;
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindFirstSuccess,wTemp,0);//写入到第0bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindPreSuccess,wTemp,1);//写入到第1bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_FindCurDone,wTemp,2);//写入到第2bit
			wTemp = SetBit(i_pstStGlobalParam->xFlag_GiveWaveWidth,wTemp,3);//宽度得到完成
			wTemp = SetBit(i_pstStGlobalParam ->xFind_IDLE,wTemp,4);//当前状态机空闲
			wTemp = SetBit(i_pstStGlobalParam->xFlag_ShiftValid,wTemp,7);//2026.12.22 密度法挪动量有效(主站看到本位才去读邮箱 rWidth_FindMarkCenter)
			pstStPdu_Up_05->byFlag_CommFromSlave = wTemp;
			pstStPdu_Up_05->byDetectedSignalCount = i_pstStGlobalParam->byDetectedSignalCount;
			pstStPdu_Up_05->byMarkStep = i_pstStGlobalParam->byMarkStep;//当前全自动套印步骤
			pstStPdu_Up_05->byWidthRS = i_pstStGlobalParam->byWidthRS;

		}
		else if(byCmdId == 6)//6#命令
		{
			pstStPdu_Up_06 = (LP_StPdu_Up_06) i_pauiPduUpPayload;
			pstStPdu_Up_06->udiNetTime_GetFineSample = i_pstStGlobalParam->udiNetTime_GetFineSample;
			pstStPdu_Up_06->udiNetTime_CalcErr = i_pstStGlobalParam->udiNetTime_CalcErr;
			pstStPdu_Up_06->udiNetTime_Send2Main = i_pstStGlobalParam->udiNetTime_Send2Main;

		}
		//PDU UP END
	}
}

// 2025.7.30.140751|wei.n|+
void KS_FB_FE_COMM_MASTER_OUT(
		StGlobalParam* i_pstStGlobalParam,
		StParam_Mailbox* i_pstStParam_Mailbox_Output,
		unsigned char i_xFlag_Master_Change,
		unsigned char i_byNum_Pdu,
		StPdu_Dn_91 i_stStPdu_Dn_91,
		StPdu_Dn_92 i_stStPdu_Dn_92,
		StPdu_Dn_93 i_stStPdu_Dn_93,
		StPdu_Dn_94 i_stStPdu_Dn_94,
		StPdu_Dn_95 i_stStPdu_Dn_95)
{
	BYTE byTemp = 0;
	//2026.02.08.103330
	static int16_t iCount;
	if(i_xFlag_Master_Change)
	{
		iCount=iCount+1;
	}

	if(i_xFlag_Master_Change)
	{
		i_pstStGlobalParam->iGateSa 						= i_pstStParam_Mailbox_Output->iGateSa;
		i_pstStGlobalParam->iGateSaEx 						= i_pstStParam_Mailbox_Output->iGateSaEx;
		i_pstStGlobalParam->rAdjust_V 						= i_pstStParam_Mailbox_Output->rAdjust_V;
		i_pstStGlobalParam->rAdjust_H 						= i_pstStParam_Mailbox_Output->rAdjust_H;
#if KS_USE_WAVE_COMPLETION
		/* 即使两次精采样之间关掉又打开，也不能沿用上次补全的匹配结果或历史。 */
		if (KS_PHASE_ENABLED(i_pstStGlobalParam->dwFlag_Ctl ^ i_pstStParam_Mailbox_Output->dwFlag_Ctl))
		{
			g_stKsPhaseShadow.Valid = 0;
#if KS_PHASE_FUSION_ENABLE
			KS_PhaseFusionReset();
#endif
		}
#endif
		i_pstStGlobalParam->dwFlag_Ctl 						= i_pstStParam_Mailbox_Output->dwFlag_Ctl;
		//2026.5.27.102840//双极性根据设备类型区分
		if(i_pstStGlobalParam->xFlag_SlaveUseCmm_Pro)//使用月光宝盒Pro，默认双极性
		{
			KSSetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,1,9);//写入到轴参数中
		}
		i_pstStGlobalParam->dwFlag_Sts 						= i_pstStParam_Mailbox_Output->dwFlag_Sts;
		i_pstStGlobalParam->wButtonFun 						= i_pstStParam_Mailbox_Output->wButtonFun_Lamp;
		//2025.11.07.151824//xi.hy+
		i_pstStGlobalParam->wSwitchFun 					= i_pstStParam_Mailbox_Output->wSwitchFun;
		i_pstStGlobalParam->rStep_Pressure_Prn_Net 			= i_pstStParam_Mailbox_Output->rStep_Pressure_Prn_Net;
		i_pstStGlobalParam->rLong_Step_Roller_Pressure 		= i_pstStParam_Mailbox_Output->rLong_Step_Roller_Pressure;
		i_pstStGlobalParam->rShort_Step_Roller_Pressure 	= i_pstStParam_Mailbox_Output->rShort_Step_Roller_Pressure;
		i_pstStGlobalParam->wAirInletWindDoorValue 			= i_pstStParam_Mailbox_Output->wAirInletWindDoorValue;
		i_pstStGlobalParam->wAirExhaustWindDoorValue 		= i_pstStParam_Mailbox_Output->wAirExhaustWindDoorValue;
		i_pstStGlobalParam->wAirReturnWindDoorValue 		= i_pstStParam_Mailbox_Output->wAirReturnWindDoorValue;
		i_pstStGlobalParam->dwCtlBits_UnitBaseCraft 		= i_pstStParam_Mailbox_Output->dwCtlBits_UnitBaseCraft;
		i_pstStGlobalParam->wHz_UnitInkRoller_ManuallySet 	= i_pstStParam_Mailbox_Output->wHz_UnitInkRoller_ManuallySet;
		i_pstStGlobalParam->wCoeff_UnitInkRoller_Auto 		= i_pstStParam_Mailbox_Output->wCoeff_UnitInkRoller_Auto;
		i_pstStGlobalParam->wHz_UnitScraper_ManuallySet 	= i_pstStParam_Mailbox_Output->wHz_UnitScraper_ManuallySet;
		i_pstStGlobalParam->wCoeff_UnitScraper_Auto 		= i_pstStParam_Mailbox_Output->wCoeff_UnitScraper_Auto;
		i_pstStGlobalParam->wHz_UnitHotWind 				= i_pstStParam_Mailbox_Output->wHz_UnitHotWind;
		i_pstStGlobalParam->wHz_UnitHotWind_2 				= i_pstStParam_Mailbox_Output->wHz_UnitHotWind_2;
		i_pstStGlobalParam->wSV_UnitTemCtl 					= i_pstStParam_Mailbox_Output->wSV_UnitTemCtl;
		i_pstStGlobalParam->wUnit_Output_I 					= i_pstStParam_Mailbox_Output->wUnit_output_I;
		i_pstStGlobalParam->wUnit_Output_II					= i_pstStParam_Mailbox_Output->wUnit_output_II;
		i_pstStGlobalParam->bySignalSelect 					= i_pstStParam_Mailbox_Output->bySignalSelect;
		i_pstStGlobalParam->rOffset_T1    					= i_pstStParam_Mailbox_Output->rOffset_T1;
		i_pstStGlobalParam->rSource_Light_T1 				= i_pstStParam_Mailbox_Output->rSource_Light_T1;
		i_pstStGlobalParam->rBias_T1 						= i_pstStParam_Mailbox_Output->rBias_T1;
		i_pstStGlobalParam->rBrightness_Light_T1 			= i_pstStParam_Mailbox_Output->rBrightness_Light_T1;
		i_pstStGlobalParam->rOffset_T2 						= i_pstStParam_Mailbox_Output->rOffset_T2;
		i_pstStGlobalParam->rSource_Light_T2 				= i_pstStParam_Mailbox_Output->rSource_Light_T2;
		i_pstStGlobalParam->rBias_T2 						= i_pstStParam_Mailbox_Output->rBias_T2;
		i_pstStGlobalParam->rBrightness_Light_T2 			= i_pstStParam_Mailbox_Output->rBrightness_Light_T2;
		//2025.7.26.140642|wei.n|+
		i_pstStGlobalParam->wHz_AxisAirBlowning_ManuallySet	= i_pstStParam_Mailbox_Output->rHz_AxisAirBlowning_ManuallySet*100;
		i_pstStGlobalParam->wHz_AxisAirExhaust_ManuallySet	= i_pstStParam_Mailbox_Output->rHz_AxisAirExhaust_ManuallySet*100;


		//2026.2.2.195742+
		i_pstStGlobalParam->wSlaveBtn_HMI	= i_pstStParam_Mailbox_Output->wSlaveBtn_HMI;
		i_pstStGlobalParam->wSlaveBtn_HMI2	= i_pstStParam_Mailbox_Output->wSlaveBtn_HMI2;
		i_pstStGlobalParam->wButtonAndSwitch_ChaoXu	= i_pstStParam_Mailbox_Output->wButtonAndSwitch_ChaoXu;
		//2026.02.07.145329+
		 i_pstStGlobalParam->rStep_Pressure_Prn_Net=i_pstStParam_Mailbox_Output->rStep_Pressure_Prn_Net;
		 //2026.02.10.111342
		 i_pstStGlobalParam->iStep_HorMove_Use= i_pstStParam_Mailbox_Output->iStep_HorMove_Use;
		 //2026.03.18.151842 xi.hy
		 i_pstStGlobalParam->wState_FiberMove= i_pstStParam_Mailbox_Output->wState_FiberMove;
#if !BSP_CPU_H5/*@AI 2026.12.16.142847//xi.hy.AI//H5行走归ARM:报警 距离 位置 状态机 基准位置是ARM或人机产出的,主站回显不能再盖回来(F4是人机发给主站,照旧) */
		 i_pstStGlobalParam->wAlarm_FiberMove= i_pstStParam_Mailbox_Output->wAlarm_FiberMove;
		 i_pstStGlobalParam->rDistanceIn_FiberMove= (float)i_pstStParam_Mailbox_Output->iFiberMoveDistanceIn/10.0;
	/*@AI 2026.11.18.113000//xi.hy.AI//rPosCur下行覆写恢复(标准照抄, 双ARM合一方案B): 
	 *标准此行一直在(主站→ARM→人机基准位置显示链, F4老人机在用); 此前1632以"ARM独有真值"为由删除只对H5成立 */
	i_pstStGlobalParam->rPosCur_FiberMove = (float)i_pstStParam_Mailbox_Output->iPosCur_FiberMove/10.0;
#endif
		 /*@AI 2026.11.17.160000//1632: 删除主站下行对rPosCur_FiberMove的覆写——位置是ARM独有真值
		 * (编码器实时产, modbus485每拍重填), 主站镜像回写属"对端写者"类(纪律9)只会造成周期性瞬间污染;
		 * 全工程无消费方依赖该下行(StateMechine引用已注释), 移除后真值链单向干净 */
		 i_pstStGlobalParam->rWaveWidth = (float)i_pstStParam_Mailbox_Output->iWidth_FindMarkCenter/100.0;
#if !BSP_CPU_H5
		 i_pstStGlobalParam->iStsSlave_FiberMove = i_pstStParam_Mailbox_Output->iStsSlave_FiberMove;
		 //2026.05.28.1837034
		 i_pstStGlobalParam->rFiberMoveBasePosFromSlave = (float)i_pstStParam_Mailbox_Output->iFiberMoveBasePosFromSlave/10.0;
#endif

	}
	//2025.11.15.133149精采样数据滤波方式
	byTemp=0;
	byTemp= KSGetDataBit(&i_pstStGlobalParam->dwFlag_Sts,31);
	KSSetDataBit(&i_pstStGlobalParam->byMode_FineSamData_Filter,byTemp,0);
	byTemp=0;
	byTemp= KSGetDataBit(&i_pstStGlobalParam->dwFlag_Sts,30);
	KSSetDataBit(&i_pstStGlobalParam->byMode_FineSamData_Filter,byTemp,1);


	switch(i_byNum_Pdu)
	{
	case 91:
		i_pstStGlobalParam->byAxisId= i_stStPdu_Dn_91.byUnitId & 0x7F;//最高位是系ID，其他用作轴ID
		i_pstStGlobalParam->byGrpId= i_stStPdu_Dn_91.byUnitId>>7;
		i_pstStGlobalParam->rGirth_Sam= i_stStPdu_Dn_91.rGirth_Sam;
		i_pstStGlobalParam->uiNum_Sam= i_stStPdu_Dn_91.uiNum_Sam;
		i_pstStGlobalParam->uiDen_Sam= i_stStPdu_Dn_91.uiDen_Sam;
		i_pstStGlobalParam->byCurrUsrLevel= i_stStPdu_Dn_91.byCurrUsrLevel;
		i_pstStGlobalParam->iCompanyId= i_stStPdu_Dn_91.iCompanyId;
		i_pstStGlobalParam->byLanguageId= i_stStPdu_Dn_91.byLanguageId;
		i_pstStGlobalParam->byMinutes_ScrAutoSleep= i_stStPdu_Dn_91.byMinutes_ScrAutoSleep;
		i_pstStGlobalParam->wUnit_Input_I= i_stStPdu_Dn_91.wUnit_input_I;
		i_pstStGlobalParam->wUnit_Input_II= i_stStPdu_Dn_91.wUnit_input_II;
		i_pstStGlobalParam->wUnit_Input_III= i_stStPdu_Dn_91.wUnit_input_III;
		i_pstStGlobalParam->rVelocity= i_stStPdu_Dn_91.wVel_Axis/10.0;
		i_pstStGlobalParam->rVel_Grp= i_stStPdu_Dn_91.wVelocity/10.0;
		//2025.7.26.95052|wei.n|+
/*		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,0);//整机波门锁
		i_pstStGlobalParam->dwFlag_Ctl = SetBit_DWORD(byTemp,i_pstStGlobalParam->dwFlag_Ctl,10);
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,1);//整机纵向自动
		i_pstStGlobalParam->wCtlSwitchRef = SetBit(byTemp,i_pstStGlobalParam->wCtlSwitchRef,2);
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,2);//整机横向自动
		i_pstStGlobalParam->wCtlSwitchRef = SetBit(byTemp,i_pstStGlobalParam->wCtlSwitchRef,3);
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,3);//整机报警开关
		i_pstStGlobalParam->wCtlSwitchRef = SetBit(byTemp,i_pstStGlobalParam->wCtlSwitchRef,0);
		i_pstStGlobalParam->xMachineRev = GetBit(i_stStPdu_Dn_91.wComplexBit,4);//整机报警开关
		i_pstStGlobalParam->xUnitRev = GetBit(i_stStPdu_Dn_91.wComplexBit,5);//整机报警开关
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,6);//放料当前轴
		i_pstStGlobalParam->wUwRwAxisProf = SetBit(byTemp,i_pstStGlobalParam->wUwRwAxisProf,0);
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,7);//收料当前轴
		i_pstStGlobalParam->wUwRwAxisProf = SetBit(byTemp,i_pstStGlobalParam->wUwRwAxisProf,1);
		i_pstStGlobalParam->xThisUnitEna = GetBit(i_stStPdu_Dn_91.wComplexBit,8); // 套色使能
		i_pstStGlobalParam->xFlag_Print = GetBit(i_stStPdu_Dn_91.wComplexBit,9);   // 印刷标志
		byTemp = GetBit(i_stStPdu_Dn_91.wComplexBit,14);//是否双收双放
*/
		i_pstStGlobalParam->wMachineArchitectureRef = SetBit(byTemp,i_pstStGlobalParam->wMachineArchitectureRef,0);
		i_pstStGlobalParam->wAxis_RollerDn = i_stStPdu_Dn_91.wAxis_RollerDn;
		i_pstStGlobalParam->wAxis_Alarm = i_stStPdu_Dn_91.dwAlarmCode ;
		i_pstStGlobalParam->wComplexFlag_AxisInchRunning = i_stStPdu_Dn_91.wComplexFlag_AxisInching;
		i_pstStGlobalParam->wComplexFlag_AxisLinkage = i_stStPdu_Dn_91.wComplexFlag_Linkage;
		//2026.04.11.081948
		i_pstStGlobalParam->wComplexFlag_Estop = i_stStPdu_Dn_91.wComplexFlag_Estop;

		i_pstStGlobalParam->wSts_HorzManuPreReg= i_stStPdu_Dn_91.wSts_HorzManuPreReg;
		i_pstStGlobalParam->iPos_HorzManuPreReg= i_stStPdu_Dn_91.iPos_HorzManuPreReg;
		//2025.7.26.95052|wei.n|+
		i_pstStGlobalParam->bySts_Flag=i_stStPdu_Dn_91.bySts_Flag;

		//2025.09.12.151850//xi.hy
		i_pstStGlobalParam->bySts_Machine=i_stStPdu_Dn_91.bySts_Machine;
		i_pstStGlobalParam->byStsV= i_stStPdu_Dn_91.byErrSts_V;
		//接收完直接处理
		i_pstStGlobalParam->xFlag_Print=KSGetDataBit(&i_pstStGlobalParam->bySts_Machine,0);
		i_pstStGlobalParam->iDeviceType=KSGetDataBit(&i_pstStGlobalParam->bySts_Machine,1);
		i_pstStGlobalParam->xLocalAxisRollerDn=KSGetDataBit(&i_pstStGlobalParam->wAxis_RollerDn,i_pstStGlobalParam->byAxisId-1);
		i_pstStGlobalParam->xLocalAxisLinkage=KSGetDataBit(&i_pstStGlobalParam->wComplexFlag_AxisLinkage,i_pstStGlobalParam->byAxisId-1);
		//2026.04.11.081600
		i_pstStGlobalParam->xLocalAxisEstop=KSGetDataBit(&i_pstStGlobalParam->wComplexFlag_Estop,i_pstStGlobalParam->byAxisId-1);
		//低通滤波频率|2025.11.15.133129
		i_pstStGlobalParam->uilowpasscutoff_hz= i_stStPdu_Dn_91.uilowpasscutoff_hz;
		break;
	case 92:
		i_pstStGlobalParam->xFlag_Gate_Double=GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,6); //2025.06.19.101906//重新配置采样
		i_pstStGlobalParam->iCurveViewMaxRange= i_stStPdu_Dn_92.iCurveViewMaxRange;
		i_pstStGlobalParam->bySignalGain= i_stStPdu_Dn_92.bySignalGain;
		i_pstStGlobalParam->byMarkTypeId= i_stStPdu_Dn_92.byMarkTypeId;
		i_pstStGlobalParam->byMarkArrangeModal= i_stStPdu_Dn_92.byMarkArrangeModalId;
		i_pstStGlobalParam->byFakeThreshold_V= i_stStPdu_Dn_92.byFakeThreshold_V;
		i_pstStGlobalParam->byFakeThreshold_H= i_stStPdu_Dn_92.byFakeThreshold_H;
		i_pstStGlobalParam->rAlarm_V= i_stStPdu_Dn_92.rAlarm_V;
		i_pstStGlobalParam->rAlarm_H= i_stStPdu_Dn_92.rAlarm_H;
		i_pstStGlobalParam->byAverage_V= i_stStPdu_Dn_92.byAve_v_extra_V;
		i_pstStGlobalParam->byAverage_H= i_stStPdu_Dn_92.byAve_v_extra_H;
		i_pstStGlobalParam->iGateWidthPhy= i_stStPdu_Dn_92.iGateWidthPhy;
		i_pstStGlobalParam->byTriMark_SideB= i_stStPdu_Dn_92.byTriangleMark_SideB;
		i_pstStGlobalParam->byTriMark_SideC= i_stStPdu_Dn_92.byTriangleMark_SideC;
		i_pstStGlobalParam->bySysSamplePrecision= i_stStPdu_Dn_92.bySysSamplePrecision;
		i_pstStGlobalParam->bySysSamplePrecision= i_stStPdu_Dn_92.bySysSamplePrecision;
		i_pstStGlobalParam->byArcFineSampleType= i_stStPdu_Dn_92.byArcFineSampleType;
		i_pstStGlobalParam->iSampleCfgParam_Ctl= i_stStPdu_Dn_92.iSampleCfgParam_Ctl;
		i_pstStGlobalParam->byColorIdCur= i_stStPdu_Dn_92.byColorIdCurrent;
		i_pstStGlobalParam->byColorIdFollow= i_stStPdu_Dn_92.byColorIdFollow;
		//2025.8.12.171135|wei.n|+
		i_pstStGlobalParam->rSource_Light_T1_Cur= (float)i_stStPdu_Dn_92.uiSource_Light_T1_Cur / 1000;
		i_pstStGlobalParam->rSource_Light_T2_Cur= (float)i_stStPdu_Dn_92.uiSource_Light_T2_Cur / 1000;
		//2026.03.18.151152 xi.hy
		i_pstStGlobalParam->wDirAndMode_FiberMove= i_stStPdu_Dn_92.wDirAndMode_FiberMove;
		i_pstStGlobalParam->rVel_FiberMove= (float)i_stStPdu_Dn_92.uiVel_FiberMove/10.0;
		i_pstStGlobalParam->rDistanceOut_FiberMove= (float)i_stStPdu_Dn_92.uiDistanceOut_FiberMove/10.0;
		i_pstStGlobalParam->uiPulsePerCycle_FiberMove= i_stStPdu_Dn_92.uiPulsePerCycle_FiberMove;
		break;
	case 93:
//2025.11.12.130518赋值错误		KS_SetData_485, line 2807:  KSSetDataBit(&uiTmp,KSGetDataBit(&i_pstStGlobalParam->dwControlComplexBits,30),14);//写入到通讯参数中@波形显示方式
//		i_pstStGlobalParam->dwCtlBits_UnitBaseCraft= i_stStPdu_Dn_93.dwControlComplexBits;
		i_pstStGlobalParam->dwControlComplexBits= i_stStPdu_Dn_93.dwControlComplexBits;
		i_pstStGlobalParam->rHz_UnitInkRoller_CurrWR= i_stStPdu_Dn_93.wHz_UnitInkRoller_CurrWR;
		i_pstStGlobalParam->rHz_UnitScraper_CurrWR= i_stStPdu_Dn_93.wHz_UnitScraper_CurrWR;
		i_pstStGlobalParam->rHz_UnitHotWind_CurrWR= i_stStPdu_Dn_93.wHz_UnitHotWind_CurrWR;
		i_pstStGlobalParam->rHz_UnitHotWind2_CurrWR= i_stStPdu_Dn_93.wHz_UnitHotWind2_CurrWR;
		i_pstStGlobalParam->rPV_UnitTemCtl= i_stStPdu_Dn_93.rPV_UnitTemCtl;
		i_pstStGlobalParam->wSts_UnitTemCtl= i_stStPdu_Dn_93.wSTS_UnitTemCtl;
		//2025.7.26.111857|wei.n|+
		i_pstStGlobalParam->wHotWind_Print=i_stStPdu_Dn_93.wHotWind_Print;
		i_pstStGlobalParam->byDriverType_Hor = i_stStPdu_Dn_93.byDriverType_Hor;
		i_pstStGlobalParam->wPulseCtlInf = i_stStPdu_Dn_93.wPulseCtlInf;
		i_pstStGlobalParam->wPulse_1r = i_stStPdu_Dn_93.wPulse_1r;
		i_pstStGlobalParam->byPulseCtl_DisPerPulse = i_stStPdu_Dn_93.byPulseCtl_DisPerPulse;
		i_pstStGlobalParam->byPulseCtlBit = i_stStPdu_Dn_93.byPulseCtlBit;
		//2026.2.2.195950+
		i_pstStGlobalParam->iTorque_PrnRoller = i_stStPdu_Dn_93.iTorque_PrnRoller;
		i_pstStGlobalParam->iTorque_NetRoller = i_stStPdu_Dn_93.iTorque_NetRoller;
		i_pstStGlobalParam->iTorque_BottomRoller = i_stStPdu_Dn_93.iTorque_BottomRoller;
		i_pstStGlobalParam->iTorque_PrnRoller_Pressure_M = i_stStPdu_Dn_93.iTorque_PrnRoller_Pressure_M;
		i_pstStGlobalParam->iTorque_PrnRoller_Pressure_G = i_stStPdu_Dn_93.iTorque_PrnRoller_Pressure_G;
		i_pstStGlobalParam->iTorque_NetRoller_Pressure_M = i_stStPdu_Dn_93.iTorque_NetRoller_Pressure_M;
		i_pstStGlobalParam->iTorque_NetRoller_Pressure_G = i_stStPdu_Dn_93.iTorque_NetRoller_Pressure_G;

		//2026.2.2.202555+
		i_pstStGlobalParam->iVel_PrnRoller = i_stStPdu_Dn_93.iVel_PrnRoller;
		i_pstStGlobalParam->iVel_BottomRoller = i_stStPdu_Dn_93.iVel_BottomRoller;
		//2026.02.07.145717
		i_pstStGlobalParam->iVel_NetRoller= i_stStPdu_Dn_93.iVel_NetRoller;
		//2026.03.18.152530 xi.hy
		i_pstStGlobalParam->rDistancePerCycle_FiberMove= (float)i_stStPdu_Dn_93.uiDistancePerCycle_FiberMove/100.0;
		break;
	case 94:
		i_pstStGlobalParam->rPos_M_Prn_HandWheelCtl= i_stStPdu_Dn_94.rPos_M_Prn_HandWheelCtl;
		i_pstStGlobalParam->rPos_G_Prn_HandWheelCtl= i_stStPdu_Dn_94.rPos_G_Prn_HandWheelCtl;
		i_pstStGlobalParam->rPos_M_Net_HandWheelCtl= i_stStPdu_Dn_94.rPos_M_Net_HandWheelCtl;
		i_pstStGlobalParam->rPos_G_Net_HandWheelCtl= i_stStPdu_Dn_94.rPos_G_Net_HandWheelCtl;
		i_pstStGlobalParam->rPos_PrnRoller_Pressure_M= i_stStPdu_Dn_94.rPos_PrnRoller_Pressure_M;
		i_pstStGlobalParam->rPos_PrnRoller_Pressure_G= i_stStPdu_Dn_94.rPos_PrnRoller_Pressure_G;
		i_pstStGlobalParam->rPos_NetRoller_Pressure_M= i_stStPdu_Dn_94.rPos_NetRoller_Pressure_M;
		i_pstStGlobalParam->rPos_NetRoller_Pressure_G= i_stStPdu_Dn_94.rPos_NetRoller_Pressure_G;
		i_pstStGlobalParam->byCtlId_HandWheel= i_stStPdu_Dn_94.byCtlId_HandWheel;
		i_pstStGlobalParam->byCtlSts_HandWheel= i_stStPdu_Dn_94.byCtlSts_HandWheel;
		i_pstStGlobalParam->wAxis_Alarm_Net= i_stStPdu_Dn_94.wAxis_Alarm_Net;
		i_pstStGlobalParam->wAxis_Alarm_Bottom= i_stStPdu_Dn_94.wAxis_Alarm_Bottom;
		i_pstStGlobalParam->wAxis_Alarm_Prn_M= i_stStPdu_Dn_94.wAxis_Alarm_Prn_M;
		i_pstStGlobalParam->wAxis_Alarm_Prn_G= i_stStPdu_Dn_94.wAxis_Alarm_Prn_G;
		i_pstStGlobalParam->wAxis_Alarm_Net_M= i_stStPdu_Dn_94.wAxis_Alarm_Net_M;
		i_pstStGlobalParam->wAxis_Alarm_Net_G= i_stStPdu_Dn_94.wAxis_Alarm_Net_G;
		i_pstStGlobalParam->wAxis_Alarm_Other= i_stStPdu_Dn_94.wAxis_Alarm_Other;
		break;
	case 95:
		i_pstStGlobalParam->rWidth_Mark_Max= (REAL)(i_stStPdu_Dn_95.byWidth_Mark_Max)/10.0;//(*单个色标最大宽度-0.1mm*)
		i_pstStGlobalParam-> rWidth_Mark_Min= (REAL)(i_stStPdu_Dn_95.byWidth_Mark_Min)/10.0;//(*单个色标最小宽度-0.1mm*)
		i_pstStGlobalParam-> rMaxGap= (REAL)(i_stStPdu_Dn_95.byMaxGap)/10.0;//(*最大间隙，-0.1mm*)
		i_pstStGlobalParam-> bySimilarityThreshold = (i_stStPdu_Dn_95.bySimilarityThreshold);//(*相似度阈值40%-70%,*)
		i_pstStGlobalParam-> rSpotWidth = (REAL) (i_stStPdu_Dn_95.bySpotWidth)/10.0;//(*光斑宽度*)
		i_pstStGlobalParam-> byFlag_CommFromMaster = i_stStPdu_Dn_95.byFlag_CommFromMaster;//
		i_pstStGlobalParam-> byMeanOffset= (i_stStPdu_Dn_95.byMeanOffset);
		//2026.4.30.162644+ 通讯
		i_pstStGlobalParam-> xRsMorphFilter= (i_stStPdu_Dn_95.xRsMorphFilter);
		i_pstStGlobalParam->xFlag_AutoAdj_En = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,0); //全自动套印使能
		i_pstStGlobalParam->xFlag_FindFirstMark = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,1);//本色开始全自动套印
		i_pstStGlobalParam->xCurManuAdjust = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,2);//本色未找到光电眼手动复位
		i_pstStGlobalParam->xFlag_FindPreMark=GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,3);//可以开始寻找前一色
		i_pstStGlobalParam->xPreCurManuAdjust = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,4);//混色未找到光电眼手动复位
		//i_pstStGlobalParam->xFlag_GateMoveFinish = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,5);//混色未找到光电眼手动复位
		i_pstStGlobalParam->xMasterComplete = GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,6); // 找本色主站触发再找一次
		i_pstStGlobalParam->xFlag_AskWaveWidth=GetBit((WORD)i_stStPdu_Dn_95.byFlag_CommFromMaster,7);//精采样计算宽度
		for (int i = 0; i < 4; i++)
		{
			i_pstStGlobalParam->aiCurModeMidPoint[i]=i_stStPdu_Dn_95.aiCurModeMidPoint[i];
			i_pstStGlobalParam->abyCurModeRadius[i]=i_stStPdu_Dn_95.abyCurModeRadius[i];
			i_pstStGlobalParam->aiPreModeMidPoint[i]=i_stStPdu_Dn_95.aiPreModeMidPoint[i] ;
			i_pstStGlobalParam->abyPreModeRadius[i]=i_stStPdu_Dn_95.abyPreModeRadius[i];
		}
		i_pstStGlobalParam->rInnerCoff =(REAL) (i_stStPdu_Dn_95.byInnerCoff)/10.0;
		i_pstStGlobalParam->rOuterCoff =(REAL) (i_stStPdu_Dn_95.byOuterCoff)/10.0;
		break;
	}
}


void KS_FB_FE_COMM_MASTER
(
	uint8_t i_xEn,
	int16_t i_iStation,
	volatile uint32_t* i_pdwTimeCount_10ms,
	uint32_t i_dwTIMEOUTS_COMM_SYNC,
	uint8_t* i_pxFlag_Timeouts_Sync,
	StParam_PDU_Up* i_pstStParam_PDU_Up,
	StGlobalParam* i_pstStGlobalParam,
	StParam_Mailbox* i_pstStParam_Mailbox_Input,
	StParam_Mailbox* i_pstStParam_Mailbox_Output,
	unsigned char* i_pxFlag_Master_Change,
	unsigned char* i_pbyNum_Pdu,
	unsigned char i_byNum_Pdu_Up,
	StPdu_Dn_91* i_pstStPdu_Dn_91_Monitored,
	StPdu_Dn_92* i_pstStPdu_Dn_92_Monitored,
	StPdu_Dn_93* i_pstStPdu_Dn_93_Monitored,
	StPdu_Dn_94* i_pstStPdu_Dn_94_Monitored,
	StPdu_Dn_95* i_pstStPdu_Dn_95_Monitored,
	StPdu_Up_05 i_stStPdu_Up_05,
	uint32_t* i_pdwFlags_Comm_Done)
{
	uint32_t dwTimeCUR = 0;/*@AI 2026.10.10/禁用时仍需计算超时差，先给确定初值 */
	static uint32_t dwLastOptSuccessful_pdu;
	//2025.06.28.101230//xi.hy//修改成静态的，否则一直会超时请求重发
	static uint32_t dwTIMEOUS_0_SYNC;
	static uint32_t dwFlags_Comm_Done=0;
	uint16_t wDwordNum_Tmp;

	uint16_t wStartAddr_;
	uint32_t* pdwSEMA;
	int16_t iRtn;
	//uint16_t i;
	int16_t iUnitNR;
	uint8_t abyCmdBuf_Dn[MAX_PDU_CMD_BYTES_DN];
	StParam_PDU_Dn* pstStProtocol_Pdu_Dn;
	uint16_t wChk_TMP;
	uint32_t dwSum_TMP;
	static int16_t iLastRcvd_PkdId_PduCmd;
	//StPdu_Up_05* pstStPdu_Up_05;/*2026.12.8(自F4&H5_using合并): 5#载荷改由V2直写abyPayload, 本指针不再使用, 注释防未用告警*/
	StPdu_Dn_91* pstStPdu_Dn_91;
	StPdu_Dn_92* pstStPdu_Dn_92;
	StPdu_Dn_93* pstStPdu_Dn_93;
	StPdu_Dn_94* pstStPdu_Dn_94;
	StPdu_Dn_95* pstStPdu_Dn_95;
	StParam_Mailbox* pstStProtocol_Mailbox_rcv;
	uint8_t abyBuf_MailboxPkg_rcv[MAILBOX_PKG_MAX_BYTES];
	uint8_t abyBuf_MailboxPkg_snd[MAILBOX_PKG_MAX_BYTES];
	static StParam_Mailbox stStProtocol_Mailbox_proof;

//	static int32_t diArgumentToXW;
//	uint8_t byTemp;
//	uint16_t wTemp = 0;//2025.6.11.155512+油墨槽临时变量
	uint32_t dwOFST;


	if(i_xEn)
	{
		if(i_pdwTimeCount_10ms==0 || i_pstStParam_PDU_Up==0||
				i_pstStGlobalParam==0 || i_pstStPdu_Dn_91_Monitored==0||
				i_pstStPdu_Dn_92_Monitored==0 || i_pstStPdu_Dn_93_Monitored==0 ||
				i_pstStPdu_Dn_94_Monitored==0 || i_pstStPdu_Dn_95_Monitored==0 ||
				i_pxFlag_Timeouts_Sync==0 || i_pstStParam_Mailbox_Input==0 ||
				i_pstStParam_Mailbox_Output==0 || i_pxFlag_Master_Change==0 ||
				i_pbyNum_Pdu==0 || i_pdwFlags_Comm_Done==0)
		{return;}//指针输入非法
		//从这里开始程序
		*i_pxFlag_Timeouts_Sync= 0;
		dwTimeCUR= *i_pdwTimeCount_10ms;
#if KS_PHASE_FUSION_ENABLE && KS_FUSION_USE_MASTER_PARAM
		uint8_t fresh95 = 0;
#endif

		//pdu报文处理
		wDwordNum_Tmp= KS_GetNumOfDwordUsed(MAX_PDU_CMD_BYTES_DN);
		wStartAddr_= 0;
		wStartAddr_= SetBit(1,wStartAddr_,14);
		iRtn= GT_RN_UserPCRdLocalFPGA((uint32_t*)abyCmdBuf_Dn,0,wStartAddr_,wDwordNum_Tmp);
		pstStProtocol_Pdu_Dn= (StParam_PDU_Dn*)abyCmdBuf_Dn;
		if(iRtn==0 && pstStProtocol_Pdu_Dn!=0)
		{
			uint32_t len;
			len=sizeof(*pstStProtocol_Pdu_Dn)-sizeof(pstStProtocol_Pdu_Dn->wCHK);
			wChk_TMP= KS_CRC(
				(uint8_t*)&pstStProtocol_Pdu_Dn->byPkgId,
				len,//sizeof(&pstStProtocol_Pdu_Dn)-sizeof(pstStProtocol_Pdu_Dn->wCHK),
				&dwSum_TMP
				);
			if(pstStProtocol_Pdu_Dn->wCHK==wChk_TMP)
			{
				if(iLastRcvd_PkdId_PduCmd!=pstStProtocol_Pdu_Dn->byPkgId)
				{
#if KS_PHASE_FUSION_ENABLE && KS_FUSION_USE_MASTER_PARAM
					/* FPGA 会重复返回同一帧。只在 CRC 通过且命令切换到 95 时续期。 */
					fresh95 = (pstStProtocol_Pdu_Dn->byPkgId == 95);
#endif
					dwLastOptSuccessful_pdu=dwTimeCUR;
					iLastRcvd_PkdId_PduCmd=pstStProtocol_Pdu_Dn->byPkgId;
				}
				switch(pstStProtocol_Pdu_Dn->byPkgId)
				{
					case 91:
						pstStPdu_Dn_91= (StPdu_Dn_91*)(&pstStProtocol_Pdu_Dn->abyPayload);
						if(pstStPdu_Dn_91!=0)
						{
							dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,0);

							*i_pbyNum_Pdu = 91; //2025.8.01.154505|wei.n|+

							if(i_pstStPdu_Dn_91_Monitored!=0)
							{
								memcpy(i_pstStPdu_Dn_91_Monitored,pstStPdu_Dn_91,sizeof(*pstStPdu_Dn_91));
							}
						}
						break;
					case 92:
						pstStPdu_Dn_92= (StPdu_Dn_92*)(&pstStProtocol_Pdu_Dn->abyPayload);
						if(pstStPdu_Dn_92!=0)
						{
							dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,1);

							*i_pbyNum_Pdu = 92; //2025.8.01.154621|wei.n|+


							if(i_pstStPdu_Dn_92_Monitored!=0)
							{
								memcpy(i_pstStPdu_Dn_92_Monitored,pstStPdu_Dn_92,sizeof(*pstStPdu_Dn_92));
							}
						}
						break;
					case 93:
						pstStPdu_Dn_93= (StPdu_Dn_93*)(&pstStProtocol_Pdu_Dn->abyPayload);
						if(pstStPdu_Dn_93!=0)
						{
							dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,2);
							*i_pbyNum_Pdu=93; //2025.8.01.154621|wei.n|+

							if(i_pstStPdu_Dn_93_Monitored!=0)
							{
								memcpy(i_pstStPdu_Dn_93_Monitored,pstStPdu_Dn_93,sizeof(*pstStPdu_Dn_93));
							}
						}
						break;
					case 94:
						pstStPdu_Dn_94= (StPdu_Dn_94*)(&pstStProtocol_Pdu_Dn->abyPayload);
						if(pstStPdu_Dn_94!=0)
						{
							dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,3);
							*i_pbyNum_Pdu=94; //2025.8.01.154621|wei.n|+

							if(i_pstStPdu_Dn_94_Monitored!=0)
							{
								memcpy(i_pstStPdu_Dn_94_Monitored,pstStPdu_Dn_94,sizeof(*pstStPdu_Dn_94));
							}
						}
						break;
					case 95:
						pstStPdu_Dn_95= (StPdu_Dn_95*)(&pstStProtocol_Pdu_Dn->abyPayload);
						if(pstStPdu_Dn_95!=0)
						{
							dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,4);
							*i_pbyNum_Pdu=95; //2025.8.01.154621|wei.n|+
							if(i_pstStPdu_Dn_95_Monitored!=0)
							{
								memcpy(i_pstStPdu_Dn_95_Monitored,pstStPdu_Dn_95,sizeof(*pstStPdu_Dn_95));
							}
						}
						break;
				}
				//2026.04.03.114014
				dwTIMEOUS_0_SYNC= dwTimeCUR;
			}
		}
		else
		{
			;//读取失败
		}
#if KS_PHASE_FUSION_ENABLE && KS_FUSION_USE_MASTER_PARAM
		/* 即使本次读取失败或仅收到其它命令，也检查 95 号参数的有效期。 */
		KS_PhaseFusionMasterPoll(dwTimeCUR, fresh95,
				i_pstStPdu_Dn_95_Monitored->iWA_RefJitter_Grp,
				i_pstStPdu_Dn_95_Monitored->iWA_FuseRadius_Grp);
#endif
	}

	//这里开始处理Mailbox通讯
	iUnitNR= (short)i_pstStGlobalParam->byAxisId;
	if((dwTimeCUR-dwLastOptSuccessful_pdu)>=i_dwTIMEOUTS_COMM_SYNC)//约定时间内没有PDU更新，后续的Mailbox通讯就谨慎
	{
		*i_pxFlag_Timeouts_Sync=1;
	}
	if(!(*i_pxFlag_Timeouts_Sync) && KS_IsValidUnitNR(i_pstStGlobalParam->byAxisId))
	{
		dwOFST =MAILBOX_PKG_MAX_BYTES*(iUnitNR-1);
		wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(*pstStProtocol_Mailbox_rcv));
		iRtn= GT_RN_DevicePcMailComRd((uint32*)abyBuf_MailboxPkg_rcv,0,(uint16_t)dwOFST,wDwordNum_Tmp,5);//读Mailbox
		pstStProtocol_Mailbox_rcv= (StParam_Mailbox*)abyBuf_MailboxPkg_rcv;
		*i_pxFlag_Master_Change= 0 ;//2025.08.20.113319+
		if(iRtn==0 &&
				pstStProtocol_Mailbox_rcv!=0)//读取成功
		{
			switch(pstStProtocol_Mailbox_rcv->dwSemaphore)
			{
				case SEMA_UPLOAD://上次发给主站的数据，主站未读取
					dwTIMEOUS_0_SYNC= dwTimeCUR;
					break;
				case SEMA_DOWNLOAD://主站有数据下来

					//2025.8.01.151210|wei.n|+
					//-----------------------------
					memcpy(i_pstStParam_Mailbox_Output,pstStProtocol_Mailbox_rcv,sizeof(*pstStProtocol_Mailbox_rcv));
					unsigned char* pdata1;
					unsigned char* pdata2;
					pdata1 = (uint8_t*)i_pstStParam_Mailbox_Input;
					pdata2 = (uint8_t*)i_pstStParam_Mailbox_Output;
					pdata1=pdata1+4;
					pdata2=pdata2+4;//让过前4个旗语字节
					short i;
					unsigned char xFlag_Master_Change;
					xFlag_Master_Change = 0;
					//2026.06.30.154341 循环上限少一个字节
					for(i=1;i<=(sizeof(StParam_Mailbox)-4);i++)
					{
						if(*pdata1!=*pdata2)
						{
							xFlag_Master_Change = 1;
							break;
						}
						else
						{
							pdata1++;
							pdata2++;
						}

					}
					*i_pxFlag_Master_Change= xFlag_Master_Change;
					//-----------------------------------

					//读取完成就写成待机状态
					pdwSEMA=(uint32_t*)abyBuf_MailboxPkg_snd;
					if(pdwSEMA!=0)
					{
						*pdwSEMA= SEMA_STANDBY;
						wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(*pdwSEMA));
						iRtn= GT_RN_DevicePcMailComWr((uint32*)abyBuf_MailboxPkg_snd,0,(uint16_t)dwOFST,wDwordNum_Tmp,1,1);//读取完清除标志
						if(iRtn!=0)
						{;}
						else
						{
							memcpy(&stStProtocol_Mailbox_proof,pstStProtocol_Mailbox_rcv,sizeof(*pstStProtocol_Mailbox_rcv));
						}
					}
					else
					{
						;
					}
					dwTIMEOUS_0_SYNC=dwTimeCUR;
					dwFlags_Comm_Done= SetBit_DWORD(1,dwFlags_Comm_Done,31);
					break;
				case SEMA_PLS_REQ_DISPATCH:
					pdwSEMA= (uint32_t*)abyBuf_MailboxPkg_snd;
					if(pdwSEMA!=0)
					{
						*pdwSEMA= SEMA_REQ_DISPATCH;
						wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(*pdwSEMA));
						iRtn= GT_RN_DevicePcMailComWr((uint32*)abyBuf_MailboxPkg_snd,0,(uint16_t)dwOFST,wDwordNum_Tmp,1,1);//主站既然请求了/我们就重发请求给主站
						if(iRtn!=0)
						{
							;
						}
					}
					dwTIMEOUS_0_SYNC= dwTimeCUR;
					break;
				case SEMA_REQ_DISPATCH:
					dwTIMEOUS_0_SYNC= dwTimeCUR;
					break;
				default:
					if(GetBit_DWORD(dwFlags_Comm_Done,0) &&
							GetBit_DWORD(dwFlags_Comm_Done,1) &&
							GetBit_DWORD(dwFlags_Comm_Done,31))
					{
						//2025.8.01.152747|wei.n|+
						//-------------------------------
						unsigned char* pdata1;
						unsigned char* pdata2;
						pdata1 = (uint8_t*)&stStProtocol_Mailbox_proof;
						pdata2 = (uint8_t*)i_pstStParam_Mailbox_Input;
						pdata1=pdata1+4;
						pdata2=pdata2+4;//让过前4个旗语字节
						short i ;
						unsigned char xFlag_Slave_Change;
						xFlag_Slave_Change = 0;
						//2026.06.30.154427 循环上限少一个字节
						for(i=1;i<=(sizeof(StParam_Mailbox)-4);i++)
						{
							if(*pdata1!=*pdata2)
							{
								xFlag_Slave_Change =1;
								break;
							}
							else
							{
								pdata1++;
								pdata2++;
							}
						}
						if(xFlag_Slave_Change)
						{

							// 2025.8.01.152842|wei.n|+
							memcpy(&stStProtocol_Mailbox_proof,i_pstStParam_Mailbox_Input,sizeof(StParam_Mailbox));
							stStProtocol_Mailbox_proof.dwSemaphore					   =SEMA_UPLOAD;

							for(i=0;i<MAILBOX_PKG_MAX_BYTES;i++)
							{
								abyBuf_MailboxPkg_snd[i]=0;
							}
							memcpy(abyBuf_MailboxPkg_snd,&stStProtocol_Mailbox_proof,sizeof(stStProtocol_Mailbox_proof));
							wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(stStProtocol_Mailbox_proof));
							iRtn=GT_RN_DevicePcMailComWr((uint32_t*)abyBuf_MailboxPkg_snd,0,(uint16_t)dwOFST,wDwordNum_Tmp,1,1);
							if(iRtn!=0)
							{
								;
							}
							else
							{
								dwTIMEOUS_0_SYNC= dwTimeCUR;
							}
						}
						else//参数没变化-等待超时检测启动
						{
							//2026.04.03.114126
							if((dwTimeCUR-dwTIMEOUS_0_SYNC)>= 10000)//超时10s
							{
								pdwSEMA= (uint32_t*)abyBuf_MailboxPkg_snd;
								if(pdwSEMA!=0)
								{
									*pdwSEMA= SEMA_REQ_DISPATCH;//请求主站重新发一份
									wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(*pdwSEMA));
									iRtn=GT_RN_DevicePcMailComWr((uint32_t*)abyBuf_MailboxPkg_snd,0,(uint16_t)dwOFST,wDwordNum_Tmp,1,1);
									if(iRtn!=0)
									{
										;
									}
									else
									{
										dwTIMEOUS_0_SYNC= dwTimeCUR;
									}
								}
							}
						}
					break;}

					else
					{
						dwTIMEOUS_0_SYNC= dwTimeCUR;
					}
			}
		}
	}

	//处理PUD_UP
	if(i_pstStParam_PDU_Up!=0)
	{
		if(i_pstStGlobalParam->byAxisId!=0)
		{
			if(KS_IsValidUnitNR(i_pstStGlobalParam->byAxisId))
			{
				dwOFST= MAX_PDU_CMD_BYTES_DN*(i_pstStGlobalParam->byAxisId-1);
				dwOFST= SetBit_DWORD(1,dwOFST,14);
				//2026.12.7.174703+ 逻辑兼容多种通讯格式|自F4&H5_using合并 2026.12.8
				//只需要更新命令id就行|内存已经在函数KS_FB_FE_COMM_MASTER_INT_V2 中写好了
				i_pstStParam_PDU_Up->byPkgId = i_byNum_Pdu_Up;
				/*
				i_pstStParam_PDU_Up->byPkgId= 5;
				pstStPdu_Up_05= (StPdu_Up_05*)&i_pstStParam_PDU_Up->abyPayload;
				if(pstStPdu_Up_05!=0)
				{
//					*i_pbyNum_Pdu_Up = 5;
					if(i_byNum_Pdu_Up==5)
					{
						memcpy(pstStPdu_Up_05,&i_stStPdu_Up_05,sizeof(i_stStPdu_Up_05));
					}
				}
				*/
				//2026.12.08.185116+ 调整实现位置
				//在发送的时候是写入到结构体变量中的。
				//如果当前拍通讯的就是6#命令中包含的网络时间则当前更新的这个时间会滞后一个周期.
				//故在这里强制写入一次
				//2026.12.7.143422 同步
				#if GET_NET_TIME
					static BYTE byIndexV = 0;
					if(i_pstStParam_PDU_Up->byIDX_V != byIndexV)//误差更新了|记录时间并发送
						i_pstStGlobalParam->udiNetTime_Send2Main = KS_GetNetTime();//2026.12.5.131616+

					byIndexV = i_pstStParam_PDU_Up->byIDX_V;//备份上一拍的值

					if(i_pstStParam_PDU_Up->byPkgId == 6)//本次通讯的就是带有网络时钟的数据，我们更新下通讯内容
					{
						LP_StPdu_Up_06	pstStPdu_Up_06 = (LP_StPdu_Up_06)i_pstStParam_PDU_Up->abyPayload;
						//强制更新下
						pstStPdu_Up_06->udiNetTime_Send2Main = i_pstStGlobalParam->udiNetTime_Send2Main;
					}


				#endif
				i_pstStParam_PDU_Up->wCHK=
					KS_CRC(
						&i_pstStParam_PDU_Up->byPkgId,
						sizeof(i_pstStParam_PDU_Up->byPkgId)+sizeof(i_pstStParam_PDU_Up->abyPayload),
						&dwSum_TMP
						);
				wDwordNum_Tmp= KS_GetNumOfDwordUsed(sizeof(*i_pstStParam_PDU_Up));

				iRtn= GT_RN_UserPCWrNetFPGA((uint32*)i_pstStParam_PDU_Up,0,(uint16_t)dwOFST,wDwordNum_Tmp);


				if(iRtn!=0)
				{
					;
				}
			}
		}
	}
	*i_pdwFlags_Comm_Done= dwFlags_Comm_Done;
}

//初始化所有结构体变量的函数
void KS_InitStruct(
		StGlobalParam* i_pstStGlobalParam,
		StParam_PDU_Up* i_pstStParam_PDU_Up,
		StPdu_Dn_91* i_pstStPdu_Dn_91_Monitored,
		StPdu_Dn_92* i_pstStPdu_Dn_92_Monitored,
		StPdu_Dn_93* i_pstStPdu_Dn_93_Monitored,
		StPdu_Dn_94* i_pstStPdu_Dn_94_Monitored,
		StPdu_Dn_95* i_pstStPdu_Dn_95_Monitored
		)
{
	    // 设备参数
	    i_pstStGlobalParam->byStationId = 0; // 站号
	    i_pstStGlobalParam->byAxisId = 0; // 色组号
	    i_pstStGlobalParam->byGrpId = 0; // 系号
	    i_pstStGlobalParam->byLanguageId = 0; // 语言设定
	    i_pstStGlobalParam->iCompanyId = 0; // 用户编号
	    i_pstStGlobalParam->byCnt_Comm = 0; // 程序计数-发送到主站
	    i_pstStGlobalParam->byCnt_485 = 0; // 485通讯计数-发送到人机
	    i_pstStGlobalParam->byCurrUsrLevel = 0; // 用户权限
	    i_pstStGlobalParam->iCurveViewMaxRange = 0; // 误差曲线量程上限
	    i_pstStGlobalParam->dwControlBits = 0; // 整机相关控制位
	    i_pstStGlobalParam->wSts_HorzManuPreReg = 0; // 横向预套准状态
	    i_pstStGlobalParam->iPos_HorzManuPreReg = 0; // 横向预套准位置反馈
	    i_pstStGlobalParam->wButtonFun = 0; // 色组人机界面按钮动作
	    i_pstStGlobalParam->wUnit_Input_I = 0; // 色组IO监控-IO输入1
	    i_pstStGlobalParam->wUnit_Input_II = 0; // 色组IO监控-IO输入2
	    i_pstStGlobalParam->wUnit_Input_III = 0; // 色组IO监控-IO输入3
	    i_pstStGlobalParam->wUnit_Output_I = 0; // 色组IO监控-IO输出1
	    i_pstStGlobalParam->wUnit_Output_II = 0; // 色组IO监控-IO输出2
	    i_pstStGlobalParam->xFlag_Print = 0; // 印刷标志
	    i_pstStGlobalParam->rVelocity = 0.0f; // 当前轴速度
	    i_pstStGlobalParam->rVel_Grp = 0.0f; // 当前系速度
	    i_pstStGlobalParam->wSts_Unit = 0; // 当前色组状态（联动、急停、报警、停机、等）
	    i_pstStGlobalParam->dwAlarmDetail_Prn = 0; // 系统报警细节-版辊
	    i_pstStGlobalParam->dwAlarmDetail_Bottom = 0; // 系统报警细节-底辊
	    i_pstStGlobalParam->dwAlarmDetail_Net = 0; // 系统报警细节-网辊
	    i_pstStGlobalParam->dwAlarmDetail_PrnPress_M = 0; // 系统报警细节-版辊压力M
	    i_pstStGlobalParam->dwAlarmDetail_PrnPress_G = 0; // 系统报警细节-版辊压力G
	    i_pstStGlobalParam->dwAlarmDetail_NetPress_M = 0; // 系统报警细节-网辊压力M
	    i_pstStGlobalParam->dwAlarmDetail_NetPress_G = 0; // 系统报警细节-网辊压力G
	    i_pstStGlobalParam->byMinutes_ScrAutoSleep = 0; // 屏幕休眠时间
	    //2025.11.07.151852//xi.hy
	    i_pstStGlobalParam->wSwitchFun = 0; // 界面按钮
	    i_pstStGlobalParam->rStep_Pressure_Prn_Net = 0.0f; // 版辊网辊按钮步进量
	    i_pstStGlobalParam->rLong_Step_Roller_Pressure = 0.0f; // 色组压力控制长步进值
	    i_pstStGlobalParam->rShort_Step_Roller_Pressure = 0.0f; // 色组压力控制短步进值
	    memset(i_pstStGlobalParam->abyRSV_Machine, 0, sizeof(i_pstStGlobalParam->abyRSV_Machine)); // 设备参数预留空间
	    // 套色参数
	    i_pstStGlobalParam->byColorIdCur = 0; // 当前色序
	    i_pstStGlobalParam->byColorIdFollow = 0; // 跟踪色序
	    memset(i_pstStGlobalParam->abyColorIdList, 0, sizeof(i_pstStGlobalParam->abyColorIdList)); // 色序列表
	    i_pstStGlobalParam->rAdjust_V = 0.0f; // 纵向修正量
	    i_pstStGlobalParam->rAdjust_H = 0.0f; // 横向修正量
	    i_pstStGlobalParam->rAlarm_V = 0.0f; // 纵向报警值
	    i_pstStGlobalParam->rAlarm_H = 0.0f; // 横向报警值
	    i_pstStGlobalParam->byAverage_V = 0; // 纵向误差平均值
	    i_pstStGlobalParam->byAverage_H = 0; // 横向误差平均值
	    i_pstStGlobalParam->iGateSa = 0; // 波门地址
	    i_pstStGlobalParam->iGateSaEx = 0; // 第二波门地址
	    i_pstStGlobalParam->wStatuRef = 0; // 套色相关开关设定
	    i_pstStGlobalParam->dwFlag_Sts = 0; // 开关位
	    i_pstStGlobalParam->xThisUnitEna = 0; // 色组套色使能
	    i_pstStGlobalParam->byMarkTypeId = 0; // 标记形式
	    i_pstStGlobalParam->byMarkArrangeModal = 0; // 标记排列形式
	    i_pstStGlobalParam->rGirth_Sam = 500.0; // 套色采样周长
	    i_pstStGlobalParam->iGateWidthPhy = 20; // 波门宽度|单位mm
	    i_pstStGlobalParam->iGateWidthRdPt = 0; // 波门宽度|粗采样点数
	    i_pstStGlobalParam->iGateWidthFnPt = 0; // 波门宽度|精采样点数
	    i_pstStGlobalParam->uiNum_Sam = 1; // 采样减速比分子
	    i_pstStGlobalParam->uiDen_Sam = 1; // 采样减速比分母
	    i_pstStGlobalParam->iSampleCfgParam_Ctl = 0; // 采样控制位
	    i_pstStGlobalParam->xFlag_Gate_Double = 0; // 双波门标志
	    i_pstStGlobalParam->diArgumentTo_Double = 0; // 双波门需要只读色标间距，单位:丝
	    memset(i_pstStGlobalParam->aiVerror_Gate, 0, sizeof(i_pstStGlobalParam->aiVerror_Gate)); // 真实误差纵向
	    memset(i_pstStGlobalParam->aiHerror_Gate, 0, sizeof(i_pstStGlobalParam->aiHerror_Gate)); // 真实误差横向
	    i_pstStGlobalParam->rInversedPrecision = 0.02f; // 真实系统精度
	    i_pstStGlobalParam->uiFSampleCounter = 0; // 精采样计数
	    i_pstStGlobalParam->byFakeThreshold_V = 0; // 纵向飞点阀值，单位：丝
	    i_pstStGlobalParam->byFakeThreshold_H = 0; // 横向飞点阀值，单位：丝
	    i_pstStGlobalParam->byAve_V_Extra_V = 0; // 套色误差显示平均次数
	    i_pstStGlobalParam->bySysSamplePrecision = 0; // 设定的套色采样精度，单位：丝
	    i_pstStGlobalParam->byArcFineSampleType = 0; // 设定的采样方式
	    i_pstStGlobalParam->byTriMark_SideC =0;		 //梯形色标直边
	    i_pstStGlobalParam->byTriMark_SideB = 0; // 梯形色标底边
	    memset(i_pstStGlobalParam->abyRSData_T1R, 0, sizeof(i_pstStGlobalParam->abyRSData_T1R)); // 粗采样数据T1R
	    memset(i_pstStGlobalParam->abyRSData_T1G, 0, sizeof(i_pstStGlobalParam->abyRSData_T1G)); // 粗采样数据T1G
	    memset(i_pstStGlobalParam->abyRSData_T1B, 0, sizeof(i_pstStGlobalParam->abyRSData_T1B)); // 粗采样数据T1B
	    memset(i_pstStGlobalParam->abyRSData_T2R, 0, sizeof(i_pstStGlobalParam->abyRSData_T2R)); // 粗采样数据T2R
	    memset(i_pstStGlobalParam->abyRSData_T2G, 0, sizeof(i_pstStGlobalParam->abyRSData_T2G)); // 粗采样数据T2G
	    memset(i_pstStGlobalParam->abyRSData_T2B, 0, sizeof(i_pstStGlobalParam->abyRSData_T2B)); // 粗采样数据T2B

	    memset(i_pstStGlobalParam->auiFSDataT1, 0, sizeof(i_pstStGlobalParam->auiFSDataT1)); // 精采样数据T1
	    memset(i_pstStGlobalParam->auiFSDataT2, 0, sizeof(i_pstStGlobalParam->auiFSDataT2)); // 精采样数据T2

	    i_pstStGlobalParam->rBrightness_Light_T1 = 0.0f; // T1 路光纤电眼亮度控制
	    i_pstStGlobalParam->rBias_T1 = 0.0f; // T1路光纤电眼偏置控制
	    i_pstStGlobalParam->rBrightness_Light_T2 = 0.0f; // T2路光纤电眼亮度控制
	    i_pstStGlobalParam->rBias_T2 = 0.0f; // T2路光纤电眼偏置控制
	    i_pstStGlobalParam->bySignalSelect = 0; // 光纤电眼信号选择
	    i_pstStGlobalParam->bySignalGain = 0; // 光电眼IO控制
	    i_pstStGlobalParam->dwFlag_Ctl = 0; // 套色控制标志
	    i_pstStGlobalParam->dwFlag_Sts = 0; // 套色状态标志
	    memset(i_pstStGlobalParam->abyRSV_Arc, 0, sizeof(i_pstStGlobalParam->abyRSV_Arc)); // 套色参数预留空间

	    // 工艺参数
	    i_pstStGlobalParam->dwCtlBits_UnitBaseCraft = 0; // 工艺控制位
	    i_pstStGlobalParam->wHz_UnitInkRoller_ManuallySet = 0; // 递墨辊手动设定频率
	    i_pstStGlobalParam->wCoeff_UnitInkRoller_Auto = 0; // 递墨辊自动频率系数
	    i_pstStGlobalParam->rHz_UnitInkRoller_CurrRD = 0.0f; // 从变频器读取的递墨辊实时频率
	    i_pstStGlobalParam->rHz_UnitInkRoller_CurrWR = 0.0f; // 最终输入的递墨辊频率-TO人机
	    i_pstStGlobalParam->wSts_UnitInkRoller = 0; // 读取的递墨辊状态
	    i_pstStGlobalParam->wHz_UnitScraper_ManuallySet = 0; // 刮刀手动设定频率
	    i_pstStGlobalParam->wCoeff_UnitScraper_Auto = 0; // 刮刀自动频率系数
	    i_pstStGlobalParam->rHz_UnitScraper_CurrRD = 0.0f; // 从变频器读取的刮刀实时频率
	    i_pstStGlobalParam->rHz_UnitScraper_CurrWR = 0.0f; // 最终输入的刮刀频率-TO人机
	    i_pstStGlobalParam->wSts_UnitScraper = 0; // 读取的刮刀状态
	    i_pstStGlobalParam->wHz_UnitHotWind = 0; // 热风频率设定
	    i_pstStGlobalParam->wSts_UnitHotWind = 0; // 热风频率状态
	    i_pstStGlobalParam->rHz_UnitHotWind_CurrRD = 0.0f; // 热风频率反馈
	    i_pstStGlobalParam->rHz_UnitHotWind_CurrWR = 0.0f; // 最终写入的热风频率-TO人机
	    i_pstStGlobalParam->wHz_UnitHotWind_2 = 0; // 第二组热风频率设定
	    i_pstStGlobalParam->wSts_UnitHotWind_2 = 0; // 第二组热风频率状态
	    i_pstStGlobalParam->rHz_UnitHotWind2_CurrRD = 0.0f; // 第二组热风频率反馈
	    i_pstStGlobalParam->rHz_UnitHotWind2_CurrWR = 0.0f; // 第二组最终写入的热风频率-TO人机
	    i_pstStGlobalParam->wSV_UnitTemCtl = 0; // 加热温度设定值
	    i_pstStGlobalParam->rPV_UnitTemCtl = 0.0f; // 加热温度当前值
	    i_pstStGlobalParam->wSts_UnitTemCtl = 0; // 加热状态
	    i_pstStGlobalParam->wAirInletWindDoorValue = 0; // 进风口风门开度值
	    i_pstStGlobalParam->wAirExhaustWindDoorValue = 0; // 排风口风门开度值
	    i_pstStGlobalParam->wAirReturnWindDoorValue = 0; // 回风口风门开度值
	    memset(i_pstStGlobalParam->abyRSV_Other, 0, sizeof(i_pstStGlobalParam->abyRSV_Other)); // 工艺参数预留空间

	    // 其他参数
	    i_pstStGlobalParam->rPos_M_Prn_HandWheelCtl = 0.0f; // 版辊压力操作侧位置-手轮显示
	    i_pstStGlobalParam->rPos_G_Prn_HandWheelCtl = 0.0f; // 版辊压力传动侧位置-手轮显示
	    i_pstStGlobalParam->rPos_M_Net_HandWheelCtl = 0.0f; // 网辊压力操作侧位置-手轮显示
	    i_pstStGlobalParam->rPos_G_Net_HandWheelCtl = 0.0f; // 网辊压力传动侧位置-手轮显示
	    i_pstStGlobalParam->rPos_PrnRoller_Pressure_M = 0.0f; // 版辊压力操作侧实时位置
	    i_pstStGlobalParam->rPos_PrnRoller_Pressure_G = 0.0f; // 版辊压力传动侧实时位置
	    i_pstStGlobalParam->rPos_NetRoller_Pressure_M = 0.0f; // 网辊压力操作侧实时位置
	    i_pstStGlobalParam->rPos_NetRoller_Pressure_G = 0.0f; // 网辊压力传动侧实时位置
	    i_pstStGlobalParam->byCtlId_HandWheel = 0; // 手轮控制ID
	    i_pstStGlobalParam->byCtlSts_HandWheel = 0; // 手轮控制状态
	    i_pstStGlobalParam->wAxis_Alarm_Net = 0; // 色组网辊报警状态
	    i_pstStGlobalParam->wAxis_Alarm_Bottom = 0; // 色组底辊报警状态
	    i_pstStGlobalParam->wAxis_Alarm_Prn_M = 0; // 色组版辊压力操作侧报警状态
	    i_pstStGlobalParam->wAxis_Alarm_Prn_G = 0; // 色组版辊压力传动侧报警状态
	    i_pstStGlobalParam->wAxis_Alarm_Net_M = 0; // 色组网辊压力操作

	    //------------------------------------------------------------------
	    //2025.7.26.144025|wei.n|+
	    i_pstStGlobalParam->dwAlarmDetail = 0;
		i_pstStGlobalParam->wPulseCtlInf = 0;
		i_pstStGlobalParam->wPulse_1r = 0;
		i_pstStGlobalParam->byPulseCtl_DisPerPulse = 0;
		i_pstStGlobalParam->byPulseCtlBit = 0;
		i_pstStGlobalParam->wPulse_Rd = 0;
		i_pstStGlobalParam->xPulse_Outing = 0;
		i_pstStGlobalParam->xInkGrooveInPos = 0;
		i_pstStGlobalParam->byPulseOutSts = 0;
		i_pstStGlobalParam->rInkGroovePosPPulse = 0.0f;
		i_pstStGlobalParam->byDriverType_Hor = 0;
		i_pstStGlobalParam->xEncValueIsValid = 0;
		i_pstStGlobalParam->iEncValue_Hor = 0;
		i_pstStGlobalParam->wCtlSwitchRef = 0;
		i_pstStGlobalParam->xMachineRev = 0;
		i_pstStGlobalParam->xUnitRev = 0;
		i_pstStGlobalParam->wUwRwAxisProf = 0;
		i_pstStGlobalParam->wSts_Print = 0;
		i_pstStGlobalParam->wFlag_Estop = 0;
		i_pstStGlobalParam->wLinkage_Print = 0;
		i_pstStGlobalParam->wHotWind_Print = 0;
		i_pstStGlobalParam->bySts_Flag = 0;
		i_pstStGlobalParam->wMachineArchitectureRef = 0;
		i_pstStGlobalParam->wAxis_Alarm = 0;
		i_pstStGlobalParam->wComplexBit = 0;
		i_pstStGlobalParam->wHz_AxisAirBlowning_ManuallySet = 0;
		i_pstStGlobalParam->wHz_AxisAirExhaust_ManuallySet = 0;
		i_pstStGlobalParam->xFlag_GiveWaveWidth = 0; // Yang.zj新加初始化变量
		i_pstStGlobalParam->rWaveWidth = 0;
		i_pstStGlobalParam->WaveWidth = 0;
		i_pstStGlobalParam->xFlag_AskWaveWidth = 0;


}



