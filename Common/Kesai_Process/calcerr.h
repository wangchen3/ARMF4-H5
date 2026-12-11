/*
 * calcerr.h
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */

#ifndef CALCERR_H_
#define CALCERR_H_

#include "base.h"
#include "calcerr.h"
//波形补全对齐模块(总开关KS_USE_WAVE_ALIGN在此头文件内;StCalcParam_Out末尾的o_*_WA独立输出字段受该宏保护。
//include须无条件保留——宏定义在本头文件内,若包进#if会把宏锁死在未定义(恒0),启用失效)|Yang.zj+用于波形补全对齐 2026.12.03.140421
#include "ks_wave_align.h"

//ENUM_MarkType
#define MARK_TYPE_LINE		 1//(*Line Mark|*)
#define MARK_TYPE_TRAPE_VFLP 2//(*Vert Forward Left Positive|*)
#define MARK_TYPE_TRAPE_VFLN 3//(*Vert Forward Left Negitive|*)
#define MARK_TYPE_TRAPE_VBLP 4//(*Vert Backward Left Positive|*)
#define MARK_TPYE_TRAPE_VBLN 5//(*Vert Backward Left Negitive|*)
#define MARK_TYPE_TRIANGLE_R 6//(*2018.8.28.135823\三角标-定点在右边|*)
#define MARK_TYPE_TRIANGLE_L 7//(*2018.8.28.135828\三角标-定点在左边|*)
//ENUM_MarkArrange
#define MARK_ARRANGE_VFOR	1//(*纵顺|*)
#define MARK_ARRANGE_VREV	2//(*纵逆|*)
#define MARK_ARRANGE_HFOR	3//(*横顺|*)
#define MARK_ARRANGE_HREV	4//(*横逆|*)
#define MARK_ARRANGE_OMK	5//(*单标记|*)

#pragma pack(1)
typedef struct{
	int16_t							i_iEachGatePointsNr;		//(*每个门内包含的点数|*)
	int16_t							i_iRSamplePointsNum;	//粗采样数据点数
	uint16_t					    i_wParsingKeyWord;		//(*单标记就只看T1路的第1个信号;
											//	.纵向 :
											//	.bit0=0/T1用第1个信号;=1/T1用第2个信号
											//	.bit1=0/T2用第1个信号;=1/T2用第2个信号
											//	.横向 :
											//	.bit2=0/T1用第1个信号;=1/T1用第2个信号
											//	.bit3=0/T2用第1个信号;=1/T2用第2个信号
											//	.bit4=1 T1信号第1个门内是反极性
											//	.bit5=1 T2信号第1个门内是反极性
											//	.bit6=1 T1信号第2个门内是反极性
											//	.bit7=1 T2信号第2个门内是反极性
											//	.//bit8
											//	.//bit9
											//	.bit10=1 T1小信号
											//	.bit11=1 T2小信号
											//	.//bit12
											//	.//bit13
											//	.bit14=1 计算两次基线
											//	.bit15=0 用粗采样来计算基线;=1用精采样计算基线
											//	|*)
	int16_t							i_iThresNum;				//(*Threshold used num|*)
	float							i_rSysPrecision;			//(*system finesample precision| 0.01mm|*)
	int16_t							i_iMarkTypId;
	int16_t							i_iMarkArrangeId;
	int16_t							i_iMarkVLen;				//(*Vert-side length of trilateral mark|*)
	int16_t							i_iMarkHLen;				//(*bottom side length of trilateral mark|*)
	int16_t							i_iAdjustV;				//
	int16_t							i_iAdjustH;				//
	uint8_t					i_byAverage_v;			//(*v-average|*)
	uint8_t					i_byAverage_h;			//(*h-average|*)
	int16_t							i_iFilterPoints;			//(*filter points|*)
	float							i_lrSmallSignalValue;	//(*small signal value| 0-8.2v = 0~65535|*)
	float							i_lrMinimumLimitSampVal;//(*200mv最低下限|65535=8200mv; 1598.415=200mv; 3996.037=500mv|*)
	int								i_diGateAbsOffsetPhy;	//
	int16_t								i_iStandardMarkSpacings;	//
	uint8_t					i_xOMK0_PosConfirmed;	//
	float							i_lrGirth;				//
	int16_t							i_iGateSa;				//
	int16_t							i_iGateSaEx;				//
	int16_t							i_iGateWidthPhy;			//
	uint8_t					i_xFlag_Gate_double;
	uint8_t					i_xFlag_Follow_Other_V;
	uint8_t					i_xFlag_Follow_Other_H;
	float							i_alrBase[2];
	uint8_t 		i_byColorId_Cur;//2023.7.3.154832增加当前色序输入
	//2023.5.22.155422程序里面需要用到的原来ARM里的静态变量
	uint8_t					axThresLevelErrorValidH[3]									;//
	float							alrThresLevelErrorH[3]									;//
	uint8_t					axThresLevelErrorValidV[3]									;//
	float							alrThresLevelErrorV[3]									;//
	//误差平均的内容
	int16_t							iBufferedIndexRd											;//(*buffered array read index|*)
	int16_t							iBufferedIndexWr											;//(*buffered array write index|*)
	int16_t							iPushedErrItemsAtLeast										;//
	int16_t							iBufferedIndexRd_H											;//(*buffered array read index|*)
	int16_t							iBufferedIndexWr_H											;//(*buffered array write index|*)
	int16_t							iPushedErrItemsAtLeast_H										;//
	float							alrErrorBufferedV[20]										;
	float							alrErrorBufferedH[20]										;
	int16_t							iCountForSignalLost;
	int16_t							iCountForSignalLost_H;
	float							alrThresLevelErrorV_2[2][3];
	float							alrThresLevelErrorH_2[2][3];
	float							alrVerrRes_2[2];
	float							alrHerrRes_2[2];
	float							alrScopeLevelRatio[3];
	uint8_t					xFlag_OMK0_PosConfirmed;
	int16_t							iGateSa_Rec;
	float							arTemp_FilterPoint[3];

	//2025.7.28.142723|wei.n|+
	union{
		struct{
			uint32_t Switch_H:1;  // bit0.横向开关
			uint32_t Baseline_Gate:1;  // bit1.门内基线
			uint32_t T1_Antipolarity:1;  // bit2.T1反极性
			uint32_t T2_Antipolarity:1;  // bit3.T2反极性
			uint32_t Adjust_V:1;  // bit4.纵向调整反
			uint32_t Adjust_H:1;  // bit5.横向调整反
			uint32_t Double_Gate:1;  // bit6.双波门
			uint32_t SingleMarker_adjudtRe:1;  // bit7.单标记调整反
			uint32_t Switch_ReverPrint:1;  // bit8.反印开关
			uint32_t Type_Sensor:1;  // bit9.电眼型号KSC012(A)
			uint32_t Gata_Lock:1; // bit10.波门锁定
			uint32_t T1Antipolarity_2:1; // bit11.T1反极性-第二个门内
			uint32_t T2Antipolarity_2:1; // bit12.T2反极性-第二个门内
			uint32_t bit13:1;
			uint32_t bit14:1;
			uint32_t bit15:1;
			uint32_t bit16:1;
			uint32_t bit17:1;
			uint32_t bit18:1;
			uint32_t bit19:1;
			uint32_t bit20:1;
			uint32_t bit21:1;
			uint32_t bit22:1;
			uint32_t bit23:1;
			uint32_t bit24:1;
			uint32_t bit25:1;
			uint32_t bit26:1;
			uint32_t bit27:1;
			uint32_t ArcMethod:1; // bit28.套色方式-CCD/光电眼TRUE为CCD
			uint32_t Choose_PressMotor:1; // bit29.压力电机步进快慢选择/TRUE表示快挡位/2021.12.22.165105/hdp
			uint32_t Sensor_Do0:1; // bit30.KSC-012(A)光电眼两路DO设置-DO0
			uint32_t Sensor_Do1:1; // bit31.KSC-012(A)光电眼两路DO设置-DO1
		}Bits32_Sets;
		uint32_t dwFlag;
	}Flag_Ctl;

	//Filter从站精采样数据低通滤波频率|2025.11.15.133945|niu.j
	uint16_t uilowpasscutoff_hz;//低通截至频率				:UINT;
	uint8_t byMode_FineSamData_Filter;
	float rVel_Axis;
}StCalcParam_In;

typedef struct{
	uint16_t auiMinValue[2]												;// (*1=T1采样最小值;2=T2采样最小值*)
	int16_t	 aiMinValuePos[2]										;// (*1=T1采样最小值出现的位置;2=T2采样最小值出现的位置*)
	uint16_t auiMaxValue[2]												;// (*1=T1采样最大值;2=T2采样最大值*)
	int16_t	 aiMaxValuePos[2]										;// (*1=T1采样最大值出现的位置;2=T2采样最大值出现的位置*)
	int16_t	 aiPeakValuePos[2]										;// (*峰值点出现的位置|反极性是最小点;正极性是最大点;*)
	float alrBase[2]													;// (*1=T1路基线;2=T2路基线*)
	//uint16_t auiFSampData_Filtered[2][4000]						;// (*1=T1过滤后的采样数据;2=T2过滤后的采样数据*)
	uint16_t auiFSampData_Filtered[2][3000]						;// (*1=T1过滤后的采样数据;2=T2过滤后的采样数据*)//2024.8.21.195610先把这个空间减小一点，后面可能就不用了
	float alrSignalEffectiveScope[2]									;// (*1=T1信号有效采样幅度;2=T2信号有效幅度采样*)
	float alrThreshold[2][3]									;// (*1,n=T1的第n段阀值;2,n=T2的第n段阀值;*)
	uint8_t abyEdgeCrossPointTotalNumLR[2][3][2]				;// (*1,n,1=T1的第n段阀值前沿交点计数;2,n,2=T2的第n段阀值后沿交点计数|*)
	float alrEdgeCrossPointPosLR[2][3][2]					;// (*1,n,1=T1的第n段阀值和信号前沿相交点位置;2,n,2=T2的第n段阀值和信号后沿相交点位置*)
	uint8_t axThresholdLevelValidFlag[2][3]							;// (*该阀值前后沿都找到就置TRUE*)
	float alrMidlinePos[2][3]									;// (*1,n=T1的第n段参与纵向误差计算的位置pos;2,n=T2的第n段参与纵向误差计算的位置pos*)
	float alrWidthOfThresholdLevel[2][3]						;// (*1,n=T1的第n段阀值切割的信号宽度;2,n=T2的第n段阀值切割的信号宽度*)
}StSignalParsingGroupDetail;//(*两组波门内部信号的分析细节|*)

typedef struct{
	uint16_t uiThreshold			;//(*阀值线|threshold level value||*)
	int16_t aiEdgeLR[2]				;//(*左右边沿位置|left&right edge||*)
	int16_t iMidline				;//(*中心线位置|middle line for calculation||*)
	uint8_t byEdgeValid			;//(*边沿有效标志|edge valid flag||*)
	int16_t iVerrThresholdLevel		;//(*该阀值线的纵向误差|threshold calculation value for vert||*)
	int16_t iHerrThresholdLevel		;//(*该阀值线的横向误差|threshold calculation value for horz||*)
}StDetailOfThresholdLevel;

typedef struct{
	int16_t o_iRtn_V										;//(*错误代码|0.成功|-1.参数无效|-2.找基线失败|-3.计算误差丢失|*)
	int16_t o_iRtn_H										;//(*错误代码|0.成功|-1.参数无效|-2.找基线失败|-3.计算误差丢失|*)
	int16_t o_iVResult									;//(*纵向输出误差|*)
	int16_t o_iHResult									;//(*横向输出误差|*)
	float io_rOMK0_PosConfirmed						;//单标记确认误差位置
	int16_t aiVerror_Gate[2];//计算所得的真实误差纵向-0-跟前色-1-跟任意色
	int16_t aiHerror_Gate[2];//计算所得的真实误差横向-0-跟前色-1-跟任意色
	StSignalParsingGroupDetail astStSignalParsingGroupDetail[2]		;//(*两组波门内部信号的分析细节|*)
	float arBase_use[2];//2路使用的基线值@2025.8.8.154110+
#if KS_USE_WAVE_ALIGN
	//波形补全对齐额外输出的纵/横向误差(独立变量,结构体仅ARM内部使用;不覆盖原o_iVResult/o_iHResult、
	//aiVerror_Gate/aiHerror_Gate、alrMidlinePos与alrWidthOfThresholdLevel)|Yang.zj+用于波形补全对齐 2026.12.03.140421
	int16_t o_iVResult_WA;//波形补全纵向输出误差(丝,独立N幅平均并减修正量;丢失=-32768)
	int16_t o_iRtn_V_WA;//波形补全纵向返回码(0=有效,-3=丢失,-4=色序异常)
	int16_t o_aiVerror_Gate_WA[2];//波形补全逐圈原始纵向误差(丝,未平均未减修正:0=跟前色/单波门,1=跟任意色)
	uint8_t o_abyWA_State[4];//4个通道槽纵向对齐状态(KS_WA_RES_xxx:0学习/旁路,1保持原始,2已对齐/借宽)
	int16_t o_iHResult_WA;//波形补全横向输出误差(丝,由补全50%切割宽度T1-T2合成,独立N幅平均并减修正量;丢失=-32768)
	int16_t o_iRtn_H_WA;//波形补全横向返回码(0=有效,-3=丢失)
	int16_t o_aiHerror_Gate_WA[2];//波形补全逐圈原始横向误差(丝,未平均未减修正:0=跟前色/单波门,1=跟任意色)
	uint8_t o_abyWA_HState[4];//4个通道槽50%宽度对齐状态(KS_WA_RES_xxx:0学习/旁路,1保持原始50%宽,2已双沿对齐)
#endif
}StCalcParam_Out;//(*输出变量*)

typedef struct{
	uint8_t i_xIsValidError;
	int16_t i_iError_0_01mm;
	int16_t i_iVariationBaseValue;
	int16_t i_iBoundaryError_0_01mm;
	int16_t i_iErrorLevel_0_01mm;
	int16_t i_iVariationVariationMin;
	int16_t i_iVariationVariationMax;
}StPickOutFakePointIn;//飞点剔除输入变量
#pragma pack()

//2023.5.24.101338优化误差检测-与主版本同步
int16_t KS_CalcError_ARC(
			uint16_t *i_puiFSampleDataSa1,
			uint16_t *i_puiFSampleDataSa2,
			unsigned int i_dwAdrStCalcParam_In,
			unsigned int i_dwAdrStCalcParam_Out);

int16_t KS_CalcError_ARC_Version(char **msg);

//IO初始化
void GPIOInit(void);
//飞点剔除
//增加横向飞点判断2023.5.24.103307

void KS_FB_PickOutFakePoint_V(  StPickOutFakePointIn stStPickOutFakePointIn,
								uint8_t *o_pxFakeIsConfirmed);
//增加横向飞点判断2023.5.24.103307
void KS_FB_PickOutFakePoint_H(  StPickOutFakePointIn stStPickOutFakePointIn,
								uint8_t *o_pxFakeIsConfirmed);

#pragma pack(1)
//
//typedef struct{
//	int16_t i_iEachGatePointsNr;		//精采样点数
//	uint8_t i_xCalcBaselineByData_FS_OR_RS;//计算基线//TRUE:精采样
//	float i_rMinimumLimitSampVal;//小信号幅度
//	float i_rBaseLine_Rs;//粗采样基线
//	uint8_t i_byThresNum;//阀值数量-3
//	uint8_t i_byMarkTypeId;//色标形式
//	uint8_t i_xSignalPolarityIsNegative;//信号极性
//	uint8_t i_xCalcErr_V_Single;//计算单眼跟1色纵向误差
//	uint8_t i_xUseErr_V_Single;//使用单眼跟1色纵向误差
//	uint8_t i_xCalcErr_H_Single;//计算单眼跟1色纵向误差
//	uint8_t i_xUseErr_H_Single;//使用单眼跟1色纵向误差
//	uint8_t i_xCalcErr_V_Follow_1U;//计算跟1色纵向误差-间接跟
//	uint8_t i_xUseErr_V_Follow_1U;//使用跟1色纵向误差-间接跟
//	uint8_t i_xCalcErr_H_Follow_1U;//计算跟1色纵向误差-间接跟
//	uint8_t i_xUseErr_H_Follow_1U;//使眼跟1色纵向误差-间接跟
//	//2024.8.26.001457
//	float i_rInversedPrecision;//系统精度，实际计算值
//	int16_t i_iMarkArrangeModal;//标序
//	uint8_t i_byColorIdCurrent;//色序
//	uint8_t i_byColorIdFollow;//跟踪色序
//	int16_t i_iAverage_V;//纵向平均
//	int16_t i_iAverage_H;//横向平均
//	float i_rAdjust_V;//纵向修正
//	float i_rAdjust_H;//横向修正
//	uint8_t i_byTriMark_SideC;//梯形色标直边
//	uint8_t i_byTriMark_SideB;//梯形色标直边
//	//平均需要的内容
//	int16_t							iBufferedIndexRd											;//(*buffered array read index|*)
//	int16_t							iBufferedIndexWr											;//(*buffered array write index|*)
//	int16_t							iPushedErrItemsAtLeast										;//
//	int16_t							iBufferedIndexRd_H											;//(*buffered array read index|*)
//	int16_t							iBufferedIndexWr_H											;//(*buffered array write index|*)
//	int16_t							iPushedErrItemsAtLeast_H										;//
//	float							alrErrorBufferedV[20]										;
//	float							alrErrorBufferedH[20]										;
//	int16_t							iCountForSignalLost;
//	int16_t							iCountForSignalLost_H;
//	//输出变量
//	int16_t o_iRtn_V										;//(*错误代码|0.成功|-1.参数无效|-2.找基线失败|-3.计算误差丢失|*)
//	int16_t o_iRtn_H										;//(*错误代码|0.成功|-1.参数无效|-2.找基线失败|-3.计算误差丢失|*)
//	int16_t o_iVResult									;//(*纵向输出误差|*)
//	int16_t o_iHResult									;//(*横向输出误差|*)
//	//输出监控变量
//	int16_t iResult_V_Followpre;
//	int16_t iResult_H_Followpre;
//	int16_t iResult_V_Follow_1U;
//	int16_t iResult_H_Follow_1U;
//	int16_t iResult_V_Follow_1U_New;
//	int16_t iResult_H_Follow_1U_New;
//	//2024.8.31.125632||峰值要处理一下滤波------------
//	uint16_t auiPeakValue[2][16][10];//两路信号、16组波形、最大支持19次滤波
//	uint8_t byNum_PeakValueFilter;//滤波次数
//	uint8_t abyCnt_PeakValue[2][16];
//
//}StCalcParam_Use_New;
#pragma pack()
//
//uint8_t KS_Singal_Process(
//		uint8_t i_xEn,
//		uint16_t* i_puiFineData,
//		float i_rBase,
//		StCalcParam_Use_New* i_pstStCalcParam_Use_New,
//		float i_parWidthOfThressholdLevel[3],
//		float i_parMidlinePos[3],
//		uint8_t i_paxThresholdLevelValidFlag[3],
//		uint8_t i_byNum_PeakValueFilter,//波形峰值滤波次数
//		uint16_t auiData_Filter[10],//对波形峰值进行滤波
//		uint8_t* i_pbyCnt_PeakValueFilter
//);
//
//void KS_FilterPoints_FS(
//		uint16_t* i_puiFineData,//精采样数据起始
//		int16_t i_iEachGatePointsNr,//点数
//		uint16_t* i_puiMinValue,//最小值
//		int16_t* i_piMinValuePos,//最小值位置
//		uint16_t* i_puiMaxValue,//最大值
//		int16_t* i_piMaxValuePos,//最大值位置
//		uint16_t i_pauiFSData_Filtered[1500],//滤波后的数据
//		uint16_t i_pauiTemp_FilerPort[3],//滤波需要的数组
//		float* i_prSignalEffectiveScope,//有效幅度
//		int16_t* i_piPeakValuePos,//峰值位置
//		uint8_t i_byFilterPoints,//滤波次数
//		uint8_t i_xSignalPolarityIsNegative,//极性
//		float i_rBase,//基线
//		//2024.8.31.170638
//		uint8_t i_byNum_PeakValueFilter,//波形峰值滤波次数
//		uint16_t auiData_Filter[10],//对波形峰值进行滤波
//		uint8_t* i_pbyCnt_PeakValueFilter
//);
//
////2024.8.17.152017增加一种间接计算根1色误差方法niu.j||不知到空间够不够
//uint8_t KS_CalcErr_ARC_New(
//		uint16_t* i_puiFSampleDataSa1,//精采样数据起始
//		uint16_t* i_puiFSampleDataSa2,
//		float i_arBase[2],
//		StCalcParam_Use_New* i_pstStCalcParam_Use_New
//);
//
//void KS_CalcBaselineByData_FS_Singal(uint16_t *i_puiFSdata,//精采样数据入口地址1
//		int16_t i_iTotalPoints,//精采样点数|默认按0.02系统精度是20mm宽度
//		uint8_t i_xIsNegPolarity,//信号极性|原始采集信号反极性，显示做了反向处理
//		uint8_t i_xCalibrateTwice,//二次校准基线
//		float* o_prBase);
//
////2024.8.26.105544+
////获取阀值位置,输出阀值位置和标志
//void KSGetThresholdPos(float baseline,//基线值@波形是原始波形,该值是大值
//						uint8_t signalpolarityisnegative,//正反信号标志@有效了为反信号，正极性
//						float scopelevelratio,//阀值比例,默认 0.25 0.5 0.7
//						int16_t fsdata_num,//精采样点数
//						uint16_t afsdata_filter[],//auiFSData_Filtered[1500],//滤波后的数据指针
//						float signaleffectivescope,//有效幅值@该值是小值
//						int16_t peakvaluepos,//峰值位置
//						float smallsignalval,//小信号的值
//						//输出
//						uint8_t* pfindit_frontedge,//找到了前沿标志
//						float* ppos_frontedge,//前沿位置
//						uint8_t* pfindit_backedge,//找到后沿标志
//						float* ppos_backedge);//后沿位置*/
//
//void KSFsDataFilter(float baseline,//基线值@波形是原始波形
//				char signalpolarityisnegative,//正反信号标志@有效了为反信号，正极性@正常是1
//				uint8_t filterpoints,//滤波次数
//				uint16_t afsdata[],//精采样数据数组
//				int16_t fsdata_num,//精采样点数
//				//输出
//				uint16_t afsdata_filter[],//滤波后的数据
//				float* psignaleffectivescope,//有效幅值
//				int16_t* ppeakvaluepos);//峰值位置

#endif /* CALCERR_H_ */

