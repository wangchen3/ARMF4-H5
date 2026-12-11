/*
 * KS_FB_ProSample.h
 *
 *  Created on: Jul 30, 2024
 *      Author: 17500
 */

#ifndef KS_FB_PROSAMPLE_H_
#define KS_FB_PROSAMPLE_H_

#include "base.h"
#include "comm.h"
#include "ks_wave_align.h"

#if KS_USE_WAVE_ALIGN
//波形补全额外输出的独立纵/横向误差全局变量(定义在KS_FB_ProSample.c;不覆盖原误差变量)|Yang.zj+用于波形补全对齐 2026.12.03.140421
extern INT g_iVResult_WaveAlign;				//波形补全纵向输出误差(丝,独立截尾/算术平均并减修正量;丢失=-32768)
extern INT g_aiVerror_Gate_WaveAlign[2];		//波形补全逐圈原始纵向误差(丝:0=跟前色/单波门,1=跟任意色)
extern INT g_iHResult_WaveAlign;				//波形补全横向输出误差(丝,由补全50%宽度T1-T2合成,独立平均并减修正量;丢失=-32768)
extern INT g_aiHerror_Gate_WaveAlign[2];		//波形补全逐圈原始横向误差(丝:0=跟前色/单波门,1=跟任意色)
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
	uint8_t i_byType_Device/*设备类型*/);  //输出精彩样到位标志
//
////2025.07.17.103432//xi.hy//切换精采样数据通道
//void KS_Switch_FSChannel(uint8_t* pbySignalSelect, //当前选择的通道
//						uint8_t bySignalSelect_Pre);//上一次的通道选择值

#endif /* KS_FB_PROSAMPLE_H_ */
