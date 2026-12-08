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
