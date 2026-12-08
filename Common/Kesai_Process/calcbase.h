/*
 * calcbase.h
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */


#ifndef CALCBASE_H_
#define CALCBASE_H_

#include "base.h"
void KS_CalcBaselineByData_RS(uint8_t *i_pbyRSdata1,//粗采样数据T1入口地址
		uint8_t* i_pbyRSdata2,//粗采样第二路入口地址；
		int16_t i_iTotalPoints,//粗采样数据点数|最大4000
		int16_t i_iZoomCoef,//由于精采样是16bits，粗采样数据8bits，所以放大系数默认256|
		uint8_t i_xCalibrateTwice,
		float i_alrBase[2]);//对找到的基线进行二次校准
void KS_CalcBaselineByData_FS(uint16_t *i_puiFSdata1,//精采样数据入口地址1
		uint16_t *i_puiFSdata2,//精采样数据入口地址2
		int16_t i_iTotalPoints,//精采样点数|默认按0.02系统精度是20mm宽度
		uint8_t i_xIsNegPolarity[2],//信号极性|原始采集信号反极性，显示做了反向处理
		uint8_t i_xCalibrateTwice,//二次校准基线
		float o_alrBase[2]);
float KS_RatioL_ByThresholdCutting(float i_lrThresholdY, //阀值水平|
		float i_lrPreviousY, //之前一点的采样值
		float i_lrCurrentY);//当前采样值

int16_t KS_AutoFindGate(
		uint8_t *i_pbyRSdata1,
		int16_t i_iUseBase,
		StGlobalParam *i_pstStGlobalParam,
		int16_t i_iTotalPoints);

#endif /* CALCBASE_H_ */

