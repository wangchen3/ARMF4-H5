/*
 * KS_FB_DacOutCtl.h
 *
 *  Created on: Jul 22, 2025
 *      Author: 17500
 */

#ifndef KS_FB_DACOUTCTL_H_
#define KS_FB_DACOUTCTL_H_

#include "stdint.h"
#include "base.h"
//2025.11.5.102636 偏移地址研究院要求标准统一,在gtd库里做了这片地址访问区分@moonboxpro主站不访问这片地址
//主站定义的这片地址既是月光宝盒pro参数又是驱动器上的本地io中的io输出
//2025.7.22.113946|wei.n|移植
#define ADR_OFFSET_T1			0x3A0		//T1偏移
#define ADR_SOURCE_LIGHT_T1		0x3A8		//T1光源
#define ADR_BIAS_T1				0x3B0		//T1偏置
#define ADR_BRIGHTNESS_LIGHT_T1 0x3B8		//T1亮度

#define ADR_OFFSET_T2			0x3C0		//T2偏移
#define ADR_SOURCE_LIGHT_T2		0x3C8		//T2光源
#define ADR_BIAS_T2				0x3D0		//T2偏置
#define ADR_BRIGHTNESS_LIGHT_T2 0x3D8		//T2亮度

void KS_FB_DacOutCtl(float i_rOffSet_T1,			   //T1偏移
					float i_rSource_Light_T1,   		//T1光源
					float i_rBias_T1,					//T1偏置
					float i_rBrightness_Light_T1,		//T1亮度
					float i_rOffSet_T2,				   //T2偏移
					float i_rSource_Light_T2,   		//T2光源
					float i_rBias_T2,					//T2偏置
					float i_rBrightness_Light_T2)	;	//T2亮度

//2026.03.02.102218//二分法寻找偏移线性区
void KS_SearchLinearZone_Offset(uint8_t i_xEn,//使能
								float i_fBaseLine,//基线
								float* i_pfOffset,//偏移
								float* i_pfBaseLine_SearchMin,//二分查找的下限值
								float* i_pfBaseLine_SearchMax//二分查找的上限值
								);

//2025.11.16.110525//xi.hy//自动聚焦_偏移自调整处理
void KS_OffsetAutoCtl(float i_rBase, //基线
						float* i_prOffset,//偏移
						float i_rBaseTar,//目标基线
						float i_rKp,
						float i_rKd,
						int16_t i_iTimeAdjust_ms,//调整周期
						int16_t* i_piError_Pre,//上一次的偏差
						uint8_t i_byMaxRsData,//粗采样最大值
						uint8_t i_xLimitOut,//是否需要处理输出值
						float i_fScale_Down//输出值缩小比例
						);

//2025.11.28.094727//自动聚焦_偏移自调整封装
void KS_OffsetAutoCtl_T1T2(uint8_t i_xEn,//调整使能
							uint8_t i_xLocalAxisRollerDn,//压辊状态
							uint16_t* i_puiSwitchAndState_OffsetCtl,//偏移自调的开关及状态
							uint8_t i_xFlag_Print,//印刷状态
							float i_rVel_Axis,//轴速度
							float i_fGirth,//版周长
							volatile uint16_t* i_puiCtlTime_OffsetAutoCtl,//偏移自调控制时间计数
							uint8_t i_uiBase_Tar_OffsetCtl_T1,//T1目标基线
							uint8_t i_uiBase_Tar_OffsetCtl_T2,//T2目标基线
							float i_fBaseLine_T1,//T1基线
							float i_fBaseLine_T2,//T2基线
							uint16_t i_wBaseLineVer,//基线版本号(每次基线刷新+1，供二分握手)
							float* i_pfOffset_T1,//T1偏移
							float* i_pfOffset_T2,//T2偏移
							float i_fKp_T1,
							float i_fKd_T1,
							float i_fKp_T2,
							float i_fKd_T2,
							uint8_t i_byMinRsData_T1,//T1粗采样最小值
							uint8_t i_byMinRsData_T2,//T2粗采样最小值
							uint8_t i_byMaxRsData_T1,//T1粗采样最大值
							uint8_t i_byMaxRsData_T2,//T2粗采样最大值
							volatile uint16_t* i_puiTime_xBaseDone_OffsetAutoCtl,//基线稳定多久计数
							volatile uint32_t* i_pdwRemainTime_OffsetCtl//本次调整持续时间计数
							);

//2025.11.28.161834//xi.hy//月光宝盒Pro 自动聚焦处理
void KS_AutoFocusCtl_MoonPro(uint8_t i_xEn,
							StGlobalParam* i_pstStGlobalParam,
							volatile uint16_t* i_puiCtlTime_OffsetAutoCtl,//偏移自调控制时间计数
							volatile uint16_t* i_puiTime_xBaseDone_OffsetAutoCtl,//基线稳定多久计数
							volatile uint32_t* i_pdwRemainTime_OffsetCtl//本次调整持续时间计数
							);

#endif /* KS_FB_DACOUTCTL_H_ */
