/*
 * KS_FB_DacOutCtl.c
 *
 *  Created on: Jul 22, 2025
 *      Author: 17500
 */
//2025.7.22.113946|wei.n|移植
#include "KS_FB_DacOutCtl.h"
#include "KesaiAPI.h"
#include "base.h"
#include "stdlib.h"
#include "modbus485.h"
#include "KS_FB_OffsetLightAuto.h"

#if KS_NEW_MOONBOX_PRO
extern uint8_t App_OffsetMirrorR(uint8_t eye);
#endif

void KS_FB_DacOutCtl(float i_rOffSet_T1,			   //T1偏移
					float i_rSource_Light_T1,   		//T1光源
					float i_rBias_T1,					//T1偏置
					float i_rBrightness_Light_T1,		//T1亮度
					float i_rOffSet_T2,				   	//T2偏移
					float i_rSource_Light_T2,  			 //T2光源
					float i_rBias_T2,					//T2偏置
					float i_rBrightness_Light_T2)		 //T2偏置
{

	float fCoeff = 65535 / 5.0;//5V电压对应65535|输入的参数未电压值
	static float rOffSet_T1_Pre=0;
	static float rSource_Light_T1_Pre=0;
	static float rBias_T1_Pre=0;
	static float rBrightness_Light_T1_Pre=0;
	static float rOffSet_T2_Pre=0;
	static float rSource_Light_T2_Pre=0;
	static float rBias_T2_Pre=0;
	static float rBrightness_Light_T2_Pre=0;
	uint16_t wOffSet_T1=0;
	uint16_t wSource_Light_T1=0;
	uint16_t wBias_T1=0;
	uint16_t wBrightness_Light_T1=0;
	uint16_t wOffSet_T2=0;
	uint16_t wSource_Light_T2=0;
	uint16_t wBias_T2=0;
	uint16_t wBrightness_Light_T2=0;
	int16_t iRtn;
#if KS_NEW_MOONBOX_PRO
	static uint8_t mirror1Previous, mirror2Previous;
	const uint8_t mirror1 = App_OffsetMirrorR(1);
	const uint8_t mirror2 = App_OffsetMirrorR(2);
#endif
	//修改了才写值
	if(i_rOffSet_T1!=rOffSet_T1_Pre
#if KS_NEW_MOONBOX_PRO
	    || mirror1 != mirror1Previous
#endif
	) //T1偏移
	{
		wOffSet_T1=i_rOffSet_T1*fCoeff;
#if KS_NEW_MOONBOX_PRO
		//Yang.zj 2026.12.23.145949 R偏移镜像起点改为3.4V(R偏移数字与其他色一致)
		if (mirror1) wOffSet_T1 = (wOffSet_T1 > KS_MOONBOX_PRO_MIRROR_CODE) ? 0u : (uint16_t)(KS_MOONBOX_PRO_MIRROR_CODE - wOffSet_T1);
		mirror1Previous = mirror1;
#endif
		iRtn = GT_RN_WriteFPGA(ADR_OFFSET_T1, &wOffSet_T1);
        KS_OLA_OnDac(0,OLA_OFFSET,wOffSet_T1,iRtn);
	}

	if(i_rSource_Light_T1!=rSource_Light_T1_Pre) //T1光源
	{
		wSource_Light_T1=i_rSource_Light_T1*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_SOURCE_LIGHT_T1, &wSource_Light_T1);
        KS_OLA_OnDac(0,OLA_LIGHT,wSource_Light_T1,iRtn);
	}

	if(i_rBias_T1!=rBias_T1_Pre) //T1偏置
	{
		wBias_T1=i_rBias_T1*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_BIAS_T1, &wBias_T1);
	}

	if(i_rBrightness_Light_T1!=rBrightness_Light_T1_Pre) //T1亮度
	{
		wBrightness_Light_T1=i_rBrightness_Light_T1*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_BRIGHTNESS_LIGHT_T1, &wBrightness_Light_T1);
	}

	if(i_rOffSet_T2!=rOffSet_T2_Pre
#if KS_NEW_MOONBOX_PRO
	    || mirror2 != mirror2Previous
#endif
	) //T2偏移
	{
		wOffSet_T2=i_rOffSet_T2*fCoeff;
#if KS_NEW_MOONBOX_PRO
		//Yang.zj 2026.12.23.145949 R偏移镜像起点改为3.4V(R偏移数字与其他色一致)
		if (mirror2) wOffSet_T2 = (wOffSet_T2 > KS_MOONBOX_PRO_MIRROR_CODE) ? 0u : (uint16_t)(KS_MOONBOX_PRO_MIRROR_CODE - wOffSet_T2);
		mirror2Previous = mirror2;
#endif
		iRtn = GT_RN_WriteFPGA(ADR_OFFSET_T2, &wOffSet_T2);
        KS_OLA_OnDac(1,OLA_OFFSET,wOffSet_T2,iRtn);
	}

	if(i_rSource_Light_T2!=rSource_Light_T2_Pre) //T2光源
	{
		wSource_Light_T2=i_rSource_Light_T2*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_SOURCE_LIGHT_T2, &wSource_Light_T2);
        KS_OLA_OnDac(1,OLA_LIGHT,wSource_Light_T2,iRtn);
	}

	if(i_rBias_T2!=rBias_T2_Pre) //T1偏置
	{
		wBias_T2=i_rBias_T2*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_BIAS_T2, &wBias_T2);
	}

	if(i_rBrightness_Light_T2!=rBrightness_Light_T2_Pre) //T1亮度
	{
		wBrightness_Light_T2=i_rBrightness_Light_T2*fCoeff;
		iRtn = GT_RN_WriteFPGA(ADR_BRIGHTNESS_LIGHT_T2, &wBrightness_Light_T2);
	}
	if(iRtn !=0);//2025.9.9.115149 优化警告 by liu.yt

	rOffSet_T1_Pre=i_rOffSet_T1;
	rSource_Light_T1_Pre=i_rSource_Light_T1;
	rBias_T1_Pre=i_rBias_T1;
	rBrightness_Light_T1_Pre=i_rBrightness_Light_T1;
	rOffSet_T2_Pre=i_rOffSet_T2;
	rSource_Light_T2_Pre=i_rSource_Light_T2;
	rBias_T2_Pre=i_rBias_T2;
	rBrightness_Light_T2_Pre=i_rBrightness_Light_T2;
}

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
						)
{
	int16_t iError_Cur;//当前偏差
	float rError_Rate;//偏差变化率
	float rOffset;//偏移值
	float rValue_Output_Temp;//输出值临时
	float rValue_Delta;//本次调整值
	int16_t iError_Pre_Temp=*i_piError_Pre;//获取上一次偏差

	iError_Cur=i_rBaseTar-i_rBase;//当前偏差
	//边界处理
	if(i_rBase>=255)//基线已最大，不能再增加偏移
	{
		if(iError_Cur>=0)
			iError_Cur=0;
	}
	else if(i_rBase<=0)//基线已最小，不能再减小偏移
	{
		if(iError_Cur<=0)
			iError_Cur=0;
	}
	rError_Rate=(iError_Cur-iError_Pre_Temp)/i_iTimeAdjust_ms*1000;//偏差变化率
	rValue_Delta=i_rKp*iError_Cur+i_rKd*rError_Rate;//本次调整值

	if(i_xLimitOut)//需要处理输出值
	{

		rValue_Delta=rValue_Delta/i_fScale_Down;

		//去除基线死区
//		if(i_rBase>1 && i_rBase<254 && i_byMaxRsData>=5)//认为波形已经出来，将输出值尽量小
//		{
//			rValue_Delta=rValue_Delta/5.0;
//		}
//		else
//		{
//			;
//		}
	}

	rOffset=*i_prOffset;//获取偏移值
	rValue_Output_Temp=rOffset+rValue_Delta;//计算输出值
	//输出值限幅
	if(rValue_Output_Temp>5)
		rValue_Output_Temp=5;
	else if(rValue_Output_Temp<0)
		rValue_Output_Temp=0;

	//偏移值输出出去
	*i_prOffset=rValue_Output_Temp;
	//前一次偏差输出出去
	*i_piError_Pre=iError_Cur;
}

//2026.03.02.102218//二分法寻找偏移线性区
void KS_SearchLinearZone_Offset(uint8_t i_xEn,//使能
								float i_fBaseLine,//基线
								float* i_pfOffset,//偏移
								float* i_pfBaseLine_SearchMin,//二分查找的下限值
								float* i_pfBaseLine_SearchMax//二分查找的上限值
								)
{
	//变量定义
	float fBaseLine_Min=0;//基线下限值
	float fBaseLine_Max=254;//基线上限值
	float fOffset_Min=0.001;//偏移下限值
	float fOffset_Max=5;	//偏移上限值
	float fOffset_Cur=*i_pfOffset;//当前偏移值
	float fOffset_OutPut=0;	//本次偏移输出值
	float fBaseLine_SearchMin_Temp=0;
	float fBaseLine_SearchMax_Temp=0;

	if(i_xEn)
	{
		if(i_fBaseLine<=fBaseLine_Min)//基线在下限
			*i_pfBaseLine_SearchMin=fOffset_Cur;
		else if(i_fBaseLine>=fBaseLine_Max) //基线在上限
			*i_pfBaseLine_SearchMax=fOffset_Cur;
		else
			return;

		//偏移值计算
		fBaseLine_SearchMin_Temp=*i_pfBaseLine_SearchMin;
		fBaseLine_SearchMax_Temp=*i_pfBaseLine_SearchMax;
		fOffset_OutPut=(fBaseLine_SearchMin_Temp+fBaseLine_SearchMax_Temp)/2.0;

		//边界保护
		if(fOffset_OutPut>fOffset_Max)
			fOffset_OutPut=fOffset_Max;
		else if(fOffset_OutPut<fOffset_Min)
			fOffset_OutPut=fOffset_Min;

		//偏移实际输出
		*i_pfOffset=fOffset_OutPut;
	}
}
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
							)
{
	//局部变量处理
	static uint8_t xLocalAxisRollerDn_Pre;
	uint16_t uiCtlTime_OffsetAutoCtl=*i_puiCtlTime_OffsetAutoCtl;
	uint16_t uiTime_xBaseDone_OffsetAutoCtl=*i_puiTime_xBaseDone_OffsetAutoCtl;
	uint32_t dwRemainTime_OffsetCtl=*i_pdwRemainTime_OffsetCtl;
	uint8_t xManu_OffsetCtl;
	int16_t iTimeCycle_OffsetCtl=2000;
	float fOffset_Min_Init=0.001;
	float fOffset_Max_Init=5;
	static int16_t iError_Pre_T1;
	static int16_t iError_Pre_T2;
	static uint8_t uiBaseLine_Pre_T1;
	static uint8_t uiBaseLine_Pre_T2;
	static float fScale_Down_T1=1.0;
	static float fScale_Down_T2=1.0;
	static float fOffset_SearchMin_T1;
	static float fOffset_SearchMax_T1;
	static float fOffset_SearchMin_T2;
	static float fOffset_SearchMax_T2;
	static uint8_t xInit_SerachLinear_Offset;
	static uint16_t wBaseLineVer_Pre=0;//上次二分时的基线版本号
	static uint8_t xWaitingNewBase=0;//1=正在等待新基线刷新




	if(i_xEn)
	{
		//进入印刷状态并且第一次压辊时,启动一次自调
		if(i_xLocalAxisRollerDn && i_xFlag_Print && !xLocalAxisRollerDn_Pre)
		{
			//触发一次手动偏移自调
			//KSSetDataBit(i_puiSwitchAndState_OffsetCtl,1,4);
		}
		//某一路信号印刷过程中完全丢失，自动自调一次
		if(i_xLocalAxisRollerDn && i_xFlag_Print && (i_byMaxRsData_T1<=5 || i_byMaxRsData_T2<=5 || i_byMinRsData_T1>=250 || i_byMinRsData_T2>=250))
		{
			//触发一次手动偏移自调
			//KSSetDataBit(i_puiSwitchAndState_OffsetCtl,1,4);
		}
		//获取上一次印刷状态和压辊状态
		xLocalAxisRollerDn_Pre=i_xLocalAxisRollerDn;

		xManu_OffsetCtl = KSGetDataBit(i_puiSwitchAndState_OffsetCtl,4) /*&& i_xFlag_Print*/;


		if(xManu_OffsetCtl == 1)//手动开关打开或者自动进入
		{
			//二分法寻找线性区
			if(i_fBaseLine_T1>0 && i_fBaseLine_T1<254 && i_fBaseLine_T2>0 && i_fBaseLine_T2<254)//线性区
			{
				//一些值的处理
				xInit_SerachLinear_Offset=0;

				//偏移自调整周期 2000ms
				if(uiCtlTime_OffsetAutoCtl>=iTimeCycle_OffsetCtl)
				{
					//T1
					if(abs(uiBaseLine_Pre_T1-i_fBaseLine_T1)>=50)//基线震荡
					{
						fScale_Down_T1=fScale_Down_T1+2.0;
						if(fScale_Down_T1>=20)
							fScale_Down_T1=20;
					}
					//T2
					if(abs(uiBaseLine_Pre_T2-i_fBaseLine_T2)>=50)//基线震荡
					{
						fScale_Down_T2=fScale_Down_T2+2.0;
						if(fScale_Down_T2>=20)
							fScale_Down_T2=20;
					}
					//T1
					KS_OffsetAutoCtl(i_fBaseLine_T1,
										i_pfOffset_T1,
										i_uiBase_Tar_OffsetCtl_T1,//目标基线
										i_fKp_T1,//kp
										i_fKd_T1,//kd
										iTimeCycle_OffsetCtl,//调整周期
										&iError_Pre_T1,
										i_byMaxRsData_T1,
										1,
										fScale_Down_T1);
					//T2
					KS_OffsetAutoCtl(i_fBaseLine_T2,
										i_pfOffset_T2,
										i_uiBase_Tar_OffsetCtl_T2,//目标基线
										i_fKp_T2,//kp
										i_fKd_T2,//kd
										iTimeCycle_OffsetCtl,//调整周期
										&iError_Pre_T2,
										i_byMaxRsData_T2,
										1,
										fScale_Down_T2);

					//清除计数
					*i_puiCtlTime_OffsetAutoCtl=0;

					//记录上次的基线值
					uiBaseLine_Pre_T1=i_fBaseLine_T1;
					uiBaseLine_Pre_T2=i_fBaseLine_T2;
				}
				//调整到误差10以内，持续3秒就自动退出
				if(abs(i_fBaseLine_T1-i_uiBase_Tar_OffsetCtl_T1)<=10 &&
					abs(i_fBaseLine_T2-i_uiBase_Tar_OffsetCtl_T2)<=10)
				{
					if(uiTime_xBaseDone_OffsetAutoCtl>=3000)
					{
						xManu_OffsetCtl=0;
					}
				}
				else
				{
					//基线稳定了多久计数
					*i_puiTime_xBaseDone_OffsetAutoCtl=0;
					//本次调整持续超过10min或者压辊抬起来了,就强制退出
					if(dwRemainTime_OffsetCtl>=600000 /*|| !i_xLocalAxisRollerDn*/)
					{
						xManu_OffsetCtl=0;
					}
				}
			}
			else//处于非线性区
			{
				//一些值处理
				fScale_Down_T1=1.0;
				fScale_Down_T2=1.0;
				*i_puiTime_xBaseDone_OffsetAutoCtl=0;
				*i_pdwRemainTime_OffsetCtl=0;

				//二分查找偏移线性区的初始化，只执行一次
				if(!xInit_SerachLinear_Offset)
				{
					fOffset_SearchMin_T1=fOffset_Min_Init;
					fOffset_SearchMax_T1=fOffset_Max_Init;
					fOffset_SearchMin_T2=fOffset_Min_Init;
					fOffset_SearchMax_T2=fOffset_Max_Init;
					//清除计数
					*i_puiCtlTime_OffsetAutoCtl=0;

					xInit_SerachLinear_Offset=1;
					wBaseLineVer_Pre=i_wBaseLineVer; xWaitingNewBase=1;//2026.08.10 首次也要等握手:避免用进入瞬间的旧基线/offset切换混合圈基线污染搜索区间(详见CLAUDE.md)
				}


				//基线版本号握手：仅在基线已刷新(版本号前进)后才二分，避免用旧基线污染搜索区间
				uint8_t xDoBisect=1;
				if(xWaitingNewBase)
				{
					if(i_wBaseLineVer==wBaseLineVer_Pre)//版本号未前进→基线未刷新
					{
						xDoBisect=0;//跳过本次二分
						//兜底：长时间等不到新基线(采样异常)则退出
						if(*i_puiCtlTime_OffsetAutoCtl>=60000)
							xManu_OffsetCtl=0;
					}
				}
				if(xDoBisect)
				{
					//T1
					KS_SearchLinearZone_Offset(1,
							i_fBaseLine_T1,
							i_pfOffset_T1,
							&fOffset_SearchMin_T1,
							&fOffset_SearchMax_T1);
					//T2
					KS_SearchLinearZone_Offset(1,
							i_fBaseLine_T2,
							i_pfOffset_T2,
							&fOffset_SearchMin_T2,
							&fOffset_SearchMax_T2);

					wBaseLineVer_Pre=i_wBaseLineVer;//记录本次版本号
					xWaitingNewBase=1;//等下一次刷新
					*i_puiCtlTime_OffsetAutoCtl=0;//重置等待超时计时
				}
			}

			//写入到系参数中,发到屏幕上
			KSSetDataBit(i_puiSwitchAndState_OffsetCtl,xManu_OffsetCtl,4);
			//输出正在自调整标志
			KSSetDataBit(i_puiSwitchAndState_OffsetCtl,1,9);

		}
		else
		{
			//清除计数
			KSSetDataBit(i_puiSwitchAndState_OffsetCtl,0,9);
			*i_puiCtlTime_OffsetAutoCtl=0;
			*i_puiTime_xBaseDone_OffsetAutoCtl=0;
			*i_pdwRemainTime_OffsetCtl=0;
			fScale_Down_T1=1;
			fScale_Down_T2=1;
			//防止自动打开后第一次误判基线震荡
			uiBaseLine_Pre_T1=i_fBaseLine_T1;
			uiBaseLine_Pre_T2=i_fBaseLine_T2;
			xInit_SerachLinear_Offset=0;
			xWaitingNewBase=0;
		}
	}
	else
	{
		//清除计数
		KSSetDataBit(i_puiSwitchAndState_OffsetCtl,0,9);
		*i_puiCtlTime_OffsetAutoCtl=0;
		*i_puiTime_xBaseDone_OffsetAutoCtl=0;
		*i_pdwRemainTime_OffsetCtl=0;
		fScale_Down_T1=1;
		fScale_Down_T2=1;
		xInit_SerachLinear_Offset=0;
		xWaitingNewBase=0;
	}

}

//2025.11.28.161834//xi.hy//月光宝盒Pro 自动聚焦处理
void KS_AutoFocusCtl_MoonPro(uint8_t i_xEn,
							StGlobalParam* i_pstStGlobalParam,
							volatile uint16_t* i_puiCtlTime_OffsetAutoCtl,//偏移自调控制时间计数
							volatile uint16_t* i_puiTime_xBaseDone_OffsetAutoCtl,//基线稳定多久计数
							volatile uint32_t* i_pdwRemainTime_OffsetCtl//本次调整持续时间计数
							)
{

	//局部变量定义
	uint8_t bySignalSelect_T1;//T1当前通道选择
	uint8_t bySignalSelect_T2;//T2当前通道选择
	uint8_t byMinRsData_T1;//T1粗采样最小值
	uint8_t byMinRsData_T2;//T2粗采样最小值
	uint8_t byMaxRsData_T1;//T1粗采样最大值
	uint8_t byMaxRsData_T2;//T2粗采样最大值
	uint8_t xT1Antipolarity;//T1反极性
	uint8_t xT2Antipolarity;//T1反极性
	uint8_t byBaseTar_T1;//T1基线目标值
	uint8_t byBaseTar_T2;//T2基线目标值
	if(i_xEn)
	{
		bySignalSelect_T1 = GET_CUR_CHANNEL_RGB(i_pstStGlobalParam->bySignalSelect,1);//T1当前通道选择
		bySignalSelect_T2 = GET_CUR_CHANNEL_RGB(i_pstStGlobalParam->bySignalSelect,2);//T2当前通道选择

		//T1
		if(bySignalSelect_T1==CURR_VISU_G) //选择的是G通道
		{
			byMinRsData_T1=i_pstStGlobalParam->byMinRsData_T1G;
			byMaxRsData_T1=i_pstStGlobalParam->byMaxRsData_T1G;
		}
		else if(bySignalSelect_T1==CURR_VISU_B)//选择的是B通道
		{
			byMinRsData_T1=i_pstStGlobalParam->byMinRsData_T1B;
			byMaxRsData_T1=i_pstStGlobalParam->byMaxRsData_T1B;
		}
		else//默认R通道
		{
			byMinRsData_T1=i_pstStGlobalParam->byMinRsData_T1R;
			byMaxRsData_T1=i_pstStGlobalParam->byMaxRsData_T1R;
		}

		//T2
		if(bySignalSelect_T2==CURR_VISU_G) //选择的是G通道
		{
			byMinRsData_T2=i_pstStGlobalParam->byMinRsData_T2G;
			byMaxRsData_T2=i_pstStGlobalParam->byMaxRsData_T2G;
		}
		else if(bySignalSelect_T2==CURR_VISU_B)//选择的是B通道
		{
			byMinRsData_T2=i_pstStGlobalParam->byMinRsData_T2B;
			byMaxRsData_T2=i_pstStGlobalParam->byMaxRsData_T2B;
		}
		else//默认R通道
		{
			byMinRsData_T2=i_pstStGlobalParam->byMinRsData_T2R;
			byMaxRsData_T2=i_pstStGlobalParam->byMaxRsData_T2R;
		}

		//2026.01.24.164933//偏移自调
		//根据正反极性确认目标基线值
		xT1Antipolarity=KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,2) || KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,11);
		xT2Antipolarity=KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,3) || KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,12);
		if(xT1Antipolarity)//T1反极性
		{
			byBaseTar_T1=128;
		}
		else
		{
			byBaseTar_T1=30;
		}

		if(xT2Antipolarity)//T2反极性
		{
			byBaseTar_T2=128;
		}
		else
		{
			byBaseTar_T2=30;
		}

		KS_OffsetAutoCtl_T1T2(1,//调整使能
								i_pstStGlobalParam->xLocalAxisRollerDn,//压辊状态
								&i_pstStGlobalParam->uiSomeCtlBit_RW,//偏移自调的开关及状态
								i_pstStGlobalParam->xFlag_Print,//印刷状态
								i_pstStGlobalParam->rVelocity,//轴速度
								i_pstStGlobalParam->rGirth_Sam,//版周长
								i_puiCtlTime_OffsetAutoCtl,//偏移自调控制时间计数
								//2026.05.29.181431
								byBaseTar_T1,//T1目标基线
								byBaseTar_T2,//T2目标基线
								i_pstStGlobalParam->fBaseLine_T1_OffsetCtl,//T1基线
								i_pstStGlobalParam->fBaseLine_T2_OffsetCtl,//T2基线
								i_pstStGlobalParam->wBaseLineVer,//基线版本号(供二分握手)
								&i_pstStGlobalParam->rOffset_T1,//T1偏移
								&i_pstStGlobalParam->rOffset_T2,//T2偏移
								0.0002,
								0.0002,
								0.0002,
								0.0002,
								byMinRsData_T1,//T1粗采样最小值
								byMinRsData_T2,//T2粗采样最小值
								byMaxRsData_T1,//T1粗采样最大值
								byMaxRsData_T2,//T2粗采样最大值
								i_puiTime_xBaseDone_OffsetAutoCtl,//基线稳定多久计数
								i_pdwRemainTime_OffsetCtl//本次调整持续时间计数
								);
	}

}
