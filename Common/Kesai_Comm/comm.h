/*
 * comm.h
 *
 *  Created on: Jun 5, 2025
 *      Author: 24556
 */

#ifndef __COMM_H
#define __COMM_H
#include "base.h"
#include "gt_rn_struct.h"
//#include "gt_rn_struct_private.h"
#define MAX_PDU_CMD_BYTES_DN 60
#define MAX_PDU_CMD_BYTES_UP 60
#define MAILBOX_PKG_MAX_BYTES 480
#define SEMA_UPLOAD 0x87654321						//上行旗语/去主站
#define SEMA_DOWNLOAD 0x12345678					//下行旗语/主站来
#define SEMA_REQ_DISPATCH 0x51515151				//请求旗语/请求主站重新派发指定数据包
#define SEMA_PLS_REQ_DISPATCH 0xA781220A			//请求非主站重发请求指令/主站来
#define SEMA_VIP_COMMAND 0x19781220					//超级旗语/特殊用途
#define SEMA_STANDBY 0x00000000						//复位旗语
#define COLOR_ID_LIST_SIZE 16						//色序列表的大小，用于将pdu接收的值循环赋值给系参数中的对应数组


#pragma pack(1)
typedef struct
{
	int8_t byPkgId;		//数据包Id
	uint8_t abyPayload[57];		//可变区域-数据
	uint16_t wCHK;		//校验码
}StParam_PDU_Dn,*LP_StParam_PDU_Dn;

//整机参数
typedef struct
{
	uint8_t		byUnitId;		//机组号+系ID(最高位为系ID)
	float		rGirth_Sam;		//采样版周长
	uint16_t	uiNum_Sam;		//采样减速比分子
	uint16_t	uiDen_Sam;		//采样减速比分母
	uint8_t		byCurrUsrLevel;	//用户权限
	int16_t		iCompanyId;		//用户编号
	uint8_t		byLanguageId;		//语言选择
	uint8_t		byMinutes_ScrAutoSleep;	//屏幕休眠时间
	uint16_t	wUnit_input_I;		//色组IO输入1
	uint16_t	wUnit_input_II;		//色组IO输入2
	uint16_t	wUnit_input_III;	//色组IO输入3
	uint16_t	wVelocity;			//主机速度，单位0.1m/min
	uint16_t	wVel_Axis;			//轴速度，单位0.1m/min
//	uint16_t	wComplexBit;			//复合控制位描述
	uint16_t	wAxis_RollerDn;			//轴压辊状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Prn;		//色组版辊报警状态(bit0-1U,bit15-16U)
	uint32_t	dwAlarmCode;			//轴报警码
	uint16_t	wComplexFlag_AxisInching;	//所有轴的单运行状态
	uint16_t	wComplexFlag_Linkage;	//所有轴的联动状态
	uint32_t	wComplexFlag_Estop;		//所有轴的急停状态
	uint16_t	wHMI_SwitchSts;			//色组人机界面开关状态
	uint16_t	wSts_HorzManuPreReg;	//横向手动预套准状态
	int16_t		iPos_HorzManuPreReg;	//横向手动预套准位置
	//2025.7.26.90604|wei.n|+
	uint8_t 	bySts_Flag;				//2022.6.29.153725预留剩1-0：停机，1。印刷，2：空转，3：急停
	uint8_t 	bySts_Machine;			//2025.09.12.151638+ bit0:印刷状态
	//2025.11.14.155203||把误差状态发到从站，用于从站人机屏保实现9-1=8；
	uint8_t byErrSts_V;
	//用两个预留放低通滤波频率2025.11.15.132130|niu.j|8-2=6
		//Filter从站精采样数据低通滤波频率
	uint16_t uilowpasscutoff_hz;//				:UINT;

	//2026.07.24.145954同步
	uint8_t abyVoltage_PV[3];

	uint8_t	abyRsv_91[3];				//预留空间
}StPdu_Dn_91;

//套色参数
typedef struct
{
	int16_t		iCurveViewMaxRange;	//误差曲线量程上限
	uint8_t		bySignalGain;	//光电眼IO控制
	uint8_t		byMarkTypeId;	//标记形式
	uint8_t		byMarkArrangeModalId;	//标记排列形式
	uint8_t		byFakeThreshold_V;	//纵向飞点阀值@丝
	uint8_t		byFakeThreshold_H;	//横向飞点阀值@丝
	float		rAlarm_V;	//纵向报警值@mm
	float		rAlarm_H;	//横向报警值@mm
	uint8_t		byAve_v_extra_V;	//套色误差显示平均次数
	uint8_t		byAve_v_extra_H;	//套色误差显示平均次数
	//uint32_t	dwFlag_Sts;	//套色相关的开关状态
	int16_t		iGateWidthPhy;	//波门宽度
	uint8_t		byTriangleMark_SideC;	//梯形标记三角形纵向边长
	uint8_t		byTriangleMark_SideB;	//梯形标记三角形横向边长
	uint8_t		bySysSamplePrecision;	//系统采样精度
	uint8_t		byArcFineSampleType;	//套色采样方式
	int16_t		iSampleCfgParam_Ctl;	//采样控制参数里的ctl
	uint8_t		byColorIdCurrent;	//当前色序
	uint8_t		byColorIdFollow;	//跟踪色序
	uint8_t		abyColorIdList[16];	//色序列表
	uint8_t		xEnable_Arc;	//套印使能开关
	//2025.8.12.171021|wei.n|+
	uint16_t 	uiSource_Light_T1_Cur;//: UINT;(*当前光源亮度@原始值*1000*)
	uint16_t 	uiSource_Light_T2_Cur;//: UINT;(*当前光源亮度@原始值*1000*)

	//2026.03.18.150214 xi.hy
	uint16_t wDirAndMode_FiberMove;//光纤行走的方向和模式:低位方向,高位模式：0不运动 1连续运动 2定长运动 3回零运动
	uint16_t uiVel_FiberMove;//光纤行走的速度:mm/s *10
	uint16_t uiDistanceOut_FiberMove;//光纤行走的输出距离:mm *100
	uint16_t uiPulsePerCycle_FiberMove;//光纤行走的单圈脉冲:pluse
	uint8_t		abyRsv_92[1];	//套色参数预留
	//2026.03.18.150325 wDirAndMode_FiberMove->uiPulsePerCycle_FiberMove 9->1
}StPdu_Dn_92;

//工艺参数和附加参数
typedef struct
{
	uint32_t	dwControlComplexBits;	//开关状态
	uint16_t	wHz_UnitInkRoller_CurrWR;//递墨辊最终写入频率
	uint16_t	wHz_UnitScraper_CurrWR;	//刮刀写入频率
	uint16_t	wHz_UnitHotWind_CurrWR;	//热风写入频率
	uint16_t	wHz_UnitHotWind2_CurrWR;//热风2写入频率
	float		rPV_UnitTemCtl;	//当前温度
	uint16_t	wSTS_UnitTemCtl;//温控状态
	//2025.7.26.90338|wei.n|+
	uint16_t   wHotWind_Print;	//热风打开色组号//2022.6.29.154717

	uint8_t 	byDriverType_Hor;//: BYTE;(*横向的驱动类型(都是需要arm->主站方式获得编码器值)
											//	|0:默认同步电机\步进电机(不带反馈)-也就是不要编码器值
											//	|1:步进电机(带反馈)
											//	|2:汇川*)
	uint16_t 	wPulseCtlInf;				//(*脉冲控制的信息@速度模式就是速度值(0.1r/min),位置模式就是距离(丝-最大655mm)*)
	uint16_t 	wPulse_1r;					//1圈的脉冲数
	uint8_t 	byPulseCtl_DisPerPulse;		//: BYTE;(*单位脉冲的距离(最大2.5um)@0.01um/pulse|最大输入就是0.025mm/pulse*)
	uint8_t 	byPulseCtlBit;				//: BYTE;(*脉冲控制bit@bit0:反馈脉冲数清零
											//bit1:运动使能@再次使能才能启动下次运动
											//bit2:电机方向
											//bit3: 0：速度模式，1：位置模式(超过最大位置值|使用先速度后位置的方式)
											//*)
	//2026.2.2.192953+
	int16_t iTorque_PrnRoller;//版辊转矩*10
	int16_t iTorque_NetRoller;//网辊转矩*10
	int16_t iTorque_BottomRoller;//底辊转矩*10
	int16_t iTorque_PrnRoller_Pressure_M;//版辊压力操作侧转矩*10
	int16_t iTorque_PrnRoller_Pressure_G;//版辊压力传动侧转矩*10
	int16_t iTorque_NetRoller_Pressure_M;//网辊压力操作侧转矩*10
	int16_t iTorque_NetRoller_Pressure_G;//网辊压力传动侧转矩*10

	int16_t iVel_PrnRoller;//版辊速度
	int16_t iVel_BottomRoller;//底辊速度
	int16_t iVel_NetRoller;//底辊速度
	//2026.03.18.152221 xi.hy
	uint16_t uiDistancePerCycle_FiberMove;//光纤行走的单圈距离:mm *100
	uint8_t	abyRsv_93[8];	//工艺参数预留
	//2026.03.18.152237 uiDistancePerCycle_FiberMove->uiDistancePerCycle_FiberMove|10->8
	//2026.02.07.145550|iVel_PrnRoller->iVel_NetRoller|16->10
	//2026.2.2.193233|iTorque_PrnRoller->iTorque_NetRoller_Pressure_G|30->16
	//2026.2.2.202416 iVel_PrnRoller->iVel_BottomRoller|16-12
}StPdu_Dn_93;

//柔印参数
typedef struct
{
	float		rPos_M_Prn_HandWheelCtl;	//版辊压力操作侧位置-手轮显示
	float		rPos_G_Prn_HandWheelCtl;	//版辊压力传动侧位置-手轮显示
	float		rPos_M_Net_HandWheelCtl;	//网辊压力操作侧位置-手轮显示
	float		rPos_G_Net_HandWheelCtl;	//网辊压力传动侧位置-手轮显示
	float		rPos_PrnRoller_Pressure_M;	//版辊压力操作侧实时位置
	float		rPos_PrnRoller_Pressure_G;	//版辊压力传动侧实时位置
	float		rPos_NetRoller_Pressure_M;	//网辊压力操作侧实时位置
	float		rPos_NetRoller_Pressure_G;	//网辊压力传动侧实时位置
	uint8_t		byCtlId_HandWheel;	//手轮控制ID
	uint8_t		byCtlSts_HandWheel;	//手轮控制状态
	uint16_t	wAxis_Alarm_Net;	//色组网辊报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Bottom;	//色组底辊报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Prn_M;	//色组版辊压力操作侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Prn_G;	//色组版辊压力传动侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Net_M;	//色组网辊压力操作侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Net_G;	//色组网辊压力传动侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Other;	//整机其他轴报警状态

	uint8_t		abyRsv_93[9];	//柔印参数预留
}StPdu_Dn_94;

//预留
typedef struct
{
	BYTE byWidth_Mark_Max						;//(*单个色标最大宽度-0.1mm*)
	BYTE byWidth_Mark_Min						;//(*单个色标最小宽度-0.1mm*)
	BYTE byMaxGap						;//(*最大间隙，-0.1mm*)
	BYTE bySimilarityThreshold								;//(*相似度阈值40%-70%,*)
	BYTE bySpotWidth								;//(*光斑宽度*10*)
	//2022.9.23.105230增加一键对版相关
	BYTE byFlag_CommFromMaster;
//	INT iKcode_Mark_Interval					;//(*1色Kcode标与色标间隔- 粗采样点数*)
//	INT iTaps_Mark_Interval						;//(*2色Taps标与色标间隔- 粗采样点数*)
	BYTE byMeanOffset							; //(*均值偏移 越大越找不到小色标，太小会出现较多信号导致直接失败*)

	//2026.4.30.154521 同步
	uint8_t xRsMorphFilter;//美化标志
	uint8_t abyRsMorphFilter_Rsv[4];
	//(*2026.04.14.131400||wang.xy添加模版通讯删除iKcode_Mark_Interval和iTaps_Mark_Interval*)
	int16_t aiCurModeMidPoint[4];//当前色模版中心
	uint8_t abyCurModeRadius[4];//当前色模版半径
	int16_t aiPreModeMidPoint[4];//前一色模版中心
	uint8_t abyPreModeRadius[4];//前一色模版半径
	uint8_t byOuterCoff;//外滑窗系数 *10
	uint8_t byInnerCoff;//内滑窗系数 *10

	//Yang.zj 2026.12.24.135852 95号包ξ/融合半径单位改为0.001丝
	int16_t iWA_RefJitter_Grp;  // 本系参考跳动，单位 0.001 丝
	int16_t iWA_FuseRadius_Grp; // 本系融合半径，单位 0.001 丝
	uint8_t abyRsv_95[15];
	//全自动套印 删除iKcode_Mark_Interval和iTaps_Mark_Interval 添加aiCurModeMidPoint-> byOuterCoff  41+4-26=19
	//美化 xRsMorphFilter->abyRsMorphFilter_Rsv 46-5=41
	//全自动套印 57-11=46
	//2026.4.30.162544  xRsMorphFilter|46->41
}StPdu_Dn_95;
typedef struct
{
	uint8_t		byPkgId;	//数据包ID //2025.9.9.114135 处理警告 by liu.yt
	uint8_t		abyPayload[45];	//可变区域-数据
	uint16_t	wCHK;	//校验码
	uint8_t		byIDX_V;	//纵向误差索引
	uint8_t		byIDX_H;	//横向误差索引
	int16_t		iErr_V_Raw;	//主站当前跟踪方式的原始阈值误差
	int16_t		iErr_H_Raw;	//横向误差原始值-跟前色
	int16_t		iErr_V_Raw_1;	//bit16 关：另一路阈值误差；开：V3 补全误差
	int16_t		iErr_H_Raw_1;	//横向误差原始值-跟任意色
	uint16_t 	uiFSampleCounter;	//精采样计数
}StParam_PDU_Up,*LP_StParam_PDU_Up;

typedef struct
{
	uint32_t	dwSlaveVer;	//从站程序版本
	uint16_t	wHz_UnitInkRoller_CurrrRD;	//读取的递墨辊频率
	uint16_t	wSts_UnitInkRoller;	//读取的递墨辊状态
	uint16_t	wHz_UnitScraper_CurrRD;	//读取的刮刀频率
	uint16_t	wSTS_UnitScraper;	//读取的递墨辊状态
	uint16_t	wHz_UnitHotWind_CurrRD;	//读取的热风频率
	uint16_t	wSTS_UnitHotWind;	//读取的热风状态
	uint16_t	wHz_UnitHotWind2_CurrRD;	//读取的热风2频率
	uint16_t	wSTS_UnitHotWind_2;	//读取的热风2状态
	uint8_t		byCnt_Comm;	//ARM通讯计数
	//2025.7.26.920473|wei.n|+
	int16_t 	iEncValue_Hor;//:INT;(*横向编码器值*)
	uint8_t 	byStsBit2;//:BYTE;(*一些状态位|\.0 横向编码器值有效*)
	uint16_t 	wPulse_Rd;//:WORD;(*输出的脉冲数@单位Pulse,只针对新款16d|上位机做增量累加处理*)
	uint8_t 	byStsBit;//:BYTE;(*arm 返回的一些状态bit	 |.\0 脉冲输出中@只针对新款16d
										      // 		 |.\1 油墨槽脉冲控制到位标志
										      //		 |.\2 .\3 油墨槽脉冲控制输出状态|=0 不输出|=1 输出@逻辑|=2反馈正在运行|=3异常| *)

	int16_t iConfpackVH;//纵横向置信度|高8位=纵向(0~100)|低8位=横向(0~100)|拆解自置信度打包字g_stVisuCommData.dynaData_WO_Ex.wConfPack整字直传(主站自行拆字节: 纵=值>>8, 横=值&0xFF)|@2026.12.07.170000原iResult_VFollowpre_1stDerivate(用于杨昭杰计算的误差18-2=16)退役改名, int16_t类型与位置不动=字节布局不变
	//占用8个字节2025.11.12.213918|传基线峰值16-8=8
	uint16_t uiPeakValue_t1,uiPeakValue_t2;//t1 t2的峰值
	uint16_t uiBaseUse_t1,uiBaseUse_t2;//t1 t2的基线
	INT iCurLabelPos ;//(*本色三角标位置，点数*)
	INT iPreLabelPos ;//(*前色三角标位置，点数*)
	BYTE byFlag_CommFromSlave					;//(*bit0 xFlag_FindFirstSuccess;bit1 xFlag_FindPreSuccess
													//,bit 2 //从站本次寻找寻找成功**)
	BYTE byDetectedSignalCount ;//(*当前检测到色标个数*)
	BYTE byMarkStep;//当前全自动套印步骤
	BYTE byWidthRS;//粗采样计算色标宽度 0.1mm
	//uint8_t		abyRsv_05[8];	//参数预留
}StPdu_Up_05,*LP_StPdu_Up_05;
//2026.12.7.165636 增加6#命令的通讯@共45bytes|自F4&H5_using合并 2026.12.8
typedef struct
{
	//通讯网络时钟数据到主站@2026.12.7.165954+|20bytes
	uint32_t udiNetTime_GetFineSample;//获取到精采样时的网络时钟@单位是8ns
	uint32_t udiNetTime_CalcErr;//计算出误差时的网络时钟@单位是8ns
	uint32_t udiNetTime_Send2Main;//发送到主站时的网络时钟@单位是8ns
	uint8_t udiReserved[8];//多留8个字节
	//还需要加哪些就替换占位
	uint8_t		abyRsv_06[25];	//参数预留
}StPdu_Up_06,*LP_StPdu_Up_06;

typedef struct
{
	uint32_t 	dwSemaphore;		//通讯旗语
	uint32_t	dwPlateAdjustmentProf; 		//纵向版快速调整量/bit24~bit31为请求信号/低24bit用来表示要调整的量<单位:0.01mm>/
	int16_t		iRapidAdjProf_h;	//横向快速对版量描述
	int16_t		iGateSa;	//第一波门位置
	int16_t		iGateSaEx;	//第二波门位置
	float		rAdjust_V;	//纵向版修正量
	float		rAdjust_H;	//横向版修正量
	uint32_t	dwFlag_Ctl;	//套色控制标志
	uint32_t	dwFlag_Sts;	//套色状态标志
	uint16_t	wButtonFun_Lamp;	//界面按钮及指示灯
									/*
									 * bit0.联动指示
									 * bit1.
									 * bit2.单动按钮
									 * bit3.单运行中
									 * bit4.合压指示
									 * bit5.合压按钮
									 * bit6.离压按钮
									 * bit7.TurnoverFilmBtn
									 * bit8.LampTurnoverFilm
									 * bit9.停止按钮
									 * bit10.空转按钮
									 * bit11.印刷按钮
									 * bit12.预启动按钮
									 * bit13.预启动指示
									 * bit14.停止指示
									 * bit15.单运行指示
									 * */
	//2025.11.07.151158//xi.hy//界面按钮拆成两个word
	//uint32_t	dwSlaveBtn_HMI;	//界面按钮
	uint16_t wSwitchFun;	//界面开关
							/*
							 * bit0.单联动开关
							 * bit1.压辊手自动
							 * bit2.刮刀开关
							 * bit3.递墨辊正转
							 * bit4.递墨辊反转
							 * bit5.排风开关
							 * bit6.冷风开关
							 * bit7.热风开关2
							 * bit8.加热I档
							 * bit9.加热II档
							 * bit10.加热III档
							 * */
	uint16_t wRsv;
	float		rStep_Pressure_Prn_Net;	//版辊网辊按钮步进量
	float		rLong_Step_Roller_Pressure;	//色组压力控制长步进值
	float		rShort_Step_Roller_Pressure;	//色组压力控制短步进值
	uint16_t	wAirInletWindDoorValue;	//进风口风门开度值
	uint16_t	wAirExhaustWindDoorValue;	//排风口风门开度值
	uint16_t	wAirReturnWindDoorValue;	//回风口风门开度值
	uint32_t	dwCtlBits_UnitBaseCraft;	//界面工艺开关及状态
	uint16_t	wHz_UnitInkRoller_ManuallySet;	//递墨辊手动频率
	uint16_t	wCoeff_UnitInkRoller_Auto;	//递墨辊自动系数
	uint16_t	wHz_UnitScraper_ManuallySet;	//刮刀手动频率
	uint16_t	wCoeff_UnitScraper_Auto;	//刮刀自动系数
	uint16_t	wHz_UnitHotWind;	//热风频率
	uint16_t	wHz_UnitHotWind_2;	//热风2频率
	uint16_t	wSV_UnitTemCtl;	//加热设定温度
	uint16_t	wUnit_output_I;	//IO监控输出1
	uint16_t	wUnit_output_II;	//IO监控输出2

	uint8_t 	bySignalSelect;			//主显通道选择
	float		rOffset_T1;			  	//T1路光纤偏移
	float 		rSource_Light_T1;        //T1路光纤光源
	float		rBias_T1;			  	//T1路光纤电眼偏置
	float		rBrightness_Light_T1; 	//T1路光纤电眼亮度

	float		rOffset_T2;			  	//T2路光纤偏移
	float 		rSource_Light_T2;        //T2路光纤光源
	float		rBias_T2;			  	//T2路光纤电眼偏置
	float		rBrightness_Light_T2; 	//T2路光纤电眼亮度

	//2025.7.26.93521|wei.n|+
	//2022.7.3.114828加减速按钮
//	uint16_t 	wAccButton_Count;
//	uint16_t 	wDecButton_Count;
//	uint16_t 	wUpAdjButton_Count;	//MCGS调整上按钮计数
//	uint16_t 	wDnAdjButton_Count;	//MCGS调整下按钮计数
//	uint16_t 	wLeftAdjButton_Count;	//MCGS调整左按钮计数
//	uint16_t 	wRightAdjButton_Count;	//MCGS调整右按钮计数
//	uint16_t 	wAlarmButton_Count;	//MCGS报警按钮计数
	//2021.10.27.090939||新增奥特马兼容
	float 		rHz_AxisAirBlowning_ManuallySet;	//  (* Hz/@2020.11.6.142249 *)
	float 		rHz_AxisAirExhaust_ManuallySet;	//  (* Hz/@2020.11.6.142249 *)

	//2026.2.2.195604+
	uint16_t	wSlaveBtn_HMI;//.0 版辊操作侧靠近
								//.1 版辊操作侧远离
								//.2 版辊平行靠近
								//.3 版辊平行远离
								//.4 版辊传动侧靠近
								//.5 版辊传动侧远离
								//.6 网辊操作侧靠近
								//.7 网辊操作侧远离
								//.8 网辊平行靠近
								//.9 网辊平行远离
								//.10 网辊传动侧靠近
								//.11 网辊传动侧远离
								//.12 版辊标定
								//.13 网辊标定
								//.14 张带棍标定
								//.15 版辊合压

	uint16_t	wSlaveBtn_HMI2; //.0 版辊离压
								//.1 网辊合压
								//.2 网辊离压
								//.3 版辊换版
								//.4 网辊换版
								//.5 自动换版
								//.6 换版完成

	uint16_t 	wButtonAndSwitch_ChaoXu;//.0 匀墨
										//.1 网辊锁轴
										//.2 充气
										//.3 墨盘升
										//.4 照明
										//.5
										//.6
										//.7
										//.8
										//.9 版辊单动
										//.10 底辊单动
										//.11 合压
										//.12 离压
										//.13 横向左移
										//.14 横向右移

	uint16_t uiReserve;
	int16_t iStep_HorMove_Use;//横向步进量*100
	//2026.03.18.150628 xi.hy
	uint16_t wState_FiberMove;//光纤行走状态
								//.0 行走电机运动中
								//.1 基准色位置确认完成
								//.2 手动左移
								//.3 手动右移
								//.4 定长运动启动使能
								//.5
								//.6
								//.7
								//.8 基准位置同步完成
								//.9 基准位置同步中
								//.10
								//.11
								//.12
								//.13
								//.14
								//.15
	uint16_t wAlarm_FiberMove;//光纤行走报警
	int16_t iFiberMoveDistanceIn;//光纤行走距离输入 *10
	int16_t iPosCur_FiberMove;//光纤行走当前位置 *10
	int16_t iWidth_FindMarkCenter;//光纤行走计算出来的宽度 *100

	//2026.05.08.102228
	int16_t iStsSlave_FiberMove;//光纤行走从站状态机

	//2026.05.28.183021
	int16_t iFiberMoveBasePosFromSlave;//基准位置@来自从站

	//2026.07.24.145858同步
	uint8_t abyVoltage_SV[3];


}StParam_Mailbox,*LP_StParam_Mailbox;


//2024.02.01.105838 同步@liu.yt
// information of master-station program crash.
// 2024.1.18.093536/han.dp/+
typedef struct {
	uint32_t dwrunPostion;//wr函数最小单位是dword
	uint16_t wYear;
	uint16_t wMonth;
	uint16_t wDay;
	uint16_t wHour;
	uint16_t wMinute;
	uint16_t wSecond;
	uint32_t dwCpuInf;// double//2024.1.19.112621/变成dword
	uint32_t dwMemoryLoad;
	uint32_t dwTotalPhys;
	uint32_t dwAvailPhys;
	uint32_t dwTryLockNums;
	int32_t dwFileError;
	int32_t dwFileHandle;
	uint16_t wMemOperation;// BOOL
}
EXCEPTION_OF_CRASH, *LP_EXCEPTION_OF_CRASH;

typedef struct{
	BYTE o_xEno										;
	INT o_iErNo										;
	DWORD o_dwSampleConfigTimes						;
	BYTE o_xRecSampleData							;//(*2019.4.2.193659|采样保存标志|请绑定g_xRecSampleData|*)
}StSyncWithServerOut;
#pragma pack()

/*2025.09.06.151339//xi.hy//数码管控制*/
void KS_DigitalTubesCtl(
		uint16_t i_uinumDisplay,	 //需要显示的值
		uint8_t i_xpointDisplay,	 //是否需要显示右下角的点
		uint8_t i_byClose_DigitalTubes//关闭数码管显示
		);
//2025.09.06.151345//xi.hy//数码管显示站号处理
void KS_ShowId_DigitalTubes(uint16_t i_uiStationId,//站号
						   volatile uint16_t* i_puiTime_DigitalTubes,//数码管显示的中断时间计数
						   uint8_t i_xpointDisplay,//是否需要显示右下角的点
						   uint8_t i_xChipIdErrorFlick);/*@AI liu.yt.AI/2026.10.16.101500/=1时按500ms亮/500ms灭闪烁 */

uint16_t KS_CRC(uint8_t* i_pbyBuf,uint32_t i_dwLen,uint32_t* i_pdwSumResult);

int16_t KS_InitSample(int16_t i_iStationId);//激活本地采样

int16_t KS_CfgAxisSampleParam_New(
		StGlobalParam* i_pstStGlobalParam,
		int* pdiFineSampleStart,
		int* i_pdiArgumentToArc);

int16_t KS_InitSample(int16_t i_iStationId);//激活本地采样

uint16_t Get_SampleParamUpda(int16_t axis, int16_t *cfg_data);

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
	uint32_t* i_pdwFlags_Comm_Done
);

uint16_t KS_GetNumOfDwordUsed(uint32_t i_dwBytesNum);
uint8_t KS_IsValidUnitNR(int16_t i_iUnitNR);

void KS_CfgAxisSampleParam(StSampleParam i_stStSampleParam);

//2025.7.29.141405|wei.n|+
void KS_CfgAxisSampleParam_Input(
									StGlobalParam* i_pstStGlobalParam,
									StSampleParam* i_pstStSampleParam,
									int32_t* i_pdiFineSampleStart,
									int32_t* i_pdiArgumentToArc,
									uint8_t* i_pxFlag_ResetCfg);


//2025.7.29.150648|wei.n|+
void KS_FB_FE_COMM_MASTER_INT( 	StGlobalParam* i_pstStGlobalParam,
								StParam_Mailbox* i_pstStParam_Mailbox_Input,
								StPdu_Up_05* i_pstStPdu_Up_05,
								unsigned char* i_pbyNum_Pdu_Up);

//2026.12.7.170738 调整接口函数@兼容多种pdu up数据|自F4&H5_using合并 2026.12.8
void KS_FB_FE_COMM_MASTER_INT_V2(	StGlobalParam* i_pstStGlobalParam,
								StParam_Mailbox* i_pstStParam_Mailbox_Input,
								uint8_t i_pauiPduUpPayload[],//pdu上行动态数据
								unsigned char* i_pbyNum_Pdu_Up);


void KS_FB_FE_COMM_MASTER_OUT(
						StGlobalParam* i_pstStGlobalParam,
						StParam_Mailbox* i_pstStParam_Mailbox_Output,
						unsigned char i_xFlag_Master_Change,
						unsigned char i_byNum_Pdu,
						StPdu_Dn_91 i_stStPdu_Dn_91,
						StPdu_Dn_92 i_stStPdu_Dn_92,
						StPdu_Dn_93 i_stStPdu_Dn_93,
						StPdu_Dn_94 i_stStPdu_Dn_94,
						StPdu_Dn_95 i_stStPdu_Dn_95);


#endif
