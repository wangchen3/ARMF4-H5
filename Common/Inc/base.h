/*
 * bash.h
 *
 *  Created on: Jun 2, 2025
 *      Author: 24556
 */

#ifndef __BASE_H
#define __BASE_H
#include "sys.h"
//#include "arm_math.h"
//
//#ifndef MAX_STATION_NUM
//#define MAX_STATION_NUM 32
//#endif
#define gc_iMailboxBlockLen	128													//: INT := 128;(*Mailbox通讯单帧数据字节量大小|*)

#define gc_dwSemaphoreDownLink 0x12345678								//: DWORD := 16#12345678;(*下行旗语-数据来自主站|*)
#define gc_dwSemaphoreUpLink 0x87654321									//: DWORD := 16#87654321;(*上行旗语-数据来自副主或色组|*)
#define gc_dwSemaphoreRequestDispatch 0x51515151					//: DWORD := 16#51515151;(*请求旗语-请求主站重新派发指定数据包|*)
#define gc_dwSemaphoreDownloadCopy 0x13572468						//: DWORD := 16#13572468;(*状态旗语-下载副本数据中|*)
#define gc_dwSemaphoreDownloadCopiesDone 0xA1A2A3A4			//: DWORD := 16#A1A2A3A4;(*状态旗语-副本数据下载完成|*)
#define gc_dwSemaphorePlsDeputyRequestAgain 0xA781220A			//: DWORD := 16#A781220A;(*反向请求旗语-通知副主站重新提交下载数据请求|*)
#define gc_dwSemaphoreSpecialRequest 0x19781220						//: DWORD := 16#19781220;(*特定旗语-附加请求使用|*)
#define gc_iValueReferToLost -32768												//: INT := -32768;(*误差标识-丢失|*)
#define gc_iValueReferToFakePoint -32767										//: INT := -32767;(*误差标识-飞点|*)
#define gc_iValueReferToSkipTheHeader -32766								//: INT := -32766;(*误差标识-让料头|*)
#define SMG_ADR 0x792											//数码管控制地址
#define SWITCH_FS_ADR 0x5040									//切换精采样通道的地址

//2025.11.05.133247 Tim2&Tim3更新
//宏定义的是次数，每次是5ms
#define gc_485_TimeoutNum 20														//超时计次 200ms
#define gc_Count_CommNum 2														//主从通讯执行周期 20ms
#define gc_Count_CalcBaseNum 50												//计算基线周期计次 500ms
#define gc_Count_FeedDogNum 50													//喂狗周期计次 500ms

//当前通道选择宏定义
#define CURR_VISU_R 0
#define CURR_VISU_G 1
#define CURR_VISU_B 2
#define T1 1
#define T2 2
//CHANNEL_RGB 通道选择信息@包含T1 T2
//ID =1获取T1当前通道 =2获取T2当前通道@a通道在高4bit|b通道在低4bit@我们定义T1是a通道(高4bit),T2是b通道(低4bit)
#define GET_CUR_CHANNEL_RGB(CHANNEL_RGB,ID) (ID==2 ? (CHANNEL_RGB & 0x0F) : ((CHANNEL_RGB & 0xF0) >> 4))
/* 主站 dwFlag_Ctl 的 bit13/14 分别是 T1/T2 小信号，返回 bit0=T1、bit1=T2。 */
#define KS_SMALL_SIGNAL_MASK(flags) ((uint8_t)(((uint32_t)(flags) >> 13) & 3u))
//Yang.zj 2026.12.21.154911 新款月光宝盒PRO极性处理(1=新款月光宝盒PRO 0=旧款)
#ifndef KS_NEW_MOONBOX_PRO
#define KS_NEW_MOONBOX_PRO	1
#endif

//Yang.zj 2026.12.24.135852 全自动套印总开关(markDetection.h已不再定义,缺它时app.c调用点被编掉)
#define USE_MARK_DETECTION  1
#define KS_MOONBOX_PRO_MIRROR_R(p, eye) \
	((p)->xFlag_SlaveUseCmm_Pro && GET_CUR_CHANNEL_RGB((p)->bySignalSelect, eye) == CURR_VISU_R)
//Yang.zj 2026.12.23.145949 R偏移镜像起点改为3.4V(R偏移数字与其他色一致)
#define KS_MOONBOX_PRO_MIRROR_MV	3400
#define KS_MOONBOX_PRO_MIRROR_CODE	((uint16_t)((uint32_t)KS_MOONBOX_PRO_MIRROR_MV * 65535u / 5000u))
#define DEBUG_TEMP
//2026.12.7.143044 同步|自F4&H5_using合并 2026.12.8
#define GET_NET_TIME  TRUE //获取网络时钟宏@2026.12.5.151735+

//2026.1.16.134132增加公司名称的一些变量
#define CUSTOMERNAME_QINHUA 2065
//2026.12.7.141447 同步|自F4&H5_using合并 2026.12.8
//2026.12.2.134418+ 十进制数转换为16进制
#define DEC2BCD8(VALUE)  		(((VALUE / 10) << 4) | (VALUE % 10))
#define DEC2BCD16(VALUE)  		((VALUE / 1000) << 12) | \
								(((VALUE / 100) % 10) << 8) | \
								(((VALUE / 10) % 10) << 4) | \
								(VALUE % 10);
//重要~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//双波门
//还存在波门叠在一起的情况下，精采样起始地址获取有问题，误差计算也是有问题的！并不严重，后期更新。
//重要~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~


//重要~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//版本号命名规则：如3226101617
/////前两位高bit A代表产品线：3代表火眼全套系统的Arm
/////前两位低bit B代表软件架构：2代表F4/H5兼容架构，1代表F4架构
/////26101617代表修改日期-26年10月16日17点
//重要~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/*@AI liu.yt.AI/2026.10.13.172500/参考moonboxpro同步版本号命名规则：火眼产品位保持3，架构位改为F4/H5兼容架构2。 */
/*@AI liu.yt.AI/2026.10.16.175712/升级芯片不匹配时数码管站号500ms亮/500ms灭持续闪烁。 */

//Yang.zj 2026.12.23.120139 光纤行走报警字回填F4/H5共用,通道位置测试预留起始通道更正
//Yang.zj 2026.12.22.174126 色标宽度取数适配双波门纵顺(通道0137/0155/0156)
//ProSampleV2对齐老架构:误差双路上传+宽度上报+横向补偿守卫@2026.12.22
//1.KS_FB_UpdateAxisParam: aiVerror_Gate/aiHerror_Gate槽位语义固定([0]=前一色,[1]=跟一色)且双槽每拍刷新:
//  当前模式槽取本链主出(iErrValueRaw),另一模式槽取对侧链交叉出(iErrValueRaw__);
//  V/H跟踪模式一致时(现网无此工况)另一路按丢失处理,防止把单链重复值当另一路发出
//2.KS_FB_DealPduResult: iErr_V_Raw/iErr_H_Raw=当前模式那路, iErr_V_Raw_1/iErr_H_Raw_1=另一路(if/else镜像,
//  对齐2026.09.15 xi.hy的老架构改动);丢失时只写Raw(另一路保留上一拍值),横向开关关闭时只清Raw——均对齐老架构
//3.KS_FB_GetMarkWidthMm: 恒取50%档原始阈值切割宽度(老架构alrWidthOfThresholdLevel[index_T][0]行为),
//  该档前后沿没找全时如实报0不降档,不再用uScopeLevelId取误差实际用的档(1基索引错位bug一并消除);
//  KS_FB_DealWaveWidth: OMK时改读Follow_V(OMK路径Cur_V的afWidth未被解析恒0)
//  口径注释:老架构报第一个波门(第一色)宽度,V2报当前色Cur_V宽度(通道路由:顺/单标T1、逆序T2),两架构此值不可直接对比
//4.KSCalcErrByDataInf: 梯形补偿系数守卫由"markVLen||markHLen!=0"(或)改为老架构calcerr.c:588三条件
//  (非LINE且markHLen、markVLen均非0)——修复markVLen==0时除零产生inf污染横向误差、markHLen==0时系数0错误钳0
//2026.12.23 xifix现场修复合入
//光纤行走改动:回零完成后按停止不再自动返回/回零超时不再报基准位置和返回/回零中途被取消后不再误触发返回/F4定长距离回显改成四舍五入
//Yang.zj 2026.12.23.151009 新款PRO的R偏移镜像起点由5V改为3.4V(R偏移数字与其他色一致)
//Yang.zj 2026.12.24.135852 屏蔽新自调,新月光宝盒PRO开启,F4裁掉波形补全,95号包ξ/r改0.001丝
#define DWVERSION 3226122319
//#define DWVERSION 3226122315
//#define DWVERSION 3226122312
//#define DWVERSION 3226122217
//#define DWVERSION 3226122210
//#define DWVERSION 3226122118
// 添加适配最新月光宝盒PRO的极性处理
// 最新波形补全ARM
//#define DWVERSION 3226121719
//#define DWVERSION 3226120819
//udiNetTime_Send2Main在发送06号命令时强制更新
//#define DWVERSION 3226120814
//2026.12.8合并版: F4&H5_using 9项功能(PT100/网络时钟/PDU V2+06命令/版本上报固高/DWT/F4位置修复/UR42站号4与9600)合入置信度+放大倍数版
//F4将人机发来的当前位置再发下去，防止F4和H5互刷
//将H5通讯光纤行走改为站号4 波特率9600
//增加06号命令
//支持arm版本通过ringnetversion功能提供给固高
//支持网络时钟的fpga获取@需要固件支持
//增加了pt100的arm adc获取(PC2),并写入到FPGA固定地址@H5
//pdu up 扩展支持多个命令@目前是5# 6#|KS_FB_FE_COMM_MASTER_INT_V2
//##define DWVERSION 3226120711
//数码管按需写FPGA: 单位数站号静止显示(仅首拍与小数点变化时写), 不匹配才闪烁
//##define DWVERSION 3226120409
//优化偏移自调上下限的比较@从=改为>=
//#define DWVERSION 3226111911
//断链/报警时主站运动指令不再装死, 快败返回777(不写参数防链路恢复幽灵执行)
//诊断组/命令读回/wState合并全部迁业务模块, modbus485光纤段只剩拉入和抄送
//UR42状态/命令字与位置显示计算迁业务模块(modbus485只抄送)
//位置四舍五入改用KS_ROUND_S现成宏
//报警/位置/状态机字改在业务模块填充(modbus485只搬运)
//报警/状态/位置显示改抄本地字段(去双源)
//基准确认后定位按钮不清除的修复(ARM改按钮字当拍推人机)
//增加上电初始化本地结构体函数
//光纤行走移动到H5Arm中: 串口3直驱UR42(定长/点动/回零自动返回/闭环位置/诊断0138~0149, 位置上限手扳400/定长390mm/s);
//Arm和人机光纤行走都实现兼容F4和H5;
//rAdjust四舍五入修复+快速对版分辨率根据月光宝盒(800)和Pro(600)区分
//#define DWVERSION 3226110210
//同步Yang.zj增加色标宽度
//#define DWVERSION 3226102814
//处理月光宝盒粗采样&精采样 T1/T2位置反
//#define DWVERSION 3226101617
//火眼F4/H5兼容架构与在线升级加固后的版本基线
//#define DWVERSION 3226101317
//火眼F4/H5兼容架构与在线升级加固后的版本基线
//#define DWVERSION 3126091508
//增加纵向、横向误差的上传@约定iErr_V_Raw是当前使用的，iErr_V_Raw_1是另一个
//#define DWVERSION 3126081717
//全自动套印修改(滑窗float/簇评分平均分优先/初筛阈值固定0.3)
//全自动套印修改——簇级三角标门控(见vGateClusterByTriangle):
//#define DWVERSION 3126081020
//更新偏移自调二分法的bug
//#define DWVERSION 3126080709
//增加StParam_PDU_Up中精采样计数的赋值
//#define DWVERSION 3126080515
//修复全自动套印数组索引bug，当前色混色混用前一色id，bug
//修复偏移自调T2路kd值bug
//#define DWVERSION 3126072415
//同步最新主站mailbox和下行91新增内容
//#define DWVERSION 3126072110
//根据设备类型处理粗采样波形反转@月光宝盒pro不反转/月光宝盒反转
//#define DWVERSION 3126072011
//使用月光宝盒时，精采样切换地址默认写0，之前默认写1，会输出测试数据
//#define DWVERSION 3126062210
//修复主从双向通讯循环上限少一个字节问题
//删除主从通讯中几个按钮计数的通讯
//同步modbus485文件新修改@优化空间占用
//#define DWVERSION 3126060318
//修改全自动套印粗采样计算宽度的传入的波形位置，由原始的评估位置，转为波形的峰值位置
//#define DWVERSION 3126053016
//添加低通滤波分支
//#define DWVERSION 3126053010
//精调宽度取值逻辑优化
//#define DWVERSION 3126052920
//偏移自调T1和T2目标值根据极性区分
//#define DWVERSION 3126052819
//增加从站基准位置的通讯
//#define DWVERSION 3126052711
//根据设备类型处理双极性、小信号、正反极性
//#define DWVERSION 3126052615
//支持设备类型
//#define DWVERSION 3126052608
//完善新架构逻辑，正负极性逻辑完善
//#define DWVERSION 3126052021
//新老架构并行，main.c中宏定义USE_PROSAMPLE_V2=1为新架构，0还原为老架构
//#define DWVERSION 3126051910
//同步二分法偏移自调
//#define DWVERSION 3126051822
//修改全自动套印代码
//#define DWVERSION 3126051113
//增加第二波门内T1和T2极性的485双向通讯
//#define DWVERSION 3126050914
//添加全自动套印相关通讯参数，修改全自动套印
//#define DWVERSION 3126050810
//同步了人机运动状态机的通讯
//#define DWVERSION 3126042214
//增加了基线美化处理
//#define DWVERSION 3126041010
//上电默认接收使能，解决上电乱发数据的问题
//修复人机急停不显示对应屏保
//增加设备类型主从通讯
//修复全自动套印一个变量定义未使用的warning
//#define DWVERSION 3126040918
//更新双波门 第二波门的正反极性处理遗漏
//#define DWVERSION 3126040815
//欧诺展会机全自动套印专用
//#define DWVERSION 3126033018
// 合并找中代码和粗采样计算宽度代码
//#define DWVERSION 3126032700
// 最新版本更正全自动套印簇半径类型

//#define DWVERSION 3126031816
//开始测试全自动套印
//#define DWVERSION 3126021009
//wSlaveBtn_HMI变量扩充为dwSlaveBtn_HMI
//增加横向步进量通讯
//#define DWVERSION 3126020715
//增加底辊速度、压力电机运行步进量通讯
//#define DWVERSION 3126020511
//Pro的正反极性处理
//#define DWVERSION 3126020220
//偏移自调输出限值上限改到20
//设备类型先默认写成柔印
//主从通讯补充超旭需要部分
//#define DWVERSION 3126012721
//485中增加超旭通讯转矩值和按钮及开关
//增加一个快速只写区,第二十七个区
//#define DWVERSION 3126012419
//合并现有的偏移自调部分
//修复一些警告
//#define DWVERSION 3126011613
//2026.1.16.134949|增加秦华部分代码|月光宝盒/PRO控制标准由主站下发
//2025.11.17.155323更新采样发现的bug
//2025.11.15.155052增加精采样数据低通滤波处理
//处理±10V电眼数据循环上限改为总采样点数2025.11.15.091302||niu.j
//#define DWVERSION 3125111418
//处理跟一色问题和色组误差状态下发2025.11.14.182526
//#define DWVERSION 3125111314
//2025.11.13.141444增加基线峰值上传
//2025.11.12.170945||采样配置使能不能清零
//2025.11.12.131536|版本号下发跌倒高低字节|93#第一个变量赋值错误修复
/*
 * 将Mailbox和系参数中的dwSlaveBtn_HMI改为wSwitchFun@检索2025.11.07
 * */
//#define DWVERSION 3125110513
/*
 *解决Tim2和Tim3的时间问题，Tim3现在是10ms Tim2是1ms@检索Tim2&Tim3更新
 * */
//#define DWVERSION 3125110510
/*
 * 光纤参数地址恢复回去
 * */
//#define DWVERSION 3125110314
/*
 * 粗采样函数更新(status.bit.round_rd_cnt = status.bit.round_rd_cnt*3/2;)
 * */
//#define DWVERSION 3125110115
/*
 * 调整光纤参数地址@月光宝盒固件必须是251101之后才支持
 * */
//#define DWVERSION 3125102910
/*
 * StSample.c更新,直接替换为最新的@解决粗采样有问题
 * rPV_UnitTemCtl 增益处理*10
 * */
//#define DWVERSION 3125102210
//屏蔽了StSample.c中部分代码，解决粗采样有问题
//#define DWVERSION 3125092810
//版本号开始以31开头
//主站参数同步完成后再配置采样
//#define DWVERSION 1125092309
//485通讯中纵、横向报警值增加类型转换和精度保留
//#define DWVERSION 1125092014
//小信号处理根据设备类型区分
//Arm发送给人机的光纤参数做四舍五入处理
//#define DWVERSION 1125091218
//纵向对版和横向对版局部变量初始化
//#define DWVERSION 1125091215
//增加91号命令的bySts_Machine通讯
//#define DWVERSION 1125090911
//精采样点数计算在配置采样函数中实现计算,不再通过通讯获取 by liu.yt
//core_cm4.h 头文件中增加#define __FPU_PRESENT 1U
////#define DWVERSION 1125090608
///*
// * 485通讯中增加横向预套准运行剩余值
// * */
////#define DWVERSION 1125090212
// /*
//  * 增加处理粗采样标志无效时再次进入粗采样计数
//  * */
////#define DWVERSION 1125090122
///*
// * 修复波形刷新机制
// * */
////#define DWVERSION 1125090117
///*
// * 更新数码管显示函数，闪烁显示站号
// * */
////#define DWVERSION 1125082822
///*
// * 更新了数码管显示函数
// * */
////#define DWVERSION 1125082817
///*
// * 修改了横向功能的使能获取
// * */
////#define DWVERSION 1125082514
///*
// * 完善了快速对版和横向运行功能,还未测试
// * */
////#define DWVERSION 1125082310
///*
// * 修改上报给主站的为原始误差，发送给人机的为叠加调整量之后的
// */
////#define DWVERSION 1125082213
///*
// * 1.开始严格更新版本号
// * */
////#define DWVERSION 1125081516
///*
// * 2025.8.15.163234完善主从通讯内容|niu.j
// **/
///*
// * 1.修改了光纤控制参数函数，为了方便后期动态调整光纤参数
// * */
////#define DWVERSION 1125071714
///*
// * 1.处理横向放大后的波门显示宽度
// * 2.精采样通道切换函数封装
// * /
////#define DWVERSION 1125071409
////1.增加数码管控制函数
////2.485赋值函数定义移动到了modbus485_master
////#define DWVERSION 1125070419
///*
// * 1.增加横向放大
// * 2.增加展会波形优化
// * */
////#define DWVERSION 1125070208
///*
// * 1.目前初步正式版
// * */
////#define DWVERSION 1125062309
///*2025.06.23.093856//xi.hy
// * 1.增加六通道修改的接口，但由于主从和485通讯都未测通，暂未在这版程序上验证
// * */
////#define DWVERSION 1125062017
///*2025.06.20.174439//xi.hy
// * 1.粗采样界面六通道曲线显示处理有一些问题，已修复
// * 2.粗采样算基线，在选择二次校准的情况下，原本的程序有点问题，已修改
// * */
////#define DWVERSION 1125061921
///*2025.06.19.210430//xi.hy
// * 1.增加采样配置部分
// * 2.增加主从内缺少的输入参数及主从的调用
// * */
////#define DWVERSION 1125061821
///*2025.06.18.213433//xi.hy
// * 1.增加粗采样六个通道的基线处理，界面显示处理
// * 2.精采样根据当前选择通道切换不同数据
// * */
////#define DWVERSION 1125061720
///*2025.06.17.205713//xi.hy
// * 1.精采样函数修改
// * 2.工程环境重新配置，测试可运行
// * */
////#define DWVERSION 1125061419
///*2025.06.14.185209//xi.hy
// * 1.更新工程ioc配置
// * 2.移植calcerr.c/calcerr.h/KS_FB_ProSample(还有点问题，不确定能不能删)
// */
////#define DWVERSION 1125061320
///*2025.06.13.205055//xi.hy
//1.粗采样封装KS_FB_RoundSample,移植calcbase部分
//2.移植KS_CfgAxisSampleParam采样相关函数
//3.合并牛工修改的base.h\comm.c\comm.h
//*/

#define CALCERR_TIME PFout(0)//bit0计算误差时间计算
#define TIME_ADJUST PFout(1)//1ms定时器时间检查
#define ABS(x) ((x)>=0?(x):-(x))
#define ABS_SUB(a,b) (((a)>(b)) ? ((a)-(b)) : ((b)-(a)))// 2022.5.23.103856/+

//VALUE_POSTIVE(正值) 四舍五入
#define KS_ROUND(VALUE_POSTIVE) 	((VALUE_POSTIVE - (uint32_t)VALUE_POSTIVE)>=0.5 ? \
								(uint32_t)VALUE_POSTIVE + 1 : (uint32_t)VALUE_POSTIVE)

// @AI 2026.11.18.100800//xi.hy.AI//自标准ARM(3226110516)合入: 带符号四舍五入宏——KS_ROUND仅支持正数,
// 负数裸cast向零截断丢1计数(失败值±53/±59等数百个, 通用纪律5同源)
#define KS_ROUND_S(VALUE)	((VALUE) >= 0 ? (int32_t)((VALUE) + 0.5f) : (int32_t)((VALUE) - 0.5f))

#ifndef FALSE
#define FALSE (0)
#endif
#ifndef TRUE
#define TRUE (1)
#endif

typedef unsigned long DWORD;
typedef unsigned short WORD;
typedef short INT;
typedef float REAL;
typedef unsigned char BYTE;
typedef signed char SINT;
typedef signed int DINT;
typedef char STRING;
//2025.7.25.160156|wei.n|+
typedef float LREAL;

//---------------------------------
// 2025.7.25.142530|wei.n|+
//数据类型声明
typedef enum {
	STEPDRIVE_IDLE,
	STEPDRIVE_RUN,
	STEPDRIVE_CLR,
	STEPDRIVE_WAITING,
	STEPDRIVE_MODULE_VALID,
	STEPDRIVE_PULSEOUT,
	STEPDRIVE_ALARM
}TypeEnumStepDriveStat;

typedef enum {
	MSG_NONE=0,//(*无意义*)
	MSG_ZEROINVALID=1,//(*零点非法*)
	MSG_BASEINFINVALID,//(*基准信息未确认*)
	MSG_MOVEDIS_OUTLIMTIT,//(*运动距离超限*)
	MSG_UPLIMIT,//(*上限位*)
	MSG_DNLIMIT,//(*下限位*)
	MSG_MOVEFAILED,//(*运动失败=6*)

	MSG_UPING=200,//(*向上运动中*)
	MSG_DNING//(*向下运动中*)
}TypeEnumInkGrooveMsg;

//和主站相比较，做了删减，只把从站使用的封装起来了
typedef struct{
	BYTE byMovingSts					;//:BYTE;(*运动状态|=0 不运动|=1 上升|=2 下降*)
	BYTE xCtlMode						;//:BOOL;(*控制模式|=false速度模式|=true 位置模式*)
	BYTE xMoveDir						;//:BOOL;(*运动的方向*)
	REAL rVel							;//:REAL;(*速度值@r/min*)
	REAL rMoveDis						;//:REAL;(*需要运动的距离@mm(带方向)*)
	DINT diMoveDis_Pulse				;//:DINT;(*需要运动的距离(正值)@pulse*)
	WORD wLastPulse_Act_Rd				;//:WORD;(*实际读取的脉冲数记录@上一拍*)
	BYTE xZeroValid						;//:BOOL;(*零位有效*)
	DINT diPulse_Moved					;//:DINT;(*已经移动的脉冲|在原点处会更新为0*)
	REAL rPos_Cur						;//:REAL;(*当前位置@mm|经过下限位零点后才有值*)

	TypeEnumInkGrooveMsg iMsg			;//(*信息 |=1 零点丢失
												//|=2 未确认基准
												//|=3 距离超限
												//|=4 上限位
												//|=5 下限位
												//|=6 速度模式下,运动异常*)
	DINT diThisMovedPulse				;//:DINT;(*本次运动的距离@脉冲*)
	REAL rThisMovedDis					;//:REAL;(*本次运动的距离@mm*)
	WORD wLastPulse_Act_Rd_1			;//:WORD;(*实际读取的脉冲数记录@上一拍|用于计算本次运动的而距离值*)
	BYTE abyReseved[11]					;//:ARRAY [1..11] OF BYTE;

}StInkGrooveCtl,*Lp_StInkGrooveCtl;
//--------------------------------------------------------------------------------------------------

#pragma pack(1)
//全局数据结构
/* 2026.12.22 密度法挪动量借用邮箱字 iWidth_FindMarkCenter(主站 rWidth_FindMarkCenter, 原来放标宽 mm×100 恒≥0):
 * 放的是 点数-本偏置, 恒为负 (挪动量 ±2000 点 -> -12000~-8000), 主站读到负数就知道是挪动量, 加回本偏置就是点数 */
#define DENSITY_MAILBOX_BIAS 10000

typedef struct{
	//设备参数
	uint8_t xFlag_SlaveUseCmm_Pro;//从站使用月光宝盒PRO，TRUE:月光宝盒PRO；FALSE:月光宝盒
	uint8_t	byStationId;	//站号
	uint8_t	byAxisId;	//色组号
	uint8_t	byGrpId;	//系号
	uint8_t	byLanguageId;	//语言设定
	int16_t	iCompanyId;	//用户编号
	uint8_t	byCnt_Comm;	//程序计数-发送到主站
	uint8_t	byCnt_485;	//485通讯计数-发送到人机
	uint8_t byCurrUsrLevel;//用户权限
	int16_t iCurveViewMaxRange;//误差曲线量程上限
	uint32_t	dwControlBits;	//整机相关控制位
	uint16_t	wSts_HorzManuPreReg;	//横向预套准状态
	int16_t		iPos_HorzManuPreReg;	//横向预套准位置反馈
	uint16_t	wButtonFun;	//界面按钮及指示灯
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
							 */
	uint16_t	wUnit_Input_I;	//色组IO监控-IO输入1
	uint16_t	wUnit_Input_II;	//色组IO监控-IO输入2
	uint16_t	wUnit_Input_III;	//色组IO监控-IO输入3
	uint16_t	wUnit_Output_I;	//色组IO监控-IO输出1
	uint16_t	wUnit_Output_II;	//色组IO监控-IO输出2
	uint8_t	xFlag_Print;	//印刷标志
	float	rVelocity;	//当前轴速度
	float	rVel_Grp;	//当前系速度
	uint16_t	wSts_Unit;	//当前色组状态（联动、急停、报警、停机、等）
	uint32_t	dwAlarmDetail_Prn;	//系统报警细节-版辊
	uint32_t	dwAlarmDetail_Bottom;	//系统报警细节-底辊
	uint32_t	dwAlarmDetail_Net;	//系统报警细节-网辊
	uint32_t	dwAlarmDetail_PrnPress_M;	//系统报警细节-版辊压力M
	uint32_t	dwAlarmDetail_PrnPress_G;	//系统报警细节-版辊压力G
	uint32_t	dwAlarmDetail_NetPress_M;	//系统报警细节-版辊压力M
	uint32_t	dwAlarmDetail_NetPress_G;	//系统报警细节-版辊压力G
	//2025.06.13.180516//xi.hy//新增
	uint8_t		byMinutes_ScrAutoSleep;		//屏幕休眠时间
	//2025.11.07.151158//xi.hy//界面按改为一个word wSwitchFun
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
	float	rStep_Pressure_Prn_Net;	//版辊网辊按钮步进量
	float	rLong_Step_Roller_Pressure;	//色组压力控制长步进值
	float	rShort_Step_Roller_Pressure;	//色组压力控制短步进值
	uint8_t	abyRSV_Machine[20];	//设备参数预留空间
	//套色参数
	uint8_t	byColorIdCur;	//当前色序
	uint8_t	byColorIdFollow;	//跟踪色序
	uint8_t abyColorIdList[16];//色序列表
	float	rAdjust_V;	//纵向修正量
	float	rAdjust_H;	//横向修正量
	float	rAlarm_V;	//纵向报警值
	float	rAlarm_H;	//横向报警值
	uint8_t	byAverage_V;	//纵向误差平均值
	uint8_t	byAverage_H;	//横向误差平均值
	int16_t	iGateSa;	//波门地址
	int16_t	iGateSaEx;	//第二波门地址
	uint16_t wStatuRef;	//套色相关开关设定
	uint32_t dwFlag_Sts; /* 状态标志
							bit0./纵向自动
							bit1./横向自动
							bit8./纵向跟任意色
							bit9./横向跟任意色
							*/
	uint8_t	xThisUnitEna;	//色组套色使能
	uint8_t	byMarkTypeId;	//标记形式||见ENUM_MARKTYPE
	uint8_t	byMarkArrangeModal;	//标记排列形式||见ENUM_MARKARRANGE
	float	rGirth_Sam;	//套色采样周长
	int16_t	iGateWidthPhy;	//波门宽度|单位mm
	int16_t	iGateWidthRdPt;	//波门宽度|粗采样点数
	int16_t	iGateWidthFnPt;	//波门宽度|精采样点数
	int16_t iGateWidthRdPt_Hmi;//界面显示的波门宽度
	uint16_t	uiNum_Sam;	//采样减速比分子
	uint16_t	uiDen_Sam;	//采样减速比分母
	int16_t	iSampleCfgParam_Ctl;	//采样控制位
	uint8_t	xFlag_Gate_Double;	//双波门标志
	uint32_t	diArgumentTo_Double;	//双波门需要只读色标间距，单位:丝
	int16_t	aiVerror_Gate[2];	//真实误差纵向-[0]跟前色，[1]跟任意色
	int16_t	aiHerror_Gate[2];	//真实误差横向-[0]跟前色，[1]跟任意色
	float	rInversedPrecision;	//真实系统精度
	uint16_t	uiFSampleCounter;	//精采样计数
	uint16_t	uiRSampleCounter;	//粗采样计数@
	uint8_t	byFakeThreshold_V;	//纵向飞点阀值，单位：丝
	uint8_t	byFakeThreshold_H;	//横向飞点阀值，单位：丝
	uint8_t	byAve_V_Extra_V;	//套色误差显示平均次数
	uint8_t	bySysSamplePrecision;	//设定的套色采样精度，单位：丝
	uint8_t	byArcFineSampleType;	//设定的采样方式，=0默认的波门宽度采样mm|=1使用固定距离采样多个色标方式
	uint8_t	byTriMark_SideC;	//梯形色标直边
	uint8_t	byTriMark_SideB;	//梯形色标底边
	//粗采样数据-本地只保留每个通道800点
	uint8_t abyRSData_T1R[800];
	uint8_t abyRSData_T1G[800];
	uint8_t abyRSData_T1B[800];
	uint8_t abyRSData_T2R[800];
	uint8_t abyRSData_T2G[800];
	uint8_t abyRSData_T2B[800];

	float fBaseLine_T1R;//T1_R的基线值
	float fBaseLine_T1G;//T1_G的基线值
	float fBaseLine_T1B;//T1_B的基线值
	float fBaseLine_T2R;//T2_R的基线值
	float fBaseLine_T2G;//T2_G的基线值
	float fBaseLine_T2B;//T2_B的基线值

	uint8_t byMinRsData_T1R;//T1_R的基线值@最小值
	uint8_t byMinRsData_T1G;//T1_G的基线值@最小值
	uint8_t byMinRsData_T1B;//T1_B的基线值@最小值
	uint8_t byMinRsData_T2R;//T2_R的基线值@最小值
	uint8_t byMinRsData_T2G;//T2_G的基线值@最小值
	uint8_t byMinRsData_T2B;//T2_B的基线值@最小值
	
	//2026.01.24.175328+
	uint8_t byMaxRsData_T1R;//T1_R的基线值@最大值
	uint8_t byMaxRsData_T1G;//T1_G的基线值@最大值
	uint8_t byMaxRsData_T1B;//T1_B的基线值@最大值
	uint8_t byMaxRsData_T2R;//T2_R的基线值@最大值
	uint8_t byMaxRsData_T2G;//T2_G的基线值@最大值
	uint8_t byMaxRsData_T2B;//T2_B的基线值@最大值
	

	float fBaseLine_T1;//T1的基线值@用于误差计算|四舍五入后
	float fBaseLine_T2;//T2的基线值@用于误差计算|四舍五入后

	uint16_t	auiFSDataT1[6000];	//精采样数据-本地需要保留全部
	uint16_t	auiFSDataT2[6000];	//精采样数据-本地需要保留全部

	//2025.06.13.180456//xi.hy//新增
	float	rOffset_T1;			  	//T1路光纤偏移
	float 	rSource_Light_T1;        //T1路光纤光源
	float	rBias_T1;			  	//T1路光纤电眼偏置
	float	rBrightness_Light_T1; 	//T1路光纤电眼亮度
	float	rSource_Light_T1_Cur; 	//T1路光纤电眼亮度@当前值|2025.8.11.085206+

	float	rOffset_T2;			  	//T2路光纤偏移
	float 	rSource_Light_T2;        //T2路光纤光源
	float	rBias_T2;			  	//T2路光纤电眼偏置
	float	rBrightness_Light_T2; 	//T2路光纤电眼亮度
	float	rSource_Light_T2_Cur; 	//T2路光纤电眼亮度@当前值|2025.8.11.085206+

	/*@AI 2026.12.07.175000//T1/T2路信号放大倍数(人机485读写区3192/3193下发, 人机变量
	 *iAmplificationFactor_T1/T2, 屏上预设1=不放大; 0非法, KsUpdateDataRw做>0校验后写入;
	 *默认1; 业务消费方后续接入 */
	uint16_t	wAmplificationFactor_T1;	//T1路信号放大倍数(默认1)
	uint16_t	wAmplificationFactor_T2;	//T2路信号放大倍数(默认1)

	//2025.07.17.093439//xi.hy//新增
	int16_t iScalPoints_HorScal;	//横向放大后的总点数
	int16_t iGateSa_Scale;	//横向放大后的波门起始值@2025.8.11.185803+

	uint8_t	bySignalSelect;	//低4bit是控制T1当前rgb(b通道)|高4bit是控制T2当前rgb(a通道)
	//人机读写控制bit@变化不能太快
	uint16_t 	uiSomeCtlBit_RW;//通讯一些控制位	//.0 有效屏蔽r通道
											//.1 有效屏蔽g通道
											//.2 有效屏蔽b通道
											//.3 有效波形横向放大
											//.4 有效 偏移自调手动打开
											//.5 有效 自动聚焦打开
											//.6 有效
											//.7 有效
											//.8 有效
											//.9 有效 自动聚焦_偏移自调中状态指示
											//.10有效 自动聚焦_光源自调中状态指示
											//.11有效 自动聚焦中状态指示

	//展会波形处理
	uint16_t uiRemainNum_F;
	uint16_t uiRemainNum_B;
	uint8_t bySignalGain;	//光电眼IO控制
	uint32_t dwFlag_Ctl;/*控制标志
							/bit0.横向开关 *)
							/bit1.门内基线 *)
							/bit2.T1反极性 *)
							/bit3.T2反极性 *)
							/bit4.纵向调整反 *)
							/bit5.横向调整反 *)
							/bit6.双波门 *)
							/bit7.单标记调整反 *)
							/bit8.反印开关*)
							/bit9.电眼型号KSC012(A) *)
							/bit10.波门锁定 *)
							/bit11.T1反极性-第二个门内 *)
							/bit12.T2反极性-第二个门内 *)
							/bit13.T1小信号 *)
							/bit14.T2小信号 *)
							/ *)
							/bit28.套色方式-CCD/光电眼TRUE为曜光 *)
							/bit29.压力电机步进快慢选择/TRUE表示快挡位/2021.12.22.165105/hdp *)
							/bit30.KSC-012(A)光电眼两路DO设置-DO0 *)
							/bit31.KSC-012(A)光电眼两路DO设置-DO1 *)
						*/
	uint8_t	abyRSV_Arc[20];	//套色参数预留空间
	//工艺参数
	uint32_t	dwCtlBits_UnitBaseCraft;	//工艺控制位
	uint16_t	wHz_UnitInkRoller_ManuallySet;	//递墨辊手动设定频率
	uint16_t	wCoeff_UnitInkRoller_Auto;	//递墨辊自动频率系数
	float	rHz_UnitInkRoller_CurrRD;	//从变频器读取的递墨辊实时频率
	float	rHz_UnitInkRoller_CurrWR;	//最终输入的递墨辊频率-TO人机
	uint16_t	wSts_UnitInkRoller;	//读取的递墨辊状态
	uint16_t	wHz_UnitScraper_ManuallySet;	//刮刀手动设定频率
	uint16_t	wCoeff_UnitScraper_Auto;	//刮刀自动频率系数
	float	rHz_UnitScraper_CurrRD;	//从变频器读取的刮刀实时频率
	float	rHz_UnitScraper_CurrWR;	//最终输入的刮刀频率-TO人机
	uint16_t	wSts_UnitScraper;	//读取的刮刀状态
	uint16_t	wHz_UnitHotWind;	//热风频率设定
	uint16_t	wSts_UnitHotWind;	//热风频率状态
	float	rHz_UnitHotWind_CurrRD;	//热风频率反馈
	float	rHz_UnitHotWind_CurrWR;	//最终写入的热风频率-TO人机
	uint16_t	wHz_UnitHotWind_2;	//第二组热风频率设定
	uint16_t	wSts_UnitHotWind_2;	//第二组热风频率状态
	float	rHz_UnitHotWind2_CurrRD;	//第二组热风频率反馈
	float	rHz_UnitHotWind2_CurrWR;	//第二组最终写入的热风频率-TO人机
	uint16_t	wSV_UnitTemCtl;	//加热温度设定值
	float	rPV_UnitTemCtl;	//加热温度当前值
	uint16_t wSts_UnitTemCtl;//加热状态
	//2025.06.13.180946//xi.hy//新增
	uint16_t	wAirInletWindDoorValue;	//进风口风门开度值
	uint16_t	wAirExhaustWindDoorValue;	//排风口风门开度值
	uint16_t	wAirReturnWindDoorValue;	//回风口风门开度值
	uint8_t	abyRSV_Other[20];	//工艺参数预留空间

	float	rPos_M_Prn_HandWheelCtl;	//版辊压力操作侧位置-手轮显示
	float	rPos_G_Prn_HandWheelCtl;	//版辊压力传动侧位置-手轮显示
	float	rPos_M_Net_HandWheelCtl;	//网辊压力操作侧位置-手轮显示
	float	rPos_G_Net_HandWheelCtl;	//网辊压力传动侧位置-手轮显示
	float	rPos_PrnRoller_Pressure_M;	//版辊压力操作侧实时位置
	float	rPos_PrnRoller_Pressure_G;	//版辊压力传动侧实时位置
	float	rPos_NetRoller_Pressure_M;	//网辊压力操作侧实时位置
	float	rPos_NetRoller_Pressure_G;	//网辊压力传动侧实时位置
	uint8_t	byCtlId_HandWheel;	//手轮控制ID
	uint8_t	byCtlSts_HandWheel;	//手轮控制状态
	uint16_t	wAxis_Alarm_Net;	//色组网辊报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Bottom;	//色组底辊报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Prn_M;	//色组版辊压力操作侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Prn_G;	//色组版辊压力传动侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Net_M;	//色组网辊压力操作侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Net_G;	//色组网辊压力传动侧报警状态(bit0-1U,bit15-16U)
	uint16_t	wAxis_Alarm_Other;	//整机其他轴报警状态

	//-----------------------------------------------------------------------------------------------------------------------
	//2025.7.25.142923|wei.n|+
	uint32_t 	dwAlarmDetail;        //(*报警明细|*)(*将dwAlarmDetail分为两部分,High-2Bytes-做标志用;Low-2Bytes做报警码来用。*)
	uint16_t 	wAccButton_Count;
	uint16_t 	wDecButton_Count;
	uint16_t 	wUpAdjButton_Count ;//MCGS调整上按钮计数
	uint16_t 	wDnAdjButton_Count;//MCGS调整下按钮计数
	uint16_t 	wLeftAdjButton_Count;//MCGS调整左按钮计数
	uint16_t 	wRightAdjButton_Count;//MCGS调整右按钮计数
	uint16_t 	wAlarmButton_Count;//MCGS报警按钮计数

	//(*2025.6.5.095933+ 16d脉冲输出控制相关变量*)
	//(*主->arm*)
	uint16_t 	wPulseCtlInf						;//(*脉冲控制的信息@速度模式就是速度值(0.1r/min),位置模式就是距离(丝-最大655mm)*)
	uint16_t 	wPulse_1r							;//1圈的脉冲数
	uint8_t 	byPulseCtl_DisPerPulse				;//: BYTE;(*单位脉冲的距离(最大2.5um)@0.01um/pulse|最大输入就是0.025mm/pulse*)
	uint8_t 	byPulseCtlBit						;//: BYTE;(*脉冲控制bit@bit0:反馈脉冲数清零
															//bit1:运动使能@再次使能才能启动下次运动
															//bit2:电机方向
															//bit3: 0：速度模式，1：位置模式(超过最大位置值|使用先速度后位置的方式)
							        						//*)
	//(*arm->主*)
	uint16_t 	wPulse_Rd							;//: WORD;(*执行的脉冲数@arm->主*)
	uint8_t 	xPulse_Outing						;//: BOOL;(*脉冲输出中*)
	uint8_t 	xInkGrooveInPos						;//位置模式到位标志
	//取值为255时按照1通讯
	uint8_t 	byPulseOutSts						;//(*输出状态|=0 不输出|=1 输出@逻辑|=2反馈正在运行|=3异常|=255 准备写入@进入case*)

	float 		rInkGroovePosPPulse					;//(*单位脉冲的距离@mm/puls*)
	StInkGrooveCtl stStInkGrooveCtl;
	//(*2025.6.5.102348+横向控制增加编码器反馈方式*)
	uint8_t 	byDriverType_Hor					;//: BYTE;(*横向的驱动类型(都是需要arm->主站方式获得编码器值)
												//	|0:默认同步电机\步进电机(不带反馈)-也就是不要编码器值
												//	|1:步进电机(带反馈)
												//	|2:汇川*)
	uint8_t 	xEncValueIsValid					;//: BOOL;(*编码器值有效@通讯的arm->主站*)
	int16_t 	iEncValue_Hor						;//: INT;(*通讯编码器值@arm->主站*)

	uint16_t 	wCtlSwitchRef;			//(*整机控制开关描述|
									//*.bit0: 套色报警开关
									//*.bit1: 波门锁|根据色组来更新
									//*.bit2: 整机纵向自动| 2018.3.23.145133| han.dp|
									//*.bit3: 整机横向自动| 2018.3.23.145153| han.dp|
									//*.bit4: 开机等料长\2018.5.27.153018|
									//*.bit5: han.dp\2018.6.19.172042\联动采用非两档开关|
									//*.bit6: 2018.7.13.081355\使能标准3''6''纸管选择|TRUE按标准纸管走 FALSE按屏幕输入走|
									//*.bit7: 2018.7.3.194246\色组单独减速比设置|
									//*.bit8: 2018.7.23.143553\刮刀使能开关|
									//*.bit9: 2018.7.28.102401\递墨辊三档有效标志|(TRUE有效)|
									//*.bit10: 2018.8.13.101345\预加热印刷使能|
									//*.bit11: 2018.8.13.164527\预加热印刷使能|
									//*.bit12: 2018.8.15.082652\放料表印选择\默认FALSE=里印|
									//*.bit13: 2018.8.15.082652\收料表印选择\默认FALSE=里印|
									//|*)
	uint8_t 	xMachineRev;        //(*整机反转;默认FALSE*)
	uint8_t 	xUnitRev;           //(*色组反转;默认FALSE*)
	uint16_t 	wUwRwAxisProf;      //(*放料\收料 轴描述|
									//*.bit0 |放料当前轴A轴(TRUE)
									//*.bit1 |收料当前轴A轴(TRUE)
									//|*)
	uint16_t 	wSts_Print;//整机状态0:停机。1：运行；2：空转
	uint16_t 	wFlag_Estop;//0：急停 1；不急停
	uint16_t 	wLinkage_Print;//bit0_bit15对应1-16色
	uint16_t 	wHotWind_Print;//bit0_bit15对应1-16色
	uint16_t 	bySts_Flag;//主站通讯的整机状态

	uint16_t 	wMachineArchitectureRef; //	  : WORD;(*机器架构描述*)
										 //		(*
										 //		*.bit0: 双收双放机型(TRUE);|标准机型就不用看astStGrpParam[2]了
										 //		*.bit1: 双收双放当成整机使用(TRUE)，综合参考bit0|
										 //		*.bit2: 包含副主站通讯
										 //		--------------------------------------------------|
										 //		*** 2019.10.29.162940_|<用于增加在系统配置中直接保存的量>
										 //		*.bit3: 反手机器(从右到左)|
										 //		*.bit4: 收放料同侧-内放外收|
										 //		*.bit5: 收放料同侧-外放内收|
										 //		|*)

	uint16_t    wAxis_RollerDn; 	//轴压辊状态(bit0-1U,bit15-16U)
	uint16_t 	wAxis_Alarm;		//(*报警| 位标志bit0=机组1,...,bit31=机组32*)
	uint16_t    wComplexFlag_AxisInchRunning; // 所有轴的单运行状态
	uint16_t    wComplexFlag_AxisLinkage;   // 所有轴的联动状态
	uint16_t 	wComplexFlag_Estop;//所有轴的急停状态

	uint16_t	wComplexBit;	//复合控制位描述
								//	(*
								//	*.bit0:整机波门锁;
								//	*.bit1:整机纵向自动|
								//	*.bit2:整机横向自动|
								//	*.bit3:整机套色报警开关|
								//	*.bit4:整机反转|
								//	*.bit5:色组反转|
								//	*.bit6:放料当前轴|
								//	*.bit7:收料当前轴|
								//	*.bit8:套色使能|
								//	*.bit9:印刷标志|
								//	*.bit10: 标志变化用来作为单标记确认功能|2018.12.1.110505|
								//	*.bit11:隐藏报警值的显示|2018.5.1.101054|
								//	*.bit12:隐藏误差值的显示|2018.5.1.101057|
								//	*.bit13:状态发生变化时|无论是上升沿还是下降沿都是用来清除历史曲线的|2018.5.2.173805|
								//	*.bit14:标记系统是否是双收双放|如果是则界面上要显示A.B系指示|否则就要隐藏|
								//	*.bit15:要求显示调试信息|
								//	|*)

	//2021.10.27.090939||新增奥特马兼容
	uint16_t wHz_AxisAirBlowning_ManuallySet;	//  (* Hz/@2020.11.6.142249 *)
	uint16_t wHz_AxisAirExhaust_ManuallySet;	//  (* Hz/@2020.11.6.142249 *)

	//2025.8.8.154110+
	uint8_t xOK_PosConfirmed;//单标记确认
	uint8_t xStartPlateAdjustmentProf;//快速对版标志
	DWORD dwPlateAdjustmentProf;//纵向快速对版量@发送到主站执行
	BYTE xStartHorRun;//横向运动标志
	//uint8_t iJourney_HorzRapidAdjust;//横向快速对版量@发送到主站执行
	int16_t iJourney_HorzRapidAdjust;//横向快速对版量@发送到主站执行  数据类型写错了！ 2025.9.9.114637 by liu.yt
	uint8_t xLocalAxisRollerDn;//压辊合压状态
	uint8_t xLocalAxisLinkage;//轴联动状态
	uint8_t xLocalAxisEstop;//本地轴急停
	uint8_t byScreen;//界面屏保id
	uint16_t uiPeakValue_t1,uiPeakValue_t2;//t1 t2的峰值
	float arBase_use[2];//2路使用的基线值
	uint32_t dwControlComplexBits;	//开关状态
	uint8_t byStsV;//纵向套色误差状态bit|./0 报警|./1丢失|=0正常

	uint8_t 	bySts_Machine;			//2025.09.12.151638+ bit0:印刷状态
										//bit1 :设备类型

	uint16_t auiBase_Use[2];//使用的两路基线2025.11.12.212556|Niu.j
	int16_t iGateWidthFinePt_Act;//实际精采样点数，用于计算误差里处理采样数据2025.11.15.090239|niu.j
	//Filter从站精采样数据低通滤波频率
	uint16_t uilowpasscutoff_hz;//				:UINT;
	uint8_t byMode_FineSamData_Filter;

	//2026.01.24.191710//xi.hy//偏移自调使用的粗采样基线值
	float fBaseLine_T1_OffsetCtl;
	float fBaseLine_T2_OffsetCtl;
	uint16_t wBaseLineVer;//基线版本号：每次 fBaseLine_*_OffsetCtl 刷新时+1，供偏移自调握手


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

	//2026.01.28.110245//增加超旭需要的值
	int16_t iTorque_PrnRoller;//版辊转矩*10
	int16_t iTorque_PrnRoller_Pressure_M;//版辊压力操作侧转矩*10
	int16_t iTorque_PrnRoller_Pressure_G;//版辊压力传动侧转矩*10
	int16_t iTorque_NetRoller;//网辊转矩*10
	int16_t iTorque_NetRoller_Pressure_M;//网辊压力操作侧转矩*10
	int16_t iTorque_NetRoller_Pressure_G;//网辊压力传动侧转矩*10
	int16_t iTorque_BottomRoller;//底辊转矩*10
	int16_t iVel_PrnRoller;//版辊速度
	int16_t iVel_BottomRoller;//底辊速度
	int16_t iVel_NetRoller;//底辊速度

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

	int16_t iStep_HorMove_Use;

	//全自动套印增加
	REAL rKcode_Mark_Interval					;//(*1色Kcode标与色标间隔-1mm*)
	REAL rTaps_Mark_Interval					;//(*2色Taps标与色标间隔-1mm*)
	REAL rMaxGap								;//(*最大间隙，mm*)
	BYTE bySimilarityThreshold					;//(*相似度阈值*)
	BYTE bySignalType							;//(*信号类型，1北人标，暂不支持其他标*)
	INT iCurLabelPos ;//(*本色三角标位置，点数*)
	INT  iPreLabelPos ;//(*前色三角标位置，点数*)
	BYTE byFlag_CommFromSlave				;//(*bit0 xFlag_FindFirstSuccess;
											// bit1 xFlag_FindPreSuccess*)
	BYTE byFlag_CommFromMaster;
	BYTE byDetectedSignalCount      ;//(*当前检测到色标个数*)

	BYTE byMeanOffset; //(*均值偏移*)
	BYTE xCurManuAdjust ;//(*当前色未找到，需要手动调整光电眼位置，调整好后人工置位*)
	BYTE xPreCurManuAdjust;//(*前一色未找到，需要观察原因调整好后，人工点确定，等一个机组料长后置位*)
	BYTE byMarkStep;//当前全自动套印步骤
	BYTE byWidthRS;//粗采样计算色标宽度 0.1mm 错误宽度255
	BYTE xSpecialMarkEn;//特殊标有效
	BYTE xFlag_FindFirstSuccess;//寻找当前色成功
	BYTE xFlag_FindPreSuccess;//找到前一色
	BYTE xFlag_AutoAdj_En;
	BYTE xFlag_FindCurDone;
	INT iError_Msg; //0=无错误
						//-1~-100单色色标失败原因
						//-101~混色色标失败原因
	BYTE xFlag_FindFirstMark;//开始寻找当前色色标位置标志//压辊后经过大约800mm时间可以开始
	BYTE xFlag_FindPreMark;//开始寻找qianyise 色标位置标志//前一色经过一个机组料长后开始
	REAL rWidth_Mark_Max;//单个色标最大宽度
	REAL rWidth_Mark_Min;//单个色标最小宽度


	//2026.03.18.150037
	uint16_t wDirAndMode_FiberMove;//光纤行走的方向和模式:低位方向,高位模式：0不运动 1连续运动 2定长运动 3回零运动
	float rVel_FiberMove;//光纤行走的速度:mm/s
	float rDistanceOut_FiberMove;//光纤行走的输出距离:mm *100
	uint16_t uiPulsePerCycle_FiberMove;//光纤行走的单圈脉冲:pluse
	float rDistancePerCycle_FiberMove;//光纤行走的单圈距离:mm *100
	float rPosCur_FiberMove;//光纤行走当前位置:一位小数


	uint16_t	wState_FiberMove;//光纤行走状态
								//.0 行走电机运动中
								//.1 基准色位置确认
								//.2
								//.3
								//.4
								//.5 回零正限位触发
								//.6 本地找中使能
								//.7 正限位有效
								//.8 基准位置同步完成
								//.9 基准位置同步中
								//.10 光纤行走调试模式
								//.11 光电眼位置确认@全自动套印使用
								//.12
								//.13
								//.14
								//.15
	uint16_t	wAlarm_FiberMove;//光纤行走报警
	//@AI 2026.12.16.140738//xi.hy.AI//类型int16改float:3183是mm*10,12.5mm经ARM不能截成12
	float		rDistanceIn_FiberMove;//光纤行走定长距离mm:负数反向走(3183)
	//@AI 2026.12.16.140738//xi.hy.AI//第二路485和光纤行走重构:本地字段是唯一真值源,行走业务在KS_FB_FiberMove.c,usart3_comm.c只做搬运
	uint16_t	wBtn_FiberMove;//光纤行走按钮字(3187)
								//.0 左走:按钮 按住走松开停
								//.1 右走:按钮 按住走松开停
								//.2 定长启动:按钮
								//.3 正限位回零:按钮
								//.4 负限位回零:按钮
								//.5 停止:按钮
								//.6
								//.7 伺服脱机:开关 1脱机 0使能
	uint16_t	wBtn2_FiberMove;//光纤行走按钮字2(3189)
									//.0 基准位置确认:按钮
									//.1 基准位置定位:按钮
									//.2 回零后返回位置:开关 1启用
									//.3 闭环位置:开关 1用编码器位置 0用脉冲总数位置
	uint16_t	wEn_FiberMove;//UR42伺服使能:0脱机 1使能
	uint32_t	dwVelCmd_FiberMove;//UR42速度命令:pulse/s
	uint32_t	dwMovePulseCmd_FiberMove;//UR42行程命令:pulse
	uint16_t	wMoveCmd_FiberMove;//UR42运动命令:0停止 1定长正 2定长反 3连续正 4连续反(读回6已执行)
	uint16_t	wHomeCmd_FiberMove;//UR42回零命令:1正限位回零 2负限位回零(读回4回零完成)
	//@AI 2026.12.16.170100//xi.hy.AI//回零累计的距离发给人机(通道0139)
	int16_t		iHomeDis_FiberMove;//回零累计的距离:mm*10 带符号(0139)
	uint16_t	wSts_FiberMove;//UR42状态字
								//.0 过流
								//.1 过压
								//.2 到位
								//.3
								//.4 正限位有效
								//.5 负限位有效
								//.6
								//.7 脉冲发送完成
	uint16_t	wEncPos_FiberMove;//UR42编码器单圈位置:0~4000
	uint32_t	dwEncRdCnt_FiberMove;//UR42编码器采样计数:每读一次加1
	uint8_t		xEncMove_FiberMove;//UR42编码器动过:读完状态字之后动过为1
	uint8_t		xLinkOk_FiberMove;//UR42链路正常:1正常
	uint16_t	wEncPosOpenLoop_L_FiberMove;//UR42脉冲总数低16位
	uint16_t	wEncPosOpenLoop_H_FiberMove;//UR42脉冲总数高16位
	/*@AI 2026.11.20.110000//xi.hy.AI//人机显示导出字段(用户规则: 计算在业务模块, modbus485只抄送) */
	int16_t		iPosCurHmi_FiberMove;//光纤行走当前位置显示值:整数mm(0141)
	uint16_t	wUr42Status_FiberMove;//UR42状态字(0138):低8位状态字 bit8伺服使能 bit9链路正常
	uint16_t	wU3_SendCnt_FiberMove;//串口3发送帧计数(0143)
	uint16_t	wU3_RecvCnt_FiberMove;//串口3接收帧计数(0144)
	uint16_t	wU3_TimeoutCnt_FiberMove;//串口3超时计数(0145)
	uint16_t	wU3_ErrCnt_FiberMove;//串口3错帧计数(0146)
	uint16_t	wAlarmCode_FiberMove;//UR42报警码(0147):0无 1过流 2过压 3欠压 7位置超差 11运放故障
	BYTE 		xMasterComplete; // 找本色主站触发再找一次

	// 自动对齐居中光电眼添加
//	float mark_trangle_width; // 三角标宽度
//	float mark_trangle_height; // 三角标高度
//
//
//	BYTE xFlag_FiberMove; // 确认光纤行走信号
//	BYTE xFlag_FiberStatic; // 光纤静止信号
//
//	BYTE xFlag_AutoMidFinish; // 细调完成信号
//	BYTE xFlag_CoarseMove_Triggered; // 粗调完成触发锁
//	uint16_t dwGateFinishFSampleCnt; // 新增：找标完成时的精采样计数
//	uint8_t xFlag_WaitNextFSampleRecord; // 新增：等待下一幅精采样记录宽度（0=否，1=是）
//	uint8_t xFlag_StartStateMachine; //状态机启动标志
//	float dev_fiber; // 偏移量

	uint8_t xFlag_AskWaveWidth; // 请求宽度信号

	float rWaveWidth; // 波形50%阈值切割宽度
	float WaveWidth;
	uint8_t xFlag_GiveWaveWidth; // 宽度有效信号，1为有效，0为无效
	uint8_t xFlag_ShiftValid; // 2026.12.22 密度法挪动量有效(找前色报没找到时置1, 随PDU05 bit7上传; 从站回到第13步重找时清0)
	int16_t nShiftToSparse; // 2026.12.22 密度法挪动量(点, 带符号折±2000); xFlag_ShiftValid=1 时 comm.c 用 (点数-DENSITY_MAILBOX_BIAS) 代替 rWaveWidth 组邮箱 iWidth_FindMarkCenter

	uint8_t iDeviceType;//设备类型 0:凹印 1:柔印

	//2026.4.30.154521 同步
	uint8_t xRsMorphFilter;//美化标志

	//2026.05.08.102129
	int16_t iStsSlave_FiberMove;//光纤行走从站状态机

	int16_t aiCurModeMidPoint[4];//当前色模版中心
	uint8_t abyCurModeRadius[4];//当前色模版半径
	int16_t aiPreModeMidPoint[4];//前一色模版中心
	uint8_t abyPreModeRadius[4];//前一色模版半径
	float rOuterCoff; // 外滑窗系数
	float rInnerCoff;// 内滑窗系数
	float rSpotWidth;//光斑宽度
	uint8_t xFind_IDLE; // 全自动套印空闲中

	//2026.05.28.183425
	float rFiberMoveBasePosFromSlave;//基准位置@来自从站


	//2026.12.7.142820 同步+|自F4&H5_using合并 2026.12.8
	uint32_t udiNetTime_GetFineSample;//获取到精采样时的网络时钟@单位是8ns
	uint32_t udiNetTime_CalcErr;//计算出误差时的网络时钟@单位是8ns
	uint32_t udiNetTime_Send2Main;//发送到主站时的网络时钟@单位是8ns

	// 2026.12.19.202418 人机波形信息添加内容
	float WaveWidth_T1; // T1波形50%阈值切割宽度
	float WaveWidth_T2; // T2波形50%阈值切割宽度

}StGlobalParam,*LP_StGlobalParam;
#pragma pack()

#endif /* BASE_H_ */
