/*
 * ks_dwt_time.h
 *
 *  DWT CYCCNT 误差检测链路耗时测量(纯头文件实现, 新增文件无需改CubeIDE工程配置)
 *  测量区间: 精采样标志位==1 起始 → KS_FB_ProSample/V2 返回(误差已产出) 终止。
 *  适用双目标: F4(STM32F412/Cortex-M4) 与 H5(STM32H562/Cortex-M33)。
 *
 *  用法(插桩点在app.c误差检测链路处):
 *    起点: KS_TIME_TEST_START();  //if(iFineSampleFlag==1)块内第一句
 *    终点: KS_TIME_TEST_STOP();   //KS_FB_ProSample/V2调用之后
 *
 *  观察变量(定义在app.c, 加到CubeIDE Live Expressions/live watch):
 *    g_rCalcErr_ms      最近一次耗时ms|主观察变量
 *    g_rCalcErr_MaxMs   历史最大ms
 *    g_rCalcErr_MinMs   历史最小ms(首次测量后有效)
 *    g_uiCalcErr_Cyc    最近一次耗时原始周期数(可用cycles/100=ms@100MHz手算对拍)
 *    g_uiCalcErr_Count  累计测量次数(配合判断live watch是否在刷新)
 *    g_byCalcErr_DwtFail DWT自检失败标志|=1时CYCCNT不走字, 测量值不可信
 *
 *  注意:
 *  1. CYCCNT使能后自由运行不归零, 32位@100MHz约42.9s自然回绕;
 *     起止用无符号减法天然消除回绕, 测量窗口只要<42.9s即正确。
 *  2. 测量窗口内若被中断抢占(TIM/USART等ISR), 计入的是真实墙钟时间
 *     (含被抢占时间), 与业务体感一致; min/max可观察波动范围。
 *  3. ms换算用SystemCoreClock(CMSIS全局变量, F4/H5实测均为100MHz,
 *     见usart3_comm.c 1603版DWT测量记录)。
 */

#ifndef KS_DWT_TIME_H_
#define KS_DWT_TIME_H_

#include "stdint.h"

#if defined(__arm__) || defined(__thumb__) || defined(__ARMCC_VERSION)/*仅目标端生效, 宿主单测编译为空操作*/

/*PPB固定地址定义(F4/H5完全一致, 不依赖工程内CMSIS头版本, 避开M4/M33寄存器名差异)
 *DEMCR: bit24 TRCENA=使能DWT全局 | DWT_CTRL: bit0 CYCCNTENA=使能CYCCNT
 *DWT_LAR: CoreSight软件解锁字(M7/M33上DWT可能默认上锁; M4无此寄存器, 写被忽略)*/
#define KS_DEMCR       (*(volatile uint32_t*)0xE000EDFC)
#define KS_DWT_CTRL    (*(volatile uint32_t*)0xE0001000)
#define KS_DWT_CYCCNT  (*(volatile uint32_t*)0xE0001004)
#define KS_DWT_LAR     (*(volatile uint32_t*)0xE0001FB0)
#define KS_TRCENA      (1UL<<24)
#define KS_CYCCNTENA   (1UL<<0)

/*观察变量|定义在app.c*/
extern volatile uint32_t g_uiCalcErr_StartCyc;/*起点CYCCNT快照|调试用*/
extern volatile uint32_t g_uiCalcErr_Cyc;/*最近一次耗时|DWT周期数*/
extern volatile float g_rCalcErr_ms;/*最近一次耗时|ms@主观察变量*/
extern volatile float g_rCalcErr_MaxMs;/*历史最大耗时|ms*/
extern volatile float g_rCalcErr_MinMs;/*历史最小耗时|ms*/
extern volatile uint32_t g_uiCalcErr_Count;/*累计测量次数*/
extern volatile uint8_t g_byCalcErr_DwtInited;/*DWT初始化完成标志*/
extern volatile uint8_t g_byCalcErr_DwtFail;/*DWT自检失败标志|1=CYCCNT不走字, 测量值不可信*/

extern uint32_t SystemCoreClock;/*CMSIS全局|换算ms用(与系统头文件的extern声明一致)*/

/*DWT使能+自检(首次测量时自动执行一次, 也兼容调试器未使能DWT的场合)*/
static inline void KS_DWT_Enable(void)
{
	volatile uint32_t uiCycChk;
	KS_DEMCR |= KS_TRCENA;//使能DWT全局
	KS_DWT_CTRL |= KS_CYCCNTENA;
	if((KS_DWT_CTRL&KS_CYCCNTENA)==0)//H5(M33)上DWT可能被软件锁: 解锁后重试
	{
		KS_DWT_LAR = 0xC5ACCE55;
		KS_DWT_CTRL |= KS_CYCCNTENA;
	}
	/*自检: 清零后空转几拍, CYCCNT必须递增, 否则打失败标志*/
	KS_DWT_CYCCNT = 0;
	__asm volatile("nop");
	__asm volatile("nop");
	__asm volatile("nop");
	__asm volatile("nop");
	__asm volatile("nop");
	uiCycChk = KS_DWT_CYCCNT;
	g_byCalcErr_DwtFail = (uiCycChk==0) ? 1 : 0;
	g_byCalcErr_DwtInited = 1;
}

/*耗时测量起点|放在"精采样标志位==1"分支第一句*/
#define KS_TIME_TEST_START()	do{\
		if(g_byCalcErr_DwtInited==0){KS_DWT_Enable();}\
		g_uiCalcErr_StartCyc = KS_DWT_CYCCNT;\
	}while(0)

/*耗时测量终点|放在误差计算函数返回之后(误差已产出)
 *先取终点快照再统计, 统计代码本身不计入测量窗口*/
#define KS_TIME_TEST_STOP()	do{\
		uint32_t uiEndCyc = KS_DWT_CYCCNT;\
		g_uiCalcErr_Cyc = uiEndCyc - g_uiCalcErr_StartCyc;\
		g_rCalcErr_ms = (float)g_uiCalcErr_Cyc*1000.0f/(float)SystemCoreClock;\
		if(g_uiCalcErr_Count==0){g_rCalcErr_MinMs = g_rCalcErr_ms;}\
		else if(g_rCalcErr_ms < g_rCalcErr_MinMs){g_rCalcErr_MinMs = g_rCalcErr_ms;}\
		if(g_rCalcErr_ms > g_rCalcErr_MaxMs){g_rCalcErr_MaxMs = g_rCalcErr_ms;}\
		g_uiCalcErr_Count++;\
	}while(0)

#else/*非ARM目标(宿主单元测试)全部为空操作*/
#define KS_TIME_TEST_START()	do{}while(0)
#define KS_TIME_TEST_STOP()	do{}while(0)
#endif

#endif /*KS_DWT_TIME_H_*/
