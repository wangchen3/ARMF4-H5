/*
 * ks_conf_err.h
 *
 *  双置信度计算模块(F4/H5共用Common/Kesai_Process,仅计算分数不接入误差链)
 *  整体自moonboxpro 8.4同名模块(Kesai_Process/ks_conf_err.c/.h,2026.11月版)移植,
 *  置信度算法逐行保留;与本工程(moonbox&pro@ksfiery)架构的适配差异见.c文件头。
 *  本工程定位:每圈KS_CalcError_ARC之后只计算置信度分数(CK/Qn/F,记录于
 *  rConfLastRevV/H等记录变量,调试器可观测),不参与后续误差计算——送人机的
 *  o_iVResult/o_iHResult与上报主站的iErr_V/H_Raw均保持原值;
 *  moonboxpro的融合误差替换上报(xEnableConfErr/xSwitchWrEn运行期双开关)、
 *  485人机开关解析/自动governor/分数显示均未移植,后续需要接入误差链或
 *  人机显示时按moonboxpro的KS_FB_ProSample.c与modbus485.c对应接线恢复
 *  置信度公式(移植自仿真平台qtversion置信度加权链,详见.c文件头),每圈计算:
 *    ① CK置信度 C=2^-(s_mm/s50)² —— 三档交点跨圈位移一致性(s为三档位移样本
 *       标准差,两标记取max短板决定),s50为一致度尺度mm(s=s50时C=50%);
 *       比较基准=上一个屏上非0圈(屏上显示0的圈不覆盖基准,与上一圈一致时重锚;
 *       开关KS_CONF_CK_REFHOLD,见ks_conf_err.c)
 *    ② Qn置信度 Qn=100·erf(τ/(√2·jp)) —— 宽度测量随机精度分数(门内标记两侧
 *       空白区分块去趋势+MAD估σ,jp=2σ·si/m_min,τ默认12丝);
 *       MAD/σ下限=1个量化码(KS_CONF_QN_QUANT=4LSB,防"钉零+量化毛刺"噪声下
 *       整窗误拒);其余"评不了"分支保持无效语义(-1→F=0→冻结)
 *    ③ 融合 F=√(C×Qn/100)几何平均;本工程只记录F,不做递推混合替换上报
 *       (混合代码保留在模块内备用,见.c的ks_conf_blend与GetV/GetH)
 */

#ifndef KS_CONF_ERR_H_
#define KS_CONF_ERR_H_

#include "base.h"
#include "calcerr.h"

/* 置信度计算总开关(编译期闸门)
 * 1 = 模块参与编译:每圈KS_CalcError_ARC之后计算置信度分数(仅记录,不接入误差链)
 * 0 = 完全回退原行为(本模块不参与编译),恢复本宏重新编译即可 */
#ifndef KS_USE_CONF_ERR
#if defined(STM32H562xx)
#define KS_USE_CONF_ERR		1
#else
#define KS_USE_CONF_ERR		0
#endif
#endif

/* 参数输入与运行期显示开关(经485人机下发,见modbus485.c; 调试器亦可直接观测/修改):
 *   xEnableConfErr ← 人机xConfErrEn@读写4WUB3194(默认0=关,显0; 非0=开,送显且允许改s50/τ)
 *   rConfS50Mm     ← 人机wConfS50@读写4WUB3190(单位0.001mm,有效1~1000,下一圈生效)
 *   rConfTauSilk   ← 人机wConfTau@读写4WUB3191(单位丝,有效1~100,下一圈生效) */
extern BYTE xEnableConfErr;		/* 置信度显示使能开关|=1送显wConfPack/wConfCk/wConfQn(含主站iConfpackVH)
								 * 并允许改s50/τ|=0显示字与主站上传均填0(默认0=上电关闭,人机主权) */
extern REAL rConfS50Mm;			/* CK一致度尺度s50输入@mm|默认0.08,s=s50时C=50% */
extern REAL rConfTauSilk;		/* Qn容差τ@丝|Qn=100·erf(τ/(√2·jp)),τ越大对交点
								 * 抖动越宽容(Qn越易得高分)|默认12 */

/* 每圈置信度记录变量(0~100,有效圈刷新,丢失圈保持上次值便于观测) */
extern REAL rConfLastRevV;		/* 纵向本圈融合置信度F×100 */
extern REAL rConfLastRevH;		/* 横向本圈融合置信度F×100 */

/* CK/Qn子分数每圈记录(0~100,有效圈刷新,丢失圈保持上次值;流无效当圈为0) */
extern REAL rConfCkLastV;		/* 纵向本圈CK置信度C×100 */
extern REAL rConfQnLastV;		/* 纵向本圈Qn置信度(0~100) */
extern REAL rConfCkLastH;		/* 横向本圈CK置信度C×100 */
extern REAL rConfQnLastH;		/* 横向本圈Qn置信度 */
extern REAL rConfLastRevT1;		/* T1 波形质量，0~100 */
extern REAL rConfLastRevT2;		/* T2 波形质量，0~100 */

/* 全状态复位:CK流历史+混合递推状态+记录变量清零(工况变化检测在Process内自持,
 * 外部无需调用,公开备用) */
void KS_ConfErr_Reset(void);

/* 每圈精采样处理:在KS_FB_ProSample中KS_CalcError_ARC调用之后调用(单圈一次)
 * 适配说明:本工程无StAxisParam,与moonboxpro版的接口差异——
 *   色序由参数直传(StGlobalParam.byColorIdCur/byColorIdFollow,用于工况变化检测);
 *   跟踪任意色选择位取自i_pstIn->i_xFlag_Follow_Other_V/H(KS_FB_ProSample已按
 *   dwFlag_Sts bit12/bit9填入,与moonboxpro的wStatusRef bit12/bit9同位同义) */
void KS_ConfErr_Process(uint8_t i_byColorIdCur,				/* 当前色序 */
						uint8_t i_byColorIdFollow,			/* 跟踪色序 */
						const StCalcParam_In* i_pstIn,		/* 老链计算输入(精度/排列/波门) */
						const StCalcParam_Out* i_pstOut);	/* 老链计算输出(detail结构/最终误差/返回码) */

/* 取融合误差(混合递推输出,moonboxpro用于替换上报;本工程暂不接入误差链,预留——
 * 后续接入时在KS_FB_ProSample上报处按moonboxpro方式调用)
 * 丢失圈返回-32768与老链口径一致 */
INT KS_ConfErr_GetV(void);
INT KS_ConfErr_GetH(void);

#endif /* KS_CONF_ERR_H_ */
