/*
 * ks_fb_prosample_v2.c
 *
 *  版本：V2 封装重构版
 *  功能：印刷套色系统 - 精采样数据核心处理函数
 *  说明：保持V2封装结构，内部变量命名/注释风格与 KS_FB_ProSample.c 完全一致
 *  核心流程：精采样信号处理 → 误差计算 → 轴参数更新 → 色标宽度处理 → 飞点剔除 → 数据上报
 */
#include "ks_fb_prosample_v2.h"
#include "ks_calc_arc_err.h"
#include "ks_arc_err_define.h"
#include "ks_define.h"
#include "comm.h"
#include "base.h"

// 位操作宏：获取32位变量的指定位
#define GET_BIT32(v, b)   (((uint32_t)(v) >> (b)) & 0x01u)

// ===================== 静态全局变量（状态保持，精采样周期使用） =====================
static uint16_t uiFSampleCount;                // 精采样总幅数计数
static uint16_t s_uiCount_ErrorLost;           // 误差信号连续丢失计数
static int16_t s_lastValidVErr;                // 上一次有效的纵向误差值（丢失时保持）
static uint8_t xFlagTrigger;                   // 色标宽度传递触发标志
static uint8_t uiWaitCount;                    // 宽度传递延时计数器
static BYTE xPreFlag_AutoAdj_En;               // 上一周期自动调整使能标志（边沿检测用）

// ===================== 静态功能函数 =====================
/**
 * 老架构的峰值永远显示的是第一个波门（hmi上绿色区域）的T1T2峰值，在新架构双眼跟前一色的时候与pstArcMarkInf_Cur和pstArcMarkInf_Follow
 * 显示的逻辑和老架构一致，但是在单眼跟任意色的时候pstArcMarkInf_Cur和pstArcMarkInf_Follow都是T1路或T2路峰值，所以暂时在这里添加这个函数
 * 永远取第一个波门内T1T2路的峰值
 * @brief  获取第一个波门内的原始峰值
 * @param  i_puiFineData: 精采样原始数据指针
 * @param  iGateWidthFinedPt: 波门有效点数
 * @param  xPolarityIsNegative: 极性标志(1=负极性取最小值,0=正极性取最大值)
 * @return 波门内峰值
 */
static WORD KS_GetPeakRawValue_FirstGate(uint16_t* i_puiFineData, int16_t iGateWidthFinedPt, uint8_t xPolarityIsNegative)
{
	int16_t iN;
	WORD uPeakValue;

	// 空指针/无效点数保护
	if (i_puiFineData == NULL || iGateWidthFinedPt <= 0)
	{
		return 0;
	}

	// 初始化峰值为第一个点
	uPeakValue = i_puiFineData[0];
	if (xPolarityIsNegative)
	{
		// 负极性：遍历取最小值
		for (iN = 1; iN < iGateWidthFinedPt; iN++)
		{
			if (i_puiFineData[iN] < uPeakValue)
			{
				uPeakValue = i_puiFineData[iN];
			}
		}
	}
	else
	{
		// 正极性：遍历取最大值
		for (iN = 1; iN < iGateWidthFinedPt; iN++)
		{
			if (i_puiFineData[iN] > uPeakValue)
			{
				uPeakValue = i_puiFineData[iN];
			}
		}
	}
	return uPeakValue;
}

/**
 * 这部分逻辑原来在main.c处理，在火眼arm与老架构同步挪到prosamplev2中
 * @brief  处理±10V双极性电眼信号
 * @param  i_puiFineData1: T1通道精采样数据
 * @param  i_puiFineData2: T2通道精采样数据
 * @param  iGateWidthFinedPt: 波门有效点数
 * @return 无
 * @note   将信号范围从 -32768~32768 偏移为 0~65535，适配算法处理
 */
static void KS_FB_DealBipolarSignal(uint16_t* i_puiFineData1, uint16_t* i_puiFineData2, int16_t iGateWidthFinedPt)
{
	int16_t iN;
	int16_t* piItem1;
	int16_t* piItem2;

	if (i_puiFineData1 == NULL || i_puiFineData2 == NULL || iGateWidthFinedPt <= 0)
	{
		return;
	}

	piItem1 = (int16_t*)i_puiFineData1;
	piItem2 = (int16_t*)i_puiFineData2;
	// 逐点偏移，双极性转单极性
	for (iN = 0; iN < iGateWidthFinedPt; iN++)
	{
		*piItem1 = *piItem1 + 32768;
		piItem1 = piItem1 + 1;
		*piItem2 = *piItem2 + 32768;
		piItem2 = piItem2 + 1;
	}
}

/**
 * @brief  拿到物理色标宽度（单位mm）@用于全自动套印精调步骤
 * @param  pstArcMarkInf_Use: 色标信息结构体
 * @param  rSysPrecision: 系统精度系数
 * @return 色标物理宽度
 * @note   2026.12.22 对齐老架构KS_FB_ProSample.c:345的行为:
 *         老架构恒取50%档阈值切割宽度(alrWidthOfThresholdLevel[index_T][0]的[0]档),
 *         该档前后沿没找全时宽度为0(每帧先清零,双沿都有效才写入),不做降档回退;
 *         通道路由由标记自身决定(Cur_V:顺/单标=T1、逆序=T2,同老架构index_T规则)。
 *         历史版本曾按uScopeLevelId取误差实际使用的档并回退50%档——与老架构降档行为不一致,已改回。
 */
static float KS_FB_GetMarkWidthMm(ArcMarkInf* pstArcMarkInf_Use, float rSysPrecision)
{
	float rWaveWidth;

	if (pstArcMarkInf_Use == NULL || rSysPrecision <= 0.0f)
	{
		return 0.0f;
	}

	// 恒取50%档原始阈值切割宽度@该档前后沿没找全时afWidth[0]为0,如实报0,不降档
	rWaveWidth = pstArcMarkInf_Use->afWidth[0];
	// 转换为丝
	return rWaveWidth * rSysPrecision;
}

/**
 * @brief  更新全局轴参数（监控/显示/外部调用使用）
 * @param  外部参数+内部计算结果
 * @return 无
 * @note   更新基线、误差、峰值、阈值等核心监控数据
 */
static void KS_FB_UpdateAxisParam(
	StGlobalParam* i_pstStGlobalParam,
	ArcErrParam* pstArcErrParam,
	ArcMarkInf* pstArcMarkInf_Cur_V,
	ArcMarkInf* pstArcMarkInf_Follow_V,
	ArcErrInf* pstArcErrInf_V,
	ArcErrInf* pstArcErrInf_H,
	uint16_t* i_puiFineData1,
	uint16_t* i_puiFineData2,
	float o_alrThreshold[2],
	float o_alrBase_Fs[2])
{
	uint8_t xFlag_Follow_Other_V;
	uint8_t xFlag_Follow_Other_H;
	int16_t iGateWidthFinedPt;
	float lrBase_Use_T1;
	float lrBase_Use_T2;

	// 空指针保护
	if (i_pstStGlobalParam == NULL || pstArcErrParam == NULL ||
		pstArcMarkInf_Cur_V == NULL || pstArcMarkInf_Follow_V == NULL ||
		pstArcErrInf_V == NULL || pstArcErrInf_H == NULL)
	{
		return;
	}

	// 获取跟踪任意色标志
	xFlag_Follow_Other_V = GET_BIT32(i_pstStGlobalParam->dwFlag_Sts, 12);
	xFlag_Follow_Other_H = GET_BIT32(i_pstStGlobalParam->dwFlag_Sts, 9);
	lrBase_Use_T1 = pstArcErrParam->fBase1;
	lrBase_Use_T2 = pstArcErrParam->fBase2;

	// 根据T1/T2通道更新基线值
	if (pstArcMarkInf_Cur_V->uIsT1T2Pos == SAMPLE_T1) lrBase_Use_T1 = pstArcMarkInf_Cur_V->fBaseLine;
	if (pstArcMarkInf_Cur_V->uIsT1T2Pos == SAMPLE_T2) lrBase_Use_T2 = pstArcMarkInf_Cur_V->fBaseLine;
	if (pstArcMarkInf_Follow_V->uIsT1T2Pos == SAMPLE_T1) lrBase_Use_T1 = pstArcMarkInf_Follow_V->fBaseLine;
	if (pstArcMarkInf_Follow_V->uIsT1T2Pos == SAMPLE_T2) lrBase_Use_T2 = pstArcMarkInf_Follow_V->fBaseLine;

	// 更新轴参数：基线、纵横向误差
	i_pstStGlobalParam->arBase_use[0] = lrBase_Use_T1;
	i_pstStGlobalParam->arBase_use[1] = lrBase_Use_T2;
 

        // 当前拍得到的原始误差：槽位语义固定，双槽每拍都刷新
        // aiVerror_Gate/aiHerror_Gate 槽位语义与老架构KS_FB_ProSample一致(base.h注释)：
        //   [0]=跟前一色原始误差，[1]=跟任意色(实际按跟一色算)原始误差，两槽均为本拍新鲜值。
        // 数据来源(现网工况V/H跟踪模式必不同，KSCalcArcErr_VH走双链分支，四路误差每拍全算出)：
        //   V链主出 = pstArcErrInf_V->iErrValueRaw           (当前V模式的纵向误差)
        //   V链交叉 = pstArcErrInf_V->iErrValueRaw__          (V链按V模式路由时顺带算出的横向误差)
        //   H链主出 = pstArcErrInf_H->iErrValueRaw           (当前H模式的横向误差)
        //   H链交叉 = pstArcErrInf_H->iErrValueRaw__          (H链按H模式路由时顺带算出的纵向误差)
        // 纵向两路：当前V模式那路取V链主出，另一路取H链交叉出的纵向误差；
        // 横向两路：当前H模式那路取H链主出，另一路取V链交叉出的横向误差。
        // 2026.12.19 对齐老架构：老架构每拍无条件算全两路、发送处if/else镜像，槽位恒新鲜；
        //           旧V2只写当前模式一槽导致另一槽陈旧/永不算，主站Raw_1拿到的不是另一路误差。
        {
			int16_t iVErrRaw = pstArcErrInf_V->iErrValueRaw;   // V链主出：当前V模式纵向误差
			int16_t iVErrRaw_Cross = pstArcErrInf_H->iErrValueRaw__;// H链交叉出：另一V模式纵向误差
			int16_t iHErrRaw = pstArcErrInf_H->iErrValueRaw;   // H链主出：当前H模式横向误差
			int16_t iHErrRaw_Cross = pstArcErrInf_V->iErrValueRaw__;// V链交叉出：另一H模式横向误差

			//2026.12.19 模式相同兜底：V/H跟踪模式一致时KSCalcArcErr_VH走单链分支(xSameArcMark=TRUE)，
			//只算当前模式一路，交叉字段存的是当前模式的重复值而非另一模式误差；
			//该工况现网不存在，另一路按丢失处理，避免把重复值当另一路误差发出。
			if (xFlag_Follow_Other_V == xFlag_Follow_Other_H)
			{
				iVErrRaw_Cross = ARC_ERR_LOST;
				iHErrRaw_Cross = ARC_ERR_LOST;
			}

			// 纵向：按固定语义写双槽
			if (xFlag_Follow_Other_V)//当前V模式=跟任意色(跟一色)
			{
				i_pstStGlobalParam->aiVerror_Gate[1] = iVErrRaw;      //跟一色槽=V链主出
				i_pstStGlobalParam->aiVerror_Gate[0] = iVErrRaw_Cross;//前一色槽=H链交叉出
			}
			else//当前V模式=跟前一色
			{
				i_pstStGlobalParam->aiVerror_Gate[0] = iVErrRaw;      //前一色槽=V链主出
				i_pstStGlobalParam->aiVerror_Gate[1] = iVErrRaw_Cross;//跟一色槽=H链交叉出
			}
			// 横向：按固定语义写双槽
			if (xFlag_Follow_Other_H)//当前H模式=跟任意色(跟一色)
			{
				i_pstStGlobalParam->aiHerror_Gate[1] = iHErrRaw;      //跟一色槽=H链主出
				i_pstStGlobalParam->aiHerror_Gate[0] = iHErrRaw_Cross;//前一色槽=V链交叉出
			}
			else//当前H模式=跟前一色
			{
				i_pstStGlobalParam->aiHerror_Gate[0] = iHErrRaw;      //前一色槽=H链主出
				i_pstStGlobalParam->aiHerror_Gate[1] = iHErrRaw_Cross;//跟一色槽=V链交叉出
			}
	  }


	// 计算波门有效点数（双波门减半）
	iGateWidthFinedPt = i_pstStGlobalParam->iGateWidthFinePt_Act;
	if (i_pstStGlobalParam->xFlag_Gate_Double)
	{
		iGateWidthFinedPt /= 2;
	}
	if (iGateWidthFinedPt < 0)
	{
		iGateWidthFinedPt = 0;
	}

	// 获取T1/T2通道峰值
	i_pstStGlobalParam->uiPeakValue_t1 = KS_GetPeakRawValue_FirstGate(i_puiFineData1, iGateWidthFinedPt, GET_BIT32(i_pstStGlobalParam->dwFlag_Ctl, 2));
	i_pstStGlobalParam->uiPeakValue_t2 = KS_GetPeakRawValue_FirstGate(i_puiFineData2, iGateWidthFinedPt, GET_BIT32(i_pstStGlobalParam->dwFlag_Ctl, 3));

	// 更新阈值和基线输出参数
	if (o_alrThreshold != NULL && o_alrBase_Fs != NULL)
	{
		o_alrThreshold[0] = pstArcMarkInf_Cur_V->fSignalGate_Sample / 256.0f;
		o_alrThreshold[1] = pstArcMarkInf_Follow_V->fSignalGate_Sample / 256.0f;
		o_alrBase_Fs[0] = i_pstStGlobalParam->arBase_use[0] / 256.0f;
		o_alrBase_Fs[1] = i_pstStGlobalParam->arBase_use[1] / 256.0f;

		// 双波门+跟踪任意色 特殊逻辑处理
		if (i_pstStGlobalParam->xFlag_Gate_Double)
		{
			if (xFlag_Follow_Other_V || xFlag_Follow_Other_H)
			{
				if (i_pstStGlobalParam->byMarkArrangeModal == MARK_ARRANGE_VFOR)
				{
					o_alrThreshold[0] = pstArcMarkInf_Follow_V->fSignalGate_Sample / 256.0f;
					o_alrThreshold[1] = pstArcMarkInf_Cur_V->fSignalGate_Sample / 256.0f;
				}
				else if (i_pstStGlobalParam->byMarkArrangeModal == MARK_ARRANGE_VREV)
				{
					o_alrThreshold[0] = pstArcMarkInf_Cur_V->fSignalGate_Sample / 256.0f;
					o_alrThreshold[1] = pstArcMarkInf_Follow_V->fSignalGate_Sample / 256.0f;
				}
			}
		}
		i_pstStGlobalParam->auiBase_Use[0] = (uint16_t)o_alrBase_Fs[0];
		i_pstStGlobalParam->auiBase_Use[1] = (uint16_t)o_alrBase_Fs[1];
	}
}

/**
 * @brief  色标宽度信号处理（延时稳值+请求应答机制）
 * @param  全局参数+色标信息
 * @return 无
 * @note   收到宽度请求后，延时2个精采样周期，输出稳定宽度值
 */
static void KS_FB_DealWaveWidth(StGlobalParam* i_pstStGlobalParam, ArcErrParam* pstArcErrParam, ArcMarkInf* pstArcMarkInf_Cur_V, ArcMarkInf* pstArcMarkInf_Follow_V)
{
	ArcMarkInf* pstArcMarkInf_Use;

	if (i_pstStGlobalParam == NULL || pstArcErrParam == NULL || pstArcMarkInf_Cur_V == NULL || pstArcMarkInf_Follow_V == NULL)
	{
		return;
	}

	// 根据色标排列顺序选择使用的色标信息
	// 2026.12.19 口径说明@与老架构KS_FB_ProSample.c:345的差异(有意保留,不改):
	//   老架构固定报第一个波门(group[0])内的色标宽度@双波门纵顺下即第一色色标;
	//   V2报当前色Cur_V自己的色标宽度(通道路由已按排列模式配好:顺/单标=T1、逆序=T2,
	//   见ks_calc_arc_err.c路由表)——精调对象是当前色,当前色宽度更贴切,
	//   但与V1数值不可直接对比@主站按"当前色宽度"语义消费。
	//   注:OMK路径Cur_V未解析宽度恒0,OMK时改读Follow_V(下方的选择已处理)。
	pstArcMarkInf_Use = pstArcMarkInf_Cur_V;
	if (i_pstStGlobalParam->byMarkArrangeModal == MARK_ARRANGE_OMK)
	{
		// 2026.12.19 OMK修复:单标记路径KSCalcErrByDataInf_OMK只对Follow_V调用了KSGetMarkInf,
		// Cur_V的afWidth从未被解析恒0,读它得到宽度恒0;
		// OMK下Cur_V/Follow_V路由到同一段数据(都取第一个波门,T1),读Follow_V才是解析过的宽度。
		pstArcMarkInf_Use = pstArcMarkInf_Follow_V;
	}
//	if (i_pstStGlobalParam->byMarkArrangeModal == MARK_ARRANGE_VREV || i_pstStGlobalParam->byMarkArrangeModal == MARK_ARRANGE_HREV)
//	{
//		pstArcMarkInf_Use = pstArcMarkInf_Follow_V;
//	}
	// 计算最终物理宽度
	i_pstStGlobalParam->WaveWidth = KS_FB_GetMarkWidthMm(pstArcMarkInf_Use, pstArcErrParam->fPrecision_Act);
	//i_pstStGlobalParam->rWaveWidth = i_pstStGlobalParam->WaveWidth;

	// 自动调整使能边沿：关闭→打开时，复位宽度标志
	if (xPreFlag_AutoAdj_En == 0 && i_pstStGlobalParam->xFlag_AutoAdj_En == 1)
	{
		i_pstStGlobalParam->xFlag_AskWaveWidth = 0;
		i_pstStGlobalParam->xFlag_GiveWaveWidth = 0;
		xFlagTrigger = 0;
	}
	// 收到宽度请求，触发延时
	if (i_pstStGlobalParam->xFlag_AskWaveWidth && xFlagTrigger == 0)
	{
		xFlagTrigger = 1;
		uiWaitCount = 2;    // 延时2个精采样周期
		i_pstStGlobalParam->xFlag_GiveWaveWidth = 0;
	}
	// 延时倒计时结束，赋值稳定宽度
	if (xFlagTrigger == 1)
	{
		uiWaitCount--;
		if (uiWaitCount == 0)
		{
			i_pstStGlobalParam->rWaveWidth = i_pstStGlobalParam->WaveWidth;
			i_pstStGlobalParam->xFlag_GiveWaveWidth = 1;
			xFlagTrigger = 0;
		}
	}
	// 保存当前自动调整状态
	xPreFlag_AutoAdj_En = i_pstStGlobalParam->xFlag_AutoAdj_En;
}

static void KS_FB_DealPduResult(StParam_PDU_Up* i_pstStParam_PDU_Up, StGlobalParam* i_pstStGlobalParam, ArcErrInf* pstArcErrInf_V, ArcErrInf* pstArcErrInf_H, int16_t* i_piErr_V_ToHmi, int16_t* i_piErr_H_ToHmi)
{
    uint8_t xFlag_HorEn;
    uint8_t xFlag_Follow_Other_V;
    uint8_t xFlag_Follow_Other_H;

    if (i_pstStParam_PDU_Up == NULL || i_pstStGlobalParam == NULL || pstArcErrInf_V == NULL || pstArcErrInf_H == NULL || i_piErr_V_ToHmi == NULL || i_piErr_H_ToHmi == NULL)
    {
        return;
    }

    xFlag_HorEn = GET_BIT32(i_pstStGlobalParam->dwFlag_Ctl, 0);
    xFlag_Follow_Other_V = GET_BIT32(i_pstStGlobalParam->dwFlag_Sts, 12);
    xFlag_Follow_Other_H = GET_BIT32(i_pstStGlobalParam->dwFlag_Sts, 9);

    // ===================== 纵向误差处理 =====================
    if (pstArcErrInf_V->iErrValueRaw == ARC_ERR_LOST)
    {
        i_pstStParam_PDU_Up->iErr_V_Raw = ARC_ERR_LOST;//发送给主站
        //2026.12.19 对齐老架构KS_FB_ProSample.c:369：丢失只写Raw，Raw_1保留上一拍值
        s_uiCount_ErrorLost++;
        //*i_piErr_V_ToHmi = (s_uiCount_ErrorLost >= 3) ? ARC_ERR_LOST : s_lastValidVErr;
        *i_piErr_V_ToHmi =ARC_ERR_LOST;//丢失立即上报@人机界面
    }
    else
    {
        s_uiCount_ErrorLost = 0;

        // 2026.12.19 对齐老架构KS_FB_ProSample.c:374-384(2026.09.15 xi.hy增加另一路上传)：
        // iErr_V_Raw=当前模式那路，iErr_V_Raw_1=另一路(互为镜像)。
        // aiVerror_Gate槽位语义固定([0]=前一色,[1]=跟一色)，两槽均为本拍新鲜值。
        if (xFlag_Follow_Other_V)//纵向跟任意色(跟一色)
        {
            i_pstStParam_PDU_Up->iErr_V_Raw = i_pstStGlobalParam->aiVerror_Gate[1];//当前用:跟一色误差
            i_pstStParam_PDU_Up->iErr_V_Raw_1 = i_pstStGlobalParam->aiVerror_Gate[0];//另一路:跟前一色误差
        }
        else//纵向跟前一色
        {
            i_pstStParam_PDU_Up->iErr_V_Raw = i_pstStGlobalParam->aiVerror_Gate[0];//当前用:跟前一色误差
            i_pstStParam_PDU_Up->iErr_V_Raw_1 = i_pstStGlobalParam->aiVerror_Gate[1];//另一路:跟一色误差
        }

        // HMI 使用叠加修正量后的误差
        *i_piErr_V_ToHmi = pstArcErrInf_V->iErrValue;
        s_lastValidVErr = pstArcErrInf_V->iErrValue;
    }

    // ===================== 横向误差处理 =====================
    if (pstArcErrInf_H->iErrValueRaw == ARC_ERR_LOST)
    {
        i_pstStParam_PDU_Up->iErr_H_Raw = ARC_ERR_LOST;
        //2026.12.19 对齐老架构KS_FB_ProSample.c:393：丢失只写Raw，Raw_1保留上一拍值
        *i_piErr_H_ToHmi = ARC_ERR_LOST;
    }
    else
    {
        // 2026.12.19 对齐老架构KS_FB_ProSample.c:398-408(2026.09.15 xi.hy增加另一路上传)：
        // iErr_H_Raw=当前模式那路，iErr_H_Raw_1=另一路(互为镜像)。
        if (xFlag_Follow_Other_H)//横向跟任意色(跟一色)
        {
            i_pstStParam_PDU_Up->iErr_H_Raw = i_pstStGlobalParam->aiHerror_Gate[1];//当前用:跟一色误差
            i_pstStParam_PDU_Up->iErr_H_Raw_1 = i_pstStGlobalParam->aiHerror_Gate[0];//另一路:跟前一色误差
        }
        else//横向跟前一色
        {
            i_pstStParam_PDU_Up->iErr_H_Raw = i_pstStGlobalParam->aiHerror_Gate[0];//当前用:跟前一色误差
            i_pstStParam_PDU_Up->iErr_H_Raw_1 = i_pstStGlobalParam->aiHerror_Gate[1];//另一路:跟一色误差
        }

        // HMI 使用叠加修正量后的误差
        *i_piErr_H_ToHmi = pstArcErrInf_H->iErrValue;
    }

    // 横向功能关闭：对齐老架构KS_FB_ProSample.c:415-420，只清当前用的Raw和人机值，Raw_1不动
    if (xFlag_HorEn == 0)
    {
        i_pstStParam_PDU_Up->iErr_H_Raw = 0;
        *i_piErr_H_ToHmi = 0;
    }
}


/**
 * @brief  飞点剔除处理（过滤异常误差值）
 * @param  全局参数+误差信息+剔除参数
 * @return 无
 * @note   对纵横向误差进行突变检测，标记异常飞点
 */
//static void KS_FB_DealFakePoint(StGlobalParam* i_pstStGlobalParam, ArcErrInf* pstArcErrInf_V, ArcErrInf* pstArcErrInf_H, StPickOutFakePoint* pstStPickOutFakePointIn, BYTE* o_pxFakeIsConfirmed_V, BYTE* o_pxFakeIsConfirmed_H)
//{
//	if (i_pstStGlobalParam == NULL || pstArcErrInf_V == NULL || pstArcErrInf_H == NULL || pstStPickOutFakePointIn == NULL || o_pxFakeIsConfirmed_V == NULL || o_pxFakeIsConfirmed_H == NULL)
//	{
//		return;
//	}
//
//	// 初始化飞点标志
//	*o_pxFakeIsConfirmed_V = 0;
//	*o_pxFakeIsConfirmed_H = 0;
//
//	// 配置飞点剔除阈值参数
//	pstStPickOutFakePointIn->i_iBoundaryError_0_01mm = 20;
//	pstStPickOutFakePointIn->i_iErrorLevel_0_01mm = 25;
//	pstStPickOutFakePointIn->i_iVariationVariationMin = 5;
//	pstStPickOutFakePointIn->i_iVariationVariationMax = 50;
//
//	// 纵向飞点检测
//	pstStPickOutFakePointIn->i_xIsValidError = (pstArcErrInf_V->iErrValue == ARC_ERR_LOST) ? 0 : 1;
//	pstStPickOutFakePointIn->i_iError_0_01mm = pstArcErrInf_V->iErrValue;
//	pstStPickOutFakePointIn->i_iVariationBaseValue = (i_pstStGlobalParam->byFakeThreshold_V == 0) ? 5 : (INT)i_pstStGlobalParam->byFakeThreshold_V;
//	KS_FB_PickOutFakePointV2_V(*pstStPickOutFakePointIn, o_pxFakeIsConfirmed_V);
//
//	// 横向飞点检测
//	pstStPickOutFakePointIn->i_xIsValidError = (pstArcErrInf_H->iErrValue == ARC_ERR_LOST) ? 0 : 1;
//	pstStPickOutFakePointIn->i_iError_0_01mm = pstArcErrInf_H->iErrValue;
//	pstStPickOutFakePointIn->i_iVariationBaseValue = (i_pstStGlobalParam->byFakeThreshold_H == 0) ? 5 : (INT)i_pstStGlobalParam->byFakeThreshold_H;
//	KS_FB_PickOutFakePointV2_H(*pstStPickOutFakePointIn, o_pxFakeIsConfirmed_H);
//}

// ===================== 全局核心结构体（误差计算上下文存储） =====================
ArcMarkParam g_stArcMarkParam;                  // 色标参数
ArcErrParam  g_stArcErrParam;                   // 误差参数
ArcMarkInf   g_stArcMarkInfCurV, g_stArcMarkInfFollowV, g_stArcMarkInfCurH, g_stArcMarkInfFollowH; // 色标信息
ArcErrInf    g_stArcErrInfV, g_stArcErrInfH;    // 纵横向误差信息
StPickOutFakePoint g_stStPickOutFakePointIn;    // 飞点剔除输入参数

/**
 * @brief  V2版精采样核心处理主函数
 * @param  i_pstStParam_PDU_Up: 上位机PDU上报数据结构体
 * @param  i_puiFineData1/i_puiFineData2: T1/T2精采样原始数据
 * @param  i_iFineSampleFlag: 精采样数据就绪标志
 * @param  i_pstStGlobalParam: 全局系统参数
 * @param  i_alrBase: 系统基线值
 * @param  o_aiError_V/o_aiError_H: 纵横向误差缓存数组(40点)
 * @param  aiFineSample_Data: 精采样输出数据
 * @param  i_pxOK_PosConfirmed: 单标记确认标志
 * @param  i_xOK_FromMaster: 主站确认标志
 * @param  o_alrThreshold/o_alrBase_Fs: 阈值/基线输出
 * @param  i_xFlag_SingleMode: 单模式标志
 * @param  i_byType_Device: 设备类型
 * @return 无
 */
void KS_FB_ProSample_V2(StParam_PDU_Up* i_pstStParam_PDU_Up, WORD* i_puiFineData1, WORD* i_puiFineData2, INT i_iFineSampleFlag, StGlobalParam* i_pstStGlobalParam, REAL i_alrBase[2], INT o_aiError_V[40], INT o_aiError_H[40], INT aiFineSample_Data[9], BYTE* i_pxOK_PosConfirmed, BYTE i_xOK_FromMaster, REAL o_alrThreshold[2], REAL o_alrBase_Fs[2], BYTE i_xFlag_SingleMode, BYTE i_byType_Device)
{
	int16_t iN;
	uint8_t byInclNegative10vSignal = 0;
	int16_t iErr_V_ToHmi = 0;
	int16_t iErr_H_ToHmi = 0;
	int16_t iGateWidthFinedPt;
//	BYTE xFakeIsConfirmed_V = 0;
//	BYTE xFakeIsConfirmed_H = 0;

	if (i_pstStParam_PDU_Up == NULL || i_pstStGlobalParam == NULL || i_alrBase == NULL || i_pxOK_PosConfirmed == NULL)
	{
		return;
	}

	if(i_iFineSampleFlag)//开始计算误差
	{
		//byInclNegative10vSignal = GetBit_DWORD(i_pstStGlobalParam->dwFlag_Ctl,9);//获取双极性开关标志
		byInclNegative10vSignal = GET_BIT32(i_pstStGlobalParam->dwFlag_Ctl, 9);
		if(byInclNegative10vSignal)												/* 处理±10V电眼信号 */
		{
			//这里应该用实际的采样总点数2025.11.15.091143
			iGateWidthFinedPt = i_pstStGlobalParam->iGateWidthFinePt_Act;
			KS_FB_DealBipolarSignal(i_puiFineData1, i_puiFineData2, iGateWidthFinedPt);
		}

		if(i_xFlag_SingleMode)//2022.5.17.152932
		{
			;//全部重新处理2024.8.17.152423|niu.j
		}
		else
		{
			//重新调用新的计算误差
			KSCalcArcErr_VH(
					i_puiFineData1,
					i_puiFineData2,
					i_pstStGlobalParam,
					i_alrBase,
					i_pxOK_PosConfirmed,
					i_xOK_FromMaster,
					i_byType_Device,
					&g_stArcMarkParam,
					&g_stArcMarkInfCurV,
					&g_stArcMarkInfFollowV,
					&g_stArcMarkInfCurH,
					&g_stArcMarkInfFollowH,
					&g_stArcErrParam,
					&g_stArcErrInfV,
					&g_stArcErrInfH);

			//写入到Global参数中
			KS_FB_UpdateAxisParam(
					i_pstStGlobalParam,
					&g_stArcErrParam,
					&g_stArcMarkInfCurV,
					&g_stArcMarkInfFollowV,
					&g_stArcErrInfV,
					&g_stArcErrInfH,
					i_puiFineData1,
					i_puiFineData2,
					o_alrThreshold,
					o_alrBase_Fs);

			// 获取色标宽度信息
			KS_FB_DealWaveWidth(
					i_pstStGlobalParam,
					&g_stArcErrParam,
					&g_stArcMarkInfCurV,
					&g_stArcMarkInfFollowV);

			//飞点剔除@火眼架构传输误差不经过飞点剔除链路，这里先注释
//			KS_FB_DealFakePoint(
//					i_pstStGlobalParam,
//					&g_stArcErrInfV,
//					&g_stArcErrInfH,
//					&g_stStPickOutFakePointIn,
//					&xFakeIsConfirmed_V,
//					&xFakeIsConfirmed_H);


			KS_FB_DealPduResult(
					i_pstStParam_PDU_Up,
					i_pstStGlobalParam,
					&g_stArcErrInfV,
					&g_stArcErrInfH,
					&iErr_V_ToHmi,
					&iErr_H_ToHmi);
		}

		if(*i_pxOK_PosConfirmed)
		{
			*i_pxOK_PosConfirmed = 0;//单标记误差清零

			if(i_pstStGlobalParam->byMarkArrangeModal==MARK_ARRANGE_OMK)//单标记方式下-误差确认按钮同时清零修正量
			{
				i_pstStGlobalParam->rAdjust_V = 0;
			}
		}

		//误差存储数据|2020.05.04.171602|niu.j///////////////////////////
		if (o_aiError_V != NULL && o_aiError_H != NULL)
		{
			for( iN=39; iN>=1; iN-- )//2022.3.21.110202更新为数组40
			{
				o_aiError_V[iN] = o_aiError_V[iN-1];
				o_aiError_H[iN] = o_aiError_H[iN-1];
			}
			o_aiError_V[0] = iErr_V_ToHmi;
			o_aiError_H[0] = iErr_H_ToHmi;
		}

		//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>end>>>>>>>>>>>>>>>>>>>>
		i_pstStParam_PDU_Up->byIDX_V = i_pstStParam_PDU_Up->byIDX_V + 1;
		i_pstStParam_PDU_Up->byIDX_H = i_pstStParam_PDU_Up->byIDX_H + 1;

		if (aiFineSample_Data != NULL)
		{
			aiFineSample_Data[0] = (iErr_V_ToHmi == ARC_ERR_LOST) ? -3 : 0;
			aiFineSample_Data[1] = (iErr_H_ToHmi == ARC_ERR_LOST) ? -3 : 0;
			aiFineSample_Data[2] = iErr_V_ToHmi;
			aiFineSample_Data[3] = iErr_H_ToHmi;
		}

		uiFSampleCount = uiFSampleCount + 1;//精采样计数值递增
		i_pstStGlobalParam->uiFSampleCounter = uiFSampleCount;//计圈@赋值到轴参数中|2023.09.19.163852
		i_pstStParam_PDU_Up->uiFSampleCounter = uiFSampleCount;
	}


}
