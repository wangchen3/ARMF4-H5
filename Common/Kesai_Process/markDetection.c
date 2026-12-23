/*
 * markDetection.c
 *
 *  Created on: Jan 9, 2026
 *      Author: 11744
 */
/******************************************************************************
 * 文件名: mark_detection_optimized.c
 * 描述: 修复和优化后的色标检测算法
 * 主要修复：
 * 1. 修复MATLAB接口模板创建中的单位转换
 * 2. 修复模板匹配中的逆序排列计算
 * 3. 优化状态机逻辑
 * 4. 添加更详细的调试信息
 ******************************************************************************/
#include "markDetection.h"
/* 导入保护(20261215): 总开关 MARK_FIND_NEW_ALGO 的默认值在改法版 markDetection.h 里, 上面 #include 之后还没有定义, 说明配的是旧 .h。
   这时往下编的话, 各处 #if MARK_FIND_NEW_ALGO 都按 0 处理, 不报错也不警告, 会悄悄编成老算法, 所以在这里直接报错; 工程选项里用 -D 定义过的不受影响 */
#ifndef MARK_FIND_NEW_ALGO
#error "MARK_FIND_NEW_ALGO 未定义: 本 markDetection.c 是改法版, 需要同时导入改法版 markDetection.h(总开关和子宏的默认值在那里)"
#endif
/* ================== 版本修改记录(old_v3,2026-08-17) ==================
 * old_v2的3处修改(滑窗float/簇评分平均分优先/初筛阈值固定0.3)之外,
 * 新增第4处修改——簇级三角标门控(见vGateClusterByTriangle):
 *   聚类完成后按分数次序遍历簇,选中第一个"预测三角标位置3×半径内
 *   存在实测信号且信号宽度≥模板宽度2/3"的簇作为最佳簇;
 *   修复混色场景:残留标图案分数更高但预测三角标处无信号,
 *   原逻辑直接取最高分簇导致锁定理论回退位置(实测:错误簇预测2593
 *   无信号,正确簇预测2119命中实测混色标2133);
 *   所有簇都不通过时保持原最佳簇,理论回退行为不变
 *   ("回退报失败"不在本版修改范围)。
 */
BYTE byErrCodeMsg;//当前程序运行错误码
// ================== 辅助函数 ==================
/**
 * @brief 安全的环形索引计算
 * @param nIdx 输入索引
 * @param nSize 环形大小
 * @return 规范化后的索引
 */
static inline short nSafeMod(short nIdx, short nSize)
{
    nIdx %= nSize;// 取模操作
    if (nIdx < 0)// 处理负数情况
        nIdx += nSize;
    return nIdx;// 返回规范化后的索引
}

/**
 * @brief 计算环形距离
 * @param nA 点A位置
 * @param nB 点B位置
 * @return 两点之间的最短环形距离
 */
static inline short nCircularDistance(short nA, short nB)
{
    short nDiff = (nA > nB) ? (nA - nB) : (nB - nA); // 计算绝对差值
    if (nDiff > MAX_ROUND_POINT / 2) // 如果差值超过一半，从另一侧计算距离
    {
        nDiff = MAX_ROUND_POINT - nDiff;// 计算环形另一侧的距离
    }
    return nDiff;// 返回最短距离
}

/**
 * @brief 毫米到像素转换
 * @param fMM 毫米值
 * @param fGirth 版周
 * @return 像素位置
 */
static inline short nMMtoPixel(float fMM, float fGirth)
{
    return (short)((fMM / fGirth) * MAX_ROUND_POINT + 0.5f);
}


/**
 * @brief 快速绝对值计算
 * @param nX 输入值
 * @return 绝对值
 */
static inline short nFastAbs(short nX)
{
    return (nX < 0) ? -nX : nX; // 如果是负数则取反
}

// ================== 初始化函数 ==================
/**
 * @brief 初始化状态机
 * @param pstStateMachine 状态机指针
 * @note 初始化状态机的所有成员变量
 */
void vInitStateMachine(SignalDetectorT *pstDetector) {
	SignalStateMachineT* pstStateMachine = &(pstDetector->stStateMachine);
	//SignalListT *pstSignalListT = &(pstDetector->stSignalList);
    pstStateMachine->eState = STATE_IDLE;
    pstStateMachine->nSignalStart = 0;
    pstStateMachine->nSignalEnd = 0;
    pstStateMachine->nSignalCenter = 0;
    pstStateMachine->nSignalWidth = 0;
    pstStateMachine->bSignalValid = 0;
    pstStateMachine->bySignalCount = 0;

    // 初始化信号幅值相关字段
    pstStateMachine->bySignalStartValue = 0;
    pstStateMachine->bySignalEndValue = 0;
    pstStateMachine->bySignalMinValue = 255;  // 初始化为最大值
    pstStateMachine->nSignalMinPos = 0;
    pstStateMachine->bySignalAmplitude = 0;

    // 初始化窗口统计
    pstStateMachine->unInnerWindowSum = 0;
    pstStateMachine->unOuterWindowSum = 0;
    pstStateMachine->unInnerWindowCount = 0;
    pstStateMachine->unOuterWindowCount = 0;
    memset(&pstDetector->stSignalList, 0, sizeof(SignalListT));
    pstDetector->stSignalList.byCount = 0;

 //   PRINT_DEBUG("状态机初始化完成\n");
}


/**
 * @brief 从状态机统计信息计算信号有效幅值
 * @param pstStateMachine 状态机指针
 * @return 有效幅值
 * @note 计算公式：(起点值 + 终点值)/2 - 最小值
 */
static inline unsigned char nCalculateAmplitudeFromStats(const SignalStateMachineT* pstStateMachine) {
    if (pstStateMachine->nSignalWidth == 0) return 0;

    // 计算起点和终点的平均值
    short byAvg = (pstStateMachine->bySignalStartValue + pstStateMachine->bySignalEndValue) / 2;

    // 计算有效幅值 = 平均值 - 最小值
    unsigned char byAmplitude = ABS((short)byAvg - (short)pstStateMachine->bySignalMinValue);

    // 确保幅值为非负
    if (byAmplitude < 0) byAmplitude = 0;

    return byAmplitude;
}

/**
 * @brief 结束当前信号
 * @param pstStateMachine 状态机指针
 * @param nEndPosition 信号结束位置
 * @param byEndValue 信号结束值
 * @param nMinWidth 最小信号宽度
 * @param nMaxWidth 最大信号宽度
 */
void vEndCurrentSignal(SignalStateMachineT* pstStateMachine, short nEndPosition,
                       unsigned char byEndValue, short nMinWidth, short nMaxWidth) {
    pstStateMachine->nSignalEnd = nEndPosition - 1;  // 记录信号结束位置
    pstStateMachine->bySignalEndValue = byEndValue;  // 记录结束前一个点的值

    if (pstStateMachine->nSignalWidth >= nMinWidth &&
        pstStateMachine->nSignalWidth <= nMaxWidth) {  // 检查宽度是否有效
        pstStateMachine->nSignalCenter = (pstStateMachine->nSignalStart + pstStateMachine->nSignalEnd) / 2;  // 计算信号中心
        pstStateMachine->bSignalValid = 1;  // 标记为有效信号

        // 计算信号有效幅值
        pstStateMachine->bySignalAmplitude = nCalculateAmplitudeFromStats(pstStateMachine);

//        PRINT_DEBUG("位置%d: 信号结束，宽度=%d，中心=%d，最小值=%d@%d，幅值=%d，有效\n",
//                    nEndPosition, pstStateMachine->nSignalWidth,
//                    pstStateMachine->nSignalCenter,
//                    pstStateMachine->bySignalMinValue,
//                    pstStateMachine->nSignalMinPos,
//                    pstStateMachine->bySignalAmplitude);
    } else {  // 如果宽度无效
        pstStateMachine->bSignalValid = 0;  // 标记为无效信号
//        PRINT_DEBUG("位置%d: 信号结束，宽度=%d，无效\n",
//                    nEndPosition, pstStateMachine->nSignalWidth);
    }

    pstStateMachine->eState = STATE_SIGNAL_END;  // 转移到信号结束状态
}

/**
 * @brief 强制结束当前信号（用于循环结束时）
 * @param pstStateMachine 状态机指针
 * @param nCurrentPosition 当前位置
 * @param nMinWidth 最小信号宽度
 * @param nMaxWidth 最大信号宽度
 */
void vForceEndCurrentSignal(SignalStateMachineT* pstStateMachine, short nCurrentPosition,
                            short nMinWidth, short nMaxWidth) {
    if (pstStateMachine->eState == STATE_IN_SIGNAL) {
        // 使用当前值作为结束值
        unsigned char byEndValue = pstStateMachine->bySignalEndValue;

//        PRINT_DEBUG("循环结束前强制结束信号，当前位置=%d，信号宽度=%d\n",
//                   nCurrentPosition, pstStateMachine->nSignalWidth);

        vEndCurrentSignal(pstStateMachine, nCurrentPosition + 1, byEndValue, nMinWidth, nMaxWidth);
    }
}



// ================== 状态机处理 ==================
/**
 * @brief 状态机处理单个采样点
 * @param pstStateMachine 状态机指针
 * @param bySample 当前采样值
 * @param byPreSignalData 前一个采样值
 * @param bIsSignal 是否为信号
 * @param nPosition 当前位置
 * @param nMinWidth 最小信号宽度
 * @param nMaxWidth 最大信号宽度
 * @param nMaxGap 最大信号间隔
 *  @param xFlag_SlaveUseCmm_Pro pro为反极性做幅值的处理
 *
 */
void vProcessSample(SignalStateMachineT* pstStateMachine, unsigned char bySample, unsigned char byPreSignalData,
                    unsigned char bIsSignal, short nPosition,
                    short nMinWidth, short nMaxWidth, short nMaxGap,unsigned char xFlag_SlaveUseCmm_Pro,unsigned char xInclNegative10vSignal) {

	if (xInclNegative10vSignal) //双极性
	{
		bySample = RSDATADEAL(bySample);
		byPreSignalData = RSDATADEAL(byPreSignalData);
	}
	else //单极性
	{//不做处理

	}
    switch (pstStateMachine->eState) {
        case STATE_IDLE:  // 空闲状态
            if (bIsSignal) {  // 如果当前点是信号
                pstStateMachine->eState = STATE_IN_SIGNAL;  // 进入信号状态
                pstStateMachine->nSignalStart = nPosition;  // 记录信号起始位置
                pstStateMachine->nSignalWidth = 1;  // 信号宽度初始化为1
                pstStateMachine->bSignalValid = 0;  // 信号有效性初始化为0

                // 初始化信号统计
                pstStateMachine->bySignalStartValue = bySample;  // 记录起始点值
                pstStateMachine->bySignalMinValue = bySample;    // 初始化最小值为起始点值
                pstStateMachine->nSignalMinPos = nPosition;     // 最小值位置

    //            PRINT_DEBUG("位置%d: 进入信号状态，起始位置=%d，起始值=%d\n",
    //                       nPosition, nPosition, bySample);
            } else {  // 如果当前点是背景


                if (nPosition - pstStateMachine->nSignalEnd > nMaxGap) {  // 如果间隙太长
                    pstStateMachine->bySignalCount = 0;  // 重置信号计数
                }
            }
            break;

        case STATE_IN_SIGNAL:  // 在信号中状态
            if (bIsSignal)
            {  // 如果当前点仍然是信号
                pstStateMachine->nSignalWidth++;  // 信号宽度增加

                // 更新信号最小值
                if(xFlag_SlaveUseCmm_Pro)
				{
  				  if (bySample > pstStateMachine->bySignalMinValue) {
  						pstStateMachine->bySignalMinValue = bySample;
  						pstStateMachine->nSignalMinPos = nPosition;
  				  }
				}
                else
                {
				  if (bySample < pstStateMachine->bySignalMinValue) {
						pstStateMachine->bySignalMinValue = bySample;
						pstStateMachine->nSignalMinPos = nPosition;
				  }

//                    PRINT_DEBUG("位置%d: 更新信号最小值=%d\n",
//                               nPosition, bySample);
                }
            }else {  // 如果信号结束
            	vEndCurrentSignal(pstStateMachine, nPosition, byPreSignalData, nMinWidth, nMaxWidth);
            }
            break;

        case STATE_SIGNAL_END:  // 信号结束状态
            if (bIsSignal) {  // 如果立即开始新信号
                pstStateMachine->eState = STATE_IN_SIGNAL;  // 进入信号状态
                pstStateMachine->nSignalStart = nPosition;  // 记录新信号起始位置
                pstStateMachine->nSignalWidth = 1;  // 信号宽度初始化为1
                pstStateMachine->bSignalValid = 0;  // 信号有效性初始化为0

                // 重置信号统计
                pstStateMachine->bySignalStartValue = bySample;  // 记录起始点值
                pstStateMachine->bySignalMinValue = bySample;    // 初始化最小值为起始点值
                pstStateMachine->nSignalMinPos = nPosition;     // 最小值位置

               // PRINT_DEBUG("位置%d: 立即开始新信号\n", nPosition);
            } else {  // 如果没有立即开始新信号
                pstStateMachine->eState = STATE_IN_GAP;  // 进入间隙状态
            }
            break;

        case STATE_IN_GAP:  // 在间隙中状态
            if (bIsSignal) {  // 如果开始新信号
                pstStateMachine->eState = STATE_IN_SIGNAL;  // 进入信号状态
                pstStateMachine->nSignalStart = nPosition;  // 记录信号起始位置
                pstStateMachine->nSignalWidth = 1;  // 信号宽度初始化为1
                pstStateMachine->bSignalValid = 0;  // 信号有效性初始化为0

                // 重置信号统计
                pstStateMachine->bySignalStartValue = bySample;  // 记录起始点值
                pstStateMachine->bySignalMinValue = bySample;    // 初始化最小值为起始点值
                pstStateMachine->nSignalMinPos = nPosition;     // 最小值位置

                //PRINT_DEBUG("位置%d: 间隙后开始新信号\n", nPosition);
            } else if (nPosition - pstStateMachine->nSignalEnd > nMaxGap) {  // 如果间隙太长
                pstStateMachine->eState = STATE_IDLE;  // 回到空闲状态
                //PRINT_DEBUG("位置%d: 间隙过长，返回空闲状态\n", nPosition);
            }
            break;
    }

}

/**
 * @brief 内外滑窗二值化处理
 * @param pstDetector 检测器指针
 * @param pabyData 图像数据
 * @param nPosition 当前位置
 * @param xFlag_SlaveUseCmm_Pro Pro 信号为反极性做特殊处理
 * @param bUpdateWindows 是否更新窗口统计
 * @return 是否为信号
 * @note 比较内部窗口均值与外部窗口均值
 */
unsigned char bDualWindowBinarization(SignalDetectorT *pstDetector,
                                      const unsigned char *pabyData,
                                      short nPosition,
									  unsigned char xFlag_SlaveUseCmm_Pro,
									  unsigned char xInclNegative10vSignal,
                                      unsigned char bUpdateWindows)
{
    SignalStateMachineT *pstStateMachine = &pstDetector->stStateMachine;

    // 计算内外窗口半径
    short nInnerRadius = (pstDetector->nInnerWindowSize - 1) / 2;
    short nOuterRadius = (pstDetector->nOuterWindowSize - 1) / 2;

    if (xInclNegative10vSignal)//双极性
    {
	  // 如果是第一个点，需要初始化窗口统计
		if (nPosition == 0)
		{
			pstStateMachine->unInnerWindowSum = 0;
			pstStateMachine->unOuterWindowSum = 0;
			pstStateMachine->unInnerWindowCount = 0;
			pstStateMachine->unOuterWindowCount = 0;

			// 初始化内部窗口
			for (short j = -nInnerRadius; j <= nInnerRadius; j++)
			{
				short nOffset = nPosition + j;
				short nCyclicIdx = (nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				pstStateMachine->unInnerWindowSum += RSDATADEAL(pabyData[nCyclicIdx]);
				pstStateMachine->unInnerWindowCount++;
			}

			// 初始化外部窗口
			for (short j = -nOuterRadius; j <= nOuterRadius; j++)
			{
				short nOffset = nPosition + j;
				short nCyclicIdx = (nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				pstStateMachine->unOuterWindowSum += RSDATADEAL(pabyData[nCyclicIdx]);
				pstStateMachine->unOuterWindowCount++;
			}
		}
		else if (bUpdateWindows)
		{
			// 更新内部窗口
			short nHeadOffset = nPosition - nInnerRadius - 1;
			short nHeadIdx = (nHeadOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
			short nTailOffset = nPosition + nInnerRadius;
			short nTailIdx = (nTailOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

			pstStateMachine->unInnerWindowSum -= RSDATADEAL(pabyData[nHeadIdx]);
			pstStateMachine->unInnerWindowSum += RSDATADEAL(pabyData[nTailIdx]);

			// 更新外部窗口
			nHeadOffset = nPosition - nOuterRadius - 1;
			nHeadIdx = (nHeadOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
			nTailOffset = nPosition + nOuterRadius;
			nTailIdx = (nTailOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

			pstStateMachine->unOuterWindowSum -= RSDATADEAL(pabyData[nHeadIdx]);
			pstStateMachine->unOuterWindowSum += RSDATADEAL(pabyData[nTailIdx]);
		}

    }
    else//单极性
    {
	  // 如果是第一个点，需要初始化窗口统计
		if (nPosition == 0)
		{
			pstStateMachine->unInnerWindowSum = 0;
			pstStateMachine->unOuterWindowSum = 0;
			pstStateMachine->unInnerWindowCount = 0;
			pstStateMachine->unOuterWindowCount = 0;

			// 初始化内部窗口
			for (short j = -nInnerRadius; j <= nInnerRadius; j++)
			{
				short nOffset = nPosition + j;
				short nCyclicIdx = (nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				pstStateMachine->unInnerWindowSum += pabyData[nCyclicIdx];
				pstStateMachine->unInnerWindowCount++;
			}

			// 初始化外部窗口
			for (short j = -nOuterRadius; j <= nOuterRadius; j++)
			{
				short nOffset = nPosition + j;
				short nCyclicIdx = (nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				pstStateMachine->unOuterWindowSum += pabyData[nCyclicIdx];
				pstStateMachine->unOuterWindowCount++;
			}
		}
		else if (bUpdateWindows)
		{
			// 更新内部窗口
			short nHeadOffset = nPosition - nInnerRadius - 1;
			short nHeadIdx = (nHeadOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
			short nTailOffset = nPosition + nInnerRadius;
			short nTailIdx = (nTailOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

			pstStateMachine->unInnerWindowSum -= pabyData[nHeadIdx];
			pstStateMachine->unInnerWindowSum += pabyData[nTailIdx];

			// 更新外部窗口
			nHeadOffset = nPosition - nOuterRadius - 1;
			nHeadIdx = (nHeadOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
			nTailOffset = nPosition + nOuterRadius;
			nTailIdx = (nTailOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

			pstStateMachine->unOuterWindowSum -= pabyData[nHeadIdx];
			pstStateMachine->unOuterWindowSum += pabyData[nTailIdx];
		}
    }

    // 计算内外窗口均值
    // 2026-08-17(old_v2): double改为float——F407硬件FPU仅支持单精度,
    // double会触发软浮点拖慢滑窗主循环,纯性能修复不改行为
    float fInnerMean = 0.0f;
    float fOuterMean = 0.0f;

    if (pstStateMachine->unInnerWindowCount > 0)
    {
        fInnerMean = (float)pstStateMachine->unInnerWindowSum / pstStateMachine->unInnerWindowCount;
    }

    if (pstStateMachine->unOuterWindowCount > 0)
    {
        fOuterMean = (float)pstStateMachine->unOuterWindowSum / pstStateMachine->unOuterWindowCount;
    }

    // 判断条件：内部窗口均值 < 外部窗口均值 - 偏移
    unsigned char bIsSignal = 0;
    if(xFlag_SlaveUseCmm_Pro)
    {
		if (fInnerMean > (fOuterMean + pstDetector->cMeanOffset))
		{
			bIsSignal = 1;
		}
    }
    else
    {
		if (fInnerMean < (fOuterMean - pstDetector->cMeanOffset))
		{
			bIsSignal = 1;
		}
    }

    return bIsSignal;
}


/**
 * @brief 内外滑窗处理信号帧
 * @param pstDetector 检测器指针
 * @param pabyData 图像数据
 */
void vProcessDualWindowFrame(SignalDetectorT *pstDetector, const unsigned char *pabyData ,unsigned char xFlag_SlaveUseCmm_Pro,unsigned char xInclNegative10vSignal)
{
    SignalStateMachineT *pstStateMachine = &pstDetector->stStateMachine;
    SignalListT *pstSignalList = &pstDetector->stSignalList;

    pstSignalList->byCount = 0;
    //PRINT_INFO("开始内外滑窗处理，内窗=%d, 外窗=%d\n",
    //           pstDetector->nInnerWindowSize, pstDetector->nOuterWindowSize);
   // unsigned char *pabyDataTemp;
    for (short nIdx = 0; nIdx < MAX_ROUND_POINT; nIdx++)
    {
        // 1. 使用内外滑窗进行二值化
        unsigned char bIsSignal = bDualWindowBinarization(pstDetector, pabyData, nIdx, xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal,1);

        // 2. 更新背景统计（仅针对非信号点）
         unsigned char byPreSignalData;
         if (nIdx == 0)
         {
            byPreSignalData = pabyData[MAX_ROUND_POINT-1];
         }
         else
         {
            byPreSignalData = pabyData[nIdx-1];
         }
        // 3. 状态机处理
        vProcessSample(pstStateMachine, pabyData[nIdx], byPreSignalData, bIsSignal, nIdx,
                       pstDetector->nMinWidth, pstDetector->nMaxWidth, pstDetector->nMaxGap, xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);

        // 4. 保存有效信号
        if (pstStateMachine->bSignalValid && pstSignalList->byCount < MAX_SIGNALS)
        {
            SignalInfoT *pstSignal = &pstSignalList->astSignals[pstSignalList->byCount];

            pstSignal->nStart = pstStateMachine->nSignalStart;
            pstSignal->nEnd = pstStateMachine->nSignalEnd;
            pstSignal->nCenter = pstStateMachine->nSignalCenter;
            pstSignal->nWidth = pstStateMachine->nSignalWidth;
            pstSignal->nRadius = pstStateMachine->nSignalWidth / 2;
            pstSignal->bySignalMinValue =pstStateMachine->bySignalMinValue;
            pstSignal->nSignalMinValueId = pstStateMachine->nSignalMinPos;
            pstSignal->bValid = 1;

             // 5. 从状态机获取计算好的幅值
            pstSignal->byAmplitude = pstStateMachine->nSignalMinPos;

//            PRINT_DEBUG("检测到信号%d: 中心=%d, 宽度=%d, 幅值=%d\n",
//                        pstSignalList->byCount, pstSignal->nCenter,
//                        pstSignal->nWidth, pstSignal->byAmplitude);

            pstSignalList->byCount++;
            pstStateMachine->bSignalValid = 0;
        }
    }
    // 6. 循环结束后检查是否有未结束的信号
   // 如果循环结束时仍然在信号中，强制结束信号
   vForceEndCurrentSignal(pstStateMachine, MAX_ROUND_POINT - 1,
                         pstDetector->nMinWidth, pstDetector->nMaxWidth);

   // 7. 再次检查是否有有效信号需要保存（处理循环结束时强制结束的信号）
   if (pstStateMachine->bSignalValid && pstSignalList->byCount < MAX_SIGNALS)
   {
       SignalInfoT *pstSignal = &pstSignalList->astSignals[pstSignalList->byCount];

       pstSignal->nStart = pstStateMachine->nSignalStart;
       pstSignal->nEnd = pstStateMachine->nSignalEnd;
       pstSignal->nCenter = pstStateMachine->nSignalCenter;
       pstSignal->nWidth = pstStateMachine->nSignalWidth;
       pstSignal->nRadius = pstStateMachine->nSignalWidth / 2;
       pstSignal->bValid = 1;
       pstSignal->byAmplitude = pstStateMachine->nSignalMinPos;
//       PRINT_DEBUG("循环结束后检测到信号%d: 中心=%d, 宽度=%d, 幅值=%d\n",
//                  pstSignalList->byCount, pstSignal->nCenter,
//                  pstSignal->nWidth, pstSignal->byAmplitude);
       pstSignalList->byCount++;
       pstStateMachine->bSignalValid = 0;
   }

  //  PRINT_INFO("内外滑窗处理完成: 检测到%d个信号",
  //             pstSignalList->byCount);
	// 打印所有找到信号的详细信息
	// vPrintAllSignalInfoEnhanced(pstSignalList, pabyData);
}

/**
 * @brief 初始化内外滑窗检测器
 * @param pstDetector 检测器指针
 * @param fGirth 版周
 * @param cMeanOffset 均值偏移
 * @param nMinWidth 最小宽度
 * @param nMaxWidth 最大宽度
 * @param nMaxGap 最大间隔
 */
void vInitDualWindowDetector(SignalDetectorT *pstDetector,
                             float fGirth, char cMeanOffset,
                             short nMinWidth, short nMaxWidth, short nMaxGap)
{
    pstDetector->fGirth = fGirth;
    pstDetector->cMeanOffset = cMeanOffset;
    pstDetector->nMinWidth = nMinWidth;
    pstDetector->nMaxWidth = nMaxWidth;
    pstDetector->nMaxGap = nMaxGap;
    pstDetector->bNeedRecalc = 0;
    pstDetector->dBackgroundStd = 0.0;
    pstDetector->stSignalList.byCount = 0;

    float maxSingalWidth=7;
    float SpotWidth=pstDetector->rSpotWidth;
    float outerCoff=pstDetector->rOuterCoff;
    float innerCoff=pstDetector->rInnerCoff;

    // 根据版周计算窗口大小
    // 内部窗口：约2mm对应的像素
    short nInnerSize = (short)(SpotWidth* innerCoff / fGirth * MAX_ROUND_POINT + 0.5f);
    // if (nInnerSize < 3)
    //     nInnerSize = 3;
    // if (nInnerSize > 6)
    //     nInnerSize = 6;
     if (nInnerSize % 2 == 0)
         nInnerSize++;

    // 外部窗口：约20mm对应的像素
    short nOuterSize = (short)((SpotWidth+maxSingalWidth)* outerCoff / fGirth * MAX_ROUND_POINT + 0.5f);
    // if (nOuterSize < 40)
    //     nOuterSize = 40;
    // if (nOuterSize > 267)
    //     nOuterSize = 267;
     if (nOuterSize % 2 == 0)
         nOuterSize++;
    // nInnerSize=5;
    // nOuterSize=99;
    pstDetector->nInnerWindowSize = nInnerSize;
    pstDetector->nOuterWindowSize = nOuterSize;
    for (int nIdx = 0; nIdx < REPEAT_SEARCH_ROUNDS; nIdx++)
    {
       pstDetector->anCurLabelPosTemp[nIdx] = -1;
       pstDetector->anPreLabelPosTemp[nIdx] = -1;
    }
//    PRINT_INFO("内外滑窗检测器初始化: 内窗=%d, 外窗=%d, 偏移=%d\n",
//                nInnerSize, nOuterSize, cMeanOffset);

}



// ================== 标记模板实现 ==================
/**
 * @brief 初始化标记模板
 * @param pstTemplate 模板指针
 * @param byMarkType 标记类型
 * @param byColorId 颜色ID
 * @param fSimilarityThreshold 相似度阈值
 */
void vInitMarkTemplate(MarkTemplateT *pstTemplate,
                       unsigned char byMarkType, unsigned char byColorId,
                       float fSimilarityThreshold)
{
    pstTemplate->byMarkType = byMarkType;
    pstTemplate->byColorId = byColorId;
    pstTemplate->fSimilarityThreshold = fSimilarityThreshold;
    pstTemplate->bySignalCount = 0;
    pstTemplate->nTotalWidth = 0;
    pstTemplate->cFound = 0;

    for (int nIdx = 0; nIdx < MARKTEMP_COUNT; nIdx++)
    {
        //pstTemplate->achMarkIds[nIdx] = -1;
        pstTemplate->anLabelPos[nIdx] = -1;
        pstTemplate->anLabelRadius[nIdx] = -1;
    }

//    PRINT_INFO("标记模板初始化: 类型=%d, 颜色ID=%d, 相似度阈值=%.2f\n",
//               byMarkType, byColorId, fSimilarityThreshold);
}

/**
 * @brief 添加模板信号
 * @param pstTemplate 模板指针
 * @param nStart 起始位置
 * @param nEnd 结束位置
 * @param byPercentage 百分比
 * @return 成功返回1，失败返回0
 */
unsigned char bAddTemplateSignal(MarkTemplateT *pstTemplate,
        						 short iModeMidPoint, short byModeRadius,
                                 unsigned char byPercentage,
                                 unsigned char byAmendmentTemp)
{
    if (pstTemplate->bySignalCount >= MAX_SIGNALS)
    {
        //PRINT_ERROR("无法添加模板信号: 已达到最大信号数%d\n", MAX_SIGNALS);
        byErrCodeMsg = 10;
        return 0;
    }

    unsigned char byIdx = pstTemplate->bySignalCount;
    //    short nCenter = (nStart + nEnd + byAmendmentTemp) / 2;
    //    short nRadius = (nEnd + byAmendmentTemp - nStart) / 2;
	short nCenter = iModeMidPoint;
	short nRadius = byModeRadius;

    pstTemplate->anMidPoints[byIdx] = nCenter;
    pstTemplate->anRadii[byIdx] = nRadius;
    pstTemplate->abyPercentages[byIdx] = byPercentage;
    pstTemplate->nTotalWidth += (2 * nRadius + 1) * byPercentage / 100;

    pstTemplate->bySignalCount++;

//    PRINT_DEBUG("添加模板信号%d: 起始=%d, 结束=%d, 中心=%d, 半径=%d, 百分比=%d, 修正量=%d \n",
//               byIdx, nStart, nEnd, nCenter, nRadius, byPercentage,byAmendmentTemp);
    return 1;
}

/**
 * @brief 预计算相对位置
 * @param pstTemplate 模板指针
 */
void vPrecomputeRelativePositions(MarkTemplateT *pstTemplate)
{
    if (pstTemplate->bySignalCount == 0)
    {
        byErrCodeMsg=11;//模板中没有信号
        //PRINT_WARNING("模板中没有信号，无法计算相对位置\n");
        return;
    }

    short nBase = pstTemplate->anMidPoints[0];
    for (unsigned char byIdx = 0; byIdx < pstTemplate->bySignalCount; byIdx++)
    {
        pstTemplate->anRelativePos[byIdx] = pstTemplate->anMidPoints[byIdx] - nBase;
        //PRINT_DEBUG("信号%d的相对位置: %d\n", byIdx, pstTemplate->anRelativePos[byIdx]);
    }

    //PRINT_INFO("相对位置预计算完成，基准信号位置=%d\n", nBase);
}


/**
 * @brief 初始化轻量级DBSCAN
 * @param pstDbscan DBSCAN指针
 */
void vInitLightDbscan(float fGirth,  LightDbscanT* pstDbscan) {
    pstDbscan->byNodeCount = 0;
    pstDbscan->byClusterCount = 0;
    pstDbscan->byBestCluster = 0;

    pstDbscan->nClusterRadiusPoint=(short)((CLUSTER_RADIUSMM / fGirth)*MAX_ROUND_POINT);
    if (pstDbscan->nClusterRadiusPoint >=30) {
    	pstDbscan->nClusterRadiusPoint=30;
    }
    else if (pstDbscan->nClusterRadiusPoint <=10){
    	pstDbscan->nClusterRadiusPoint=10;
    }
    // 初始化所有节点
    for (unsigned char byIdx = 0; byIdx < MAX_SIGNALS; byIdx++) {
        pstDbscan->astNodes[byIdx].bCore = 0;
        pstDbscan->astNodes[byIdx].bVisited = 0;
        pstDbscan->astNodes[byIdx].byCluster = 0;
    }

    // 初始化簇统计信息
    for (unsigned char byClusterIdx = 0; byClusterIdx < MAX_CLUSTERS; byClusterIdx++) {
        pstDbscan->astClusterStats[byClusterIdx].bySize = 0;
    }
    //PRINT_DEBUG("轻量级DBSCAN初始化完成\n");
}


/**
 * @brief 添加点到轻量级DBSCAN
 * @param pstDbscan DBSCAN指针
 * @param nPoint 点位置
 * @param fScore 匹配分数
 * @return 添加成功返回1，否则返回0
 */
unsigned char bAddPointToLightDbscan(LightDbscanT* pstDbscan, short nPoint, float fScore) {
    if (pstDbscan->byNodeCount >= MAX_SIGNALS) {
//        PRINT_WARNING("DBSCAN点数量超过最大值%d\n", MAX_SIGNALS);
        byErrCodeMsg = 13;  // DBSCAN点数量超过最大值
        return 0;
    }

    LightDbscanNodeT* pstNode = &pstDbscan->astNodes[pstDbscan->byNodeCount];
    pstNode->nPoint = nPoint;
    pstNode->fScore = fScore;
    pstNode->bCore = 0;
    pstNode->bVisited = 0;
    pstNode->byCluster = 0;

    pstDbscan->byNodeCount++;

//    PRINT_DEBUG("添加DBSCAN点%d: 位置=%d, 分数=%.3f\n",
//                pstDbscan->byNodeCount, nPoint, fScore);

    return 1;
}


/**
 * @brief 简化环形中心计算（无三角函数）
 * @param pabyPoints 点位置数组
 * @param byCount 点数量
 * @return 环形中心位置
 */
static short nCalculateSimpleRingCenter(const short* pabyPoints, unsigned char byCount) {
    if (byCount == 0) {
        return 0;
    }

    if (byCount == 1) {
        return pabyPoints[0];
    }

    // 方法：找到簇中所有点，选择一个点作为参考
    // 将所有点调整到参考点周围（不超过半圆）

    // 1. 找到簇中最小点
    short nMin = pabyPoints[0];
    for (unsigned char byIdx = 1; byIdx < byCount; byIdx++) {
        if (pabyPoints[byIdx] < nMin) {
            nMin = pabyPoints[byIdx];
        }
    }

    // 2. 将所有点调整到最小点周围
    int nAdjustedSum = 0;
    for (unsigned char byIdx = 0; byIdx < byCount; byIdx++) {
        short nPoint = pabyPoints[byIdx];

        // 如果点在最小点之前（环形意义上），调整到后面
        // 例如：最小点是4，点3990应该被看作-10
        if (nPoint - nMin > MAX_ROUND_POINT / 2) {
            nPoint -= MAX_ROUND_POINT;
        } else if (nMin - nPoint > MAX_ROUND_POINT / 2) {
            nPoint += MAX_ROUND_POINT;
        }

        nAdjustedSum += nPoint;
    }

    // 3. 计算平均值
    short nCenter = (short)(nAdjustedSum / byCount);

    // 4. 将结果调整回[0, MAX_ROUND_POINT-1]范围
    while (nCenter < 0) nCenter += MAX_ROUND_POINT;
    while (nCenter >= MAX_ROUND_POINT) nCenter -= MAX_ROUND_POINT;

    return nCenter;
}


/**
 * @brief 执行轻量级DBSCAN聚类
 * @param pstDbscan DBSCAN指针
 * @note 只在节点中标记簇ID，不存储簇成员数组
 */
void vPerformLightDbscanClustering(LightDbscanT* pstDbscan) {
    if (pstDbscan->byNodeCount < 2) {
//        PRINT_DEBUG("DBSCAN节点数=%d，无法聚类\n", pstDbscan->byNodeCount);
        return;
    }

    // 第一步：识别所有核心点
    for (unsigned char byIdx = 0; byIdx < pstDbscan->byNodeCount; byIdx++) {
        unsigned char byNeighborCount = 0;

        for (unsigned char byJdx = 0; byJdx < pstDbscan->byNodeCount; byJdx++) {
            if (byIdx == byJdx) continue;

            if (nCircularDistance(pstDbscan->astNodes[byIdx].nPoint,
                                 pstDbscan->astNodes[byJdx].nPoint) <= pstDbscan->nClusterRadiusPoint) {
                byNeighborCount++;
                if (byNeighborCount >= MIN_NEIGHBORS) {
                    pstDbscan->astNodes[byIdx].bCore = 1;
                    break;
                }
            }
        }
    }

    // 第二步：扩展簇，只在节点中标记簇ID
    unsigned char byNextClusterId = 1;  // 簇ID从1开始，0表示噪声点
    unsigned char abyQueue[MAX_SIGNALS];
    unsigned char byQueueFront, byQueueRear;
    // 临时数组，用于收集簇中点位置和分数
	short anClusterPoints[MAX_SIGNALS];
	float afClusterScores[MAX_SIGNALS];

    for (unsigned char byStartIdx = 0; byStartIdx < pstDbscan->byNodeCount; byStartIdx++) {
        // 跳过已访问的点或非核心点
        if (pstDbscan->astNodes[byStartIdx].bVisited ||
            !pstDbscan->astNodes[byStartIdx].bCore) {
            continue;
        }

        // 检查簇数量限制
        if (byNextClusterId > MAX_CLUSTERS) {
            //PRINT_WARNING("已达到最大簇数%d，无法创建新簇\n", MAX_CLUSTERS);
            break;
        }

        // 当前簇ID
        unsigned char byCurrentClusterId = byNextClusterId;
        byNextClusterId++;
        pstDbscan->byClusterCount = byCurrentClusterId;

        // 初始化簇统计
        unsigned char byClusterIdx = byCurrentClusterId - 1;
        pstDbscan->astClusterStats[byClusterIdx].bySize = 0;

        // 重置临时数组
        unsigned char byTempCount = 0;

        // 初始化队列
        byQueueFront = 0;
        byQueueRear = 0;

        // 将起始节点加入队列
        abyQueue[byQueueRear++] = byStartIdx;
        pstDbscan->astNodes[byStartIdx].bVisited = 1;
        pstDbscan->astNodes[byStartIdx].byCluster = byCurrentClusterId;

        // 添加到临时数组
		anClusterPoints[byTempCount] = pstDbscan->astNodes[byStartIdx].nPoint;
		afClusterScores[byTempCount] = pstDbscan->astNodes[byStartIdx].fScore;
		byTempCount++;

//        PRINT_INFO("开始簇%d(簇ID=%d)，起始节点=%d[位置=%d]\n",
//                   byClusterIdx, byCurrentClusterId, byStartIdx, pstDbscan->astNodes[byStartIdx].nPoint);

        // 扩展簇
        while (byQueueFront < byQueueRear) {
            unsigned char byCurrentNode = abyQueue[byQueueFront++];

            // 查找当前节点的邻居
            for (unsigned char byNeighborIdx = 0; byNeighborIdx < pstDbscan->byNodeCount; byNeighborIdx++) {
                if (byNeighborIdx == byCurrentNode) continue;
                if (pstDbscan->astNodes[byNeighborIdx].bVisited) continue;

                // 检查距离
                if (nCircularDistance(pstDbscan->astNodes[byCurrentNode].nPoint,
                                     pstDbscan->astNodes[byNeighborIdx].nPoint) <= pstDbscan->nClusterRadiusPoint) {
                    // 标记为已访问
                    pstDbscan->astNodes[byNeighborIdx].bVisited = 1;
                    pstDbscan->astNodes[byNeighborIdx].byCluster = byCurrentClusterId;

                    // 添加到临时数组
					if (byTempCount < MAX_SIGNALS) {
						anClusterPoints[byTempCount] = pstDbscan->astNodes[byNeighborIdx].nPoint;
						afClusterScores[byTempCount] = pstDbscan->astNodes[byNeighborIdx].fScore;
						byTempCount++;
					}

//                    #if DBSCAN_DEBUG_LEVEL >= 3
//                    PRINT_DEBUG("  将节点%d[位置=%d]添加到簇%d\n",
//                               byNeighborIdx, pstDbscan->astNodes[byNeighborIdx].nPoint, byCurrentClusterId);
//                    #endif

                    // 如果是核心点，加入队列继续扩展
                    if (pstDbscan->astNodes[byNeighborIdx].bCore) {
                        if (byQueueRear < MAX_SIGNALS) {
                            abyQueue[byQueueRear++] = byNeighborIdx;
                        } else {
//                            PRINT_WARNING("队列已满，无法添加核心节点%d\n", byNeighborIdx);
                        }
                    }
                }
            }
        }
        // 计算簇统计信息
		pstDbscan->astClusterStats[byClusterIdx].bySize = byTempCount;

		// 计算总分数和平均分数
		float fTotalScore = 0.0f;
		for (unsigned char byIdx = 0; byIdx < byTempCount; byIdx++) {
			fTotalScore += afClusterScores[byIdx];
		}
		pstDbscan->astClusterStats[byClusterIdx].fAverageScore =
			(byTempCount > 0) ? fTotalScore / byTempCount : 0.0f;

		// 计算簇的中心点（考虑环形特性）
		if (byTempCount > 0) {
			// 方法1: 使用加权中心
			pstDbscan->astClusterStats[byClusterIdx].nCenter =
					nCalculateSimpleRingCenter(anClusterPoints, byTempCount);
		}

//		PRINT_INFO("簇%d(簇ID=%d)扩展完成，大小=%d，中心点=%d\n",
//				   byClusterIdx, byCurrentClusterId, byTempCount,
//				   pstDbscan->astClusterStats[byClusterIdx].nCenter);

    }

    // 第三步：标记未访问的点为噪声点
    unsigned char byNoiseCount = 0;
    for (unsigned char byIdx = 0; byIdx < pstDbscan->byNodeCount; byIdx++) {
        if (!pstDbscan->astNodes[byIdx].bVisited) {
            pstDbscan->astNodes[byIdx].byCluster = 0;  // 0表示噪声点
            byNoiseCount++;

//            #if DBSCAN_DEBUG_LEVEL >= 2
//            PRINT_DEBUG("节点%d[位置=%d]标记为噪声点\n",
//                       byIdx, pstDbscan->astNodes[byIdx].nPoint);
//            #endif
        }
    }

//    PRINT_INFO("噪声点数量: %d\n", byNoiseCount);

    // 第四步：选择最佳簇
//        PRINT_INFO("========== 开始选择最佳簇 ==========\n");
//        PRINT_INFO("总簇数: %d\n", pstDbscan->byClusterCount);

	float fBestScore = -1.0f;// 初始化为-1,保证第一个非空簇能胜出(平均分≥0)
	unsigned char byBestSize = 0;// 当前最佳簇的点数(分数接近时的决胜依据)
	pstDbscan->byBestCluster = 0;  // 默认第一个簇为最佳

	for (unsigned char byClusterIdx = 0; byClusterIdx < pstDbscan->byClusterCount; byClusterIdx++)
	{
		ClusterStatT* pstStat = &pstDbscan->astClusterStats[byClusterIdx];

		if (pstStat->bySize > 0)
		{
			// 2026-08-17(old_v2): 簇评分改为平均分优先,删除原固定加成
			// 1+0.05×(n-1)——该加成使3点簇对2点簇有4.8%系统性优势,
			// 平均分更高的正确簇会输给点数更多的错误簇(实测混色场景);
			// 现规则:平均分差>0.01时分高者直接胜出;分数接近(差≤0.01)
			// 时点数多者胜(同簇成员来自相邻信号对齐,相关性高,
			// 点数只作微弱决胜依据,不作乘性加成)
			float fScore  = pstStat->fAverageScore;
			//PRINT_INFO("  初始分数: %.3f\n", fScore);

			// 打印最终分数
			//PRINT_INFO("  簇[%d]最终分数: %.3f\n", byClusterIdx, fScore);

			// 更新最佳簇
			if (fScore > fBestScore + 0.01f)
			{
				// 平均分明显更高,直接胜出
				fBestScore = fScore;
				byBestSize = pstStat->bySize;
				pstDbscan->byBestCluster = byClusterIdx;
			}
			else if (fScore > fBestScore - 0.01f && pstStat->bySize > byBestSize)
			{
				// 分数接近,点数多者胜
				if (fScore > fBestScore) fBestScore = fScore;
				byBestSize = pstStat->bySize;
				pstDbscan->byBestCluster = byClusterIdx;
			}
		}
		else
		{
//            PRINT_WARNING("簇[%d]大小为0，跳过评估\n", byClusterIdx);
		}
	}
//    PRINT_INFO("轻量级DBSCAN聚类完成: 簇数=%d, 最佳簇=%d, 最佳分数=%.3f\n",
//               pstDbscan->byClusterCount, pstDbscan->byBestCluster, fBestScore);
}

// ================== 标记位置计算 ==================
/**
 * @brief 构建标记位置
 * @param pstTemplate 模板指针
 * @param nBasePosition 基准位置
 * @param panPositions 位置数组
 */
void vBuildMarkPositions(const MarkTemplateT *pstTemplate, short nBasePosition,
                         short *panPositions)
{
    for (unsigned char byIdx = 0; byIdx < pstTemplate->bySignalCount; byIdx++)
    {

        //unsigned char bySigIdx = pstTemplate->achMarkIds[byIdx];
        short nOffset = pstTemplate->anRelativePos[byIdx];
        panPositions[byIdx] = (nBasePosition + nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
    }
}




/*****************************************************************/
/**
 * @brief 获取簇的平均位置
 * @param pstDbscan DBSCAN指针
 * @param byClusterIdx 簇索引
 * @return 平均位置
 */
short nGetLightClusterCenter(LightDbscanT* pstDbscan, unsigned char byClusterIdx) {
    if (byClusterIdx >= pstDbscan->byClusterCount) {
        return 0;
    }

    ClusterStatT* pstStat = &pstDbscan->astClusterStats[byClusterIdx];

    if (pstStat->bySize > 0) {
        return (short)(pstStat->nCenter);
    }

    return 0;
}


/**
 * @brief 获取簇的大小
 * @param pstDbscan DBSCAN指针
 * @param byClusterIdx 簇索引
 * @return 簇大小
 */
unsigned char byGetLightClusterSize(LightDbscanT* pstDbscan, unsigned char byClusterIdx) {
    if (byClusterIdx >= pstDbscan->byClusterCount) {
        return 0;
    }

    return pstDbscan->astClusterStats[byClusterIdx].bySize;
}

/**
 * @brief 从DBSCAN结果提取标记位置（简化实用版）
 * @param pstDbscan DBSCAN指针
 * @param pstTemplate 模板指针
 * @param pstResult 结果指针
 * @param pstDetector 检测器指针
 */
void vExtractMarksFromLightClusterSimple(LightDbscanT *pstDbscan,
                                        const MarkTemplateT *pstTemplate,
                                        MarkTemplateT *pstResult,
                                        const SignalDetectorT* pstDetector) {
    if (pstDbscan->byClusterCount == 0) {
        pstResult->cFound = 0;
        byErrCodeMsg = 14;
//        PRINT_WARNING("DBSCAN没有聚类，无法提取标记位置\n");
        return;
    }

    unsigned char byBestIdx = pstDbscan->byBestCluster;
    unsigned char byClusterSize = byGetLightClusterSize(pstDbscan, byBestIdx);

//    PRINT_INFO("DBSCAN聚类结果: 簇数=%d, 最佳簇索引=%d, 最佳簇大小=%d\n",
//               pstDbscan->byClusterCount, byBestIdx, byClusterSize);

    if (byClusterSize < 2) {
        pstResult->cFound = 0;
        byErrCodeMsg = 15;
       // PRINT_WARNING("最佳簇大小=%d，太小不可靠\n", byClusterSize);
        return;
    }

    // 获取基准位置
    short nBasePoint = nGetLightClusterCenter(pstDbscan, byBestIdx);
//    PRINT_INFO("DBSCAN聚类中心位置: %d\n", nBasePoint);

    // 构建理论上的标记位置
    short anTempPos[5];
    vBuildMarkPositions(pstTemplate, nBasePoint, anTempPos);

    // 打印理论位置
//    for (unsigned char byIdx = 0; byIdx < pstTemplate->bySignalCount; byIdx++) {
//        PRINT_INFO("理论位置[%d]: 位置=%d, 期望半径=%d\n",
//                   byIdx, anTempPos[byIdx], pstTemplate->anRadii[byIdx]);
//    }

    // 获取检测到的信号列表
    const SignalListT* pstSignals = &pstDetector->stSignalList;
//    PRINT_INFO("实际检测到的信号数量: %d\n", pstSignals->byCount);

    // 标记信号是否已被使用
    //unsigned char abyUsedSignals[MAX_SIGNALS] = {0};

    // 为每个理论位置查找最近的实际信号
    unsigned char byMatchedCount = 0;

    for (unsigned char byPosIdx = 0; byPosIdx < pstTemplate->bySignalCount; byPosIdx++) {
        short nTargetPos = anTempPos[byPosIdx];
        short nRadius = pstTemplate->anRadii[byPosIdx];
        short nBestDist = MAX_ROUND_POINT;
        short nBestIdx = -1;

//        PRINT_DEBUG("查找理论位置[%d]的匹配信号: 目标位置=%d, 期望半径=%d\n",
//                   byPosIdx, nTargetPos, nRadius);

        // 查找最近的未使用信号
        for (unsigned char bySigIdx = 0; bySigIdx < pstSignals->byCount; bySigIdx++) {
            if (!pstSignals->astSignals[bySigIdx].bValid) continue;
           // if (abyUsedSignals[bySigIdx]) continue;

            const SignalInfoT* pstSignal = &pstSignals->astSignals[bySigIdx];
            short nDist = nCircularDistance(nTargetPos, pstSignal->nCenter);

            // 检查距离是否在合理范围内
            if (nDist <= nRadius * 3) {
                if (nDist < nBestDist) {
                    nBestDist = nDist;
                    nBestIdx = bySigIdx;

//                    PRINT_DEBUG("  候选信号[%d]: 中心=%d, 距离=%d\n",
//                              bySigIdx, pstSignal->nCenter, nDist);
                }
            }
        }

        if (nBestIdx >= 0) {
            // 使用找到的信号
            const SignalInfoT* pstSignal = &pstSignals->astSignals[nBestIdx];
            pstResult->anLabelPos[byPosIdx] = pstSignal->nCenter;
            pstResult->anLabelRadius[byPosIdx] = pstSignal->nRadius;
            pstResult->abySignalMinValue[byPosIdx]  = pstSignal->bySignalMinValue;
            pstResult->anSignalMinValueId[byPosIdx]  =pstSignal->nSignalMinValueId;
           // abyUsedSignals[nBestIdx] = 1;
            byMatchedCount++;
//
//            PRINT_INFO("理论位置[%d] -> 实际信号[%d]: 中心=%d, 半径=%d, 距离=%d\n",
//                      byPosIdx, nBestIdx, pstSignal->nCenter, pstSignal->nRadius, nBestDist);
        } else {
            // 没有找到匹配信号，使用理论位置
            pstResult->anLabelPos[byPosIdx] = anTempPos[byPosIdx];
            pstResult->anLabelRadius[byPosIdx] = pstTemplate->anRadii[byPosIdx];
			pstResult->abySignalMinValue[byPosIdx]  = 255;
            pstResult->anSignalMinValueId[byPosIdx]  = anTempPos[byPosIdx];

//            PRINT_WARNING("理论位置[%d] 未找到匹配信号，使用理论位置=%d\n",
//                         byPosIdx, anTempPos[byPosIdx]);
        }
    }

    //检查匹配数量
    unsigned char byMinRequired = pstTemplate->bySignalCount * 0.5f;  // 至少50%匹配
    if (byMatchedCount >= byMinRequired) {
        pstResult->cFound = 1;
//        PRINT_INFO("标记提取成功: 匹配信号数=%d/%d\n",
//                  byMatchedCount, pstTemplate->bySignalCount);
    } else {
        pstResult->cFound = 0;
        byErrCodeMsg = 16;
//        PRINT_WARNING("匹配信号数不足: %d/%d (需要至少%d)\n",
//                     byMatchedCount, pstTemplate->bySignalCount, byMinRequired);
    }
}

/************************************************** */

///**
// * @brief 计算两个区间的重叠长度
// * @param nStart1 区间1起始
// * @param nEnd1 区间1结束
// * @param nStart2 区间2起始
// * @param nEnd2 区间2结束
// * @return 重叠长度
// * @note 考虑环形缓冲区
// */
//static inline short nCalculateIntervalOverlap(short nStart1, short nEnd1,
//                                              short nStart2, short nEnd2)
//{
//    // 确保起始点小于等于结束点（调整环形）
//    if (nStart1 > nEnd1)
//    {
//        nEnd1 += MAX_ROUND_POINT;
//    }
//    if (nStart2 > nEnd2)
//    {
//        nEnd2 += MAX_ROUND_POINT;
//    }
//
//    // 计算重叠
//    short nOverlapStart = (nStart1 > nStart2) ? nStart1 : nStart2;
//    short nOverlapEnd = (nEnd1 < nEnd2) ? nEnd1 : nEnd2;
//
//    if (nOverlapStart <= nOverlapEnd)
//    {
//        short nOverlap = nOverlapEnd - nOverlapStart + 1;
//        // 如果重叠跨越了环形边界，调整
//        if (nOverlapStart >= MAX_ROUND_POINT || nOverlapEnd >= MAX_ROUND_POINT)
//        {
//            nOverlap = nOverlap; // 已经调整
//        }
//        return nOverlap;
//    }
//
//    return 0; // 无重叠
//}
//
///**
// * @brief 计算环形区间重叠
// * @param nCenter 中心位置
// * @param nRadius 半径
// * @param nStart 区间起始
// * @param nEnd 区间结束
// * @return 重叠长度
// */
//static inline short nCalculateCircularOverlap(short nCenter, short nRadius,
//                                              short nStart, short nEnd)
//{
//    // 计算模板信号区间
//    short nTmplStart = (nCenter - nRadius + MAX_ROUND_POINT) % MAX_ROUND_POINT;
//    short nTmplEnd = (nCenter + nRadius) % MAX_ROUND_POINT;
//
//    // 计算重叠
//    if (nTmplStart <= nTmplEnd)
//    {
//        // 正常区间
//        if (nStart <= nEnd)
//        {
//            // 两个都是正常区间
//            return nCalculateIntervalOverlap(nTmplStart, nTmplEnd, nStart, nEnd);
//        }
//        else
//        {
//            // 检测信号跨越边界
//            short nOverlap1 = nCalculateIntervalOverlap(nTmplStart, nTmplEnd, nStart, MAX_ROUND_POINT - 1);
//            short nOverlap2 = nCalculateIntervalOverlap(nTmplStart, nTmplEnd, 0, nEnd);
//            return nOverlap1 + nOverlap2;
//        }
//    }
//    else
//    {
//        // 模板信号跨越边界
//        if (nStart <= nEnd)
//        {
//            // 检测信号正常区间
//            short nOverlap1 = nCalculateIntervalOverlap(nTmplStart, MAX_ROUND_POINT - 1, nStart, nEnd);
//            short nOverlap2 = nCalculateIntervalOverlap(0, nTmplEnd, nStart, nEnd);
//            return nOverlap1 + nOverlap2;
//        }
//        else
//        {
//            // 两个都跨越边界
//            short nOverlap1 = nCalculateIntervalOverlap(nTmplStart, MAX_ROUND_POINT - 1, nStart, MAX_ROUND_POINT - 1);
//            short nOverlap2 = nCalculateIntervalOverlap(0, nTmplEnd, 0, nEnd);
//            return nOverlap1 + nOverlap2;
//        }
//    }
//}


/****************@start@*******************************************************************/
/**
 * @brief 计算单个模板信号与检测信号的重叠度
 * @param nTmplCenter 模板信号中心
 * @param nTmplRadius 模板信号半径
 * @param nOffset 偏移量
 * @param pstSignals 检测到的信号列表
 * @return 重叠像素数
 */
short nCalculateSingleSignalOverlap(short nTmplCenter, short nTmplRadius,
                                    short nOffset, const SignalListT* pstSignals) {
    // 计算对齐后的模板信号区间
    short nAlignedCenter = (nTmplCenter + nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;
    short nTmplStart = (nAlignedCenter - nTmplRadius + MAX_ROUND_POINT) % MAX_ROUND_POINT;
    short nTmplEnd = (nAlignedCenter + nTmplRadius) % MAX_ROUND_POINT;

    short nTotalOverlap = 0;

    // 遍历所有检测到的信号
    for (unsigned char bySigIdx = 0; bySigIdx < pstSignals->byCount; bySigIdx++) {
        if (!pstSignals->astSignals[bySigIdx].bValid) continue;

        const SignalInfoT* pstDetSignal = &pstSignals->astSignals[bySigIdx];

        // 计算检测信号区间
        short nDetStart = pstDetSignal->nStart;
        short nDetEnd = pstDetSignal->nEnd;
        short nDetWidth = pstDetSignal->nWidth;

        // 计算重叠
        short nOverlap = 0;

        if (nTmplStart <= nTmplEnd) {
            // 模板信号是正常区间
            if (nDetStart <= nDetEnd) {
                // 检测信号也是正常区间
                short nOverlapStart = (nTmplStart > nDetStart) ? nTmplStart : nDetStart;
                short nOverlapEnd = (nTmplEnd < nDetEnd) ? nTmplEnd : nDetEnd;
                nOverlap = (nOverlapStart <= nOverlapEnd) ? (nOverlapEnd - nOverlapStart + 1) : 0;
            } else {
                // 检测信号跨越边界
                // 第一部分：[nDetStart, MAX_ROUND_POINT-1]
                short nOverlapStart1 = (nTmplStart > nDetStart) ? nTmplStart : nDetStart;
                short nOverlapEnd1 = (nTmplEnd < MAX_ROUND_POINT-1) ? nTmplEnd : MAX_ROUND_POINT-1;
                short nOverlap1 = (nOverlapStart1 <= nOverlapEnd1) ? (nOverlapEnd1 - nOverlapStart1 + 1) : 0;

                // 第二部分：[0, nDetEnd]
                short nOverlapStart2 = (nTmplStart > 0) ? nTmplStart : 0;
                short nOverlapEnd2 = (nTmplEnd < nDetEnd) ? nTmplEnd : nDetEnd;
                short nOverlap2 = (nOverlapStart2 <= nOverlapEnd2) ? (nOverlapEnd2 - nOverlapStart2 + 1) : 0;

                nOverlap = nOverlap1 + nOverlap2;
            }
        } else {
            // 模板信号跨越边界
            if (nDetStart <= nDetEnd) {
                // 检测信号是正常区间
                // 第一部分：[nTmplStart, MAX_ROUND_POINT-1]
                short nOverlapStart1 = (nTmplStart > nDetStart) ? nTmplStart : nDetStart;
                short nOverlapEnd1 = (MAX_ROUND_POINT-1 < nDetEnd) ? MAX_ROUND_POINT-1 : nDetEnd;
                short nOverlap1 = (nOverlapStart1 <= nOverlapEnd1) ? (nOverlapEnd1 - nOverlapStart1 + 1) : 0;

                // 第二部分：[0, nTmplEnd]
                short nOverlapStart2 = (0 > nDetStart) ? 0 : nDetStart;
                short nOverlapEnd2 = (nTmplEnd < nDetEnd) ? nTmplEnd : nDetEnd;
                short nOverlap2 = (nOverlapStart2 <= nOverlapEnd2) ? (nOverlapEnd2 - nOverlapStart2 + 1) : 0;

                nOverlap = nOverlap1 + nOverlap2;
            } else {
                // 两个都跨越边界
                // 需要更复杂的计算，简化处理：取两个信号的并集
                nOverlap = (nDetWidth < (2 * nTmplRadius + 1)) ? nDetWidth : (2 * nTmplRadius + 1);
            }
        }

        // 限制重叠不超过模板信号宽度
        short nTmplWidth = 2 * nTmplRadius + 1;
        nOverlap = (nOverlap > nTmplWidth) ? nTmplWidth : nOverlap;

        nTotalOverlap += nOverlap;
    }

    return nTotalOverlap;
}

/**
 * @brief 计算模板整体重叠度
 * @param pstTemplate 模板指针
 * @param nOffset 对齐偏移量
 * @param pstSignals 检测信号列表
 * @return 重叠度分数（0.0-1.0）
 */
float fCalculateTemplateOverallOverlap(const MarkTemplateT* pstTemplate,
                                      short nOffset,
                                      const SignalListT* pstSignals) {
    float fTotalScore = 0.0f;
    unsigned char byValidCount = 0;

    for (unsigned char byTmplIdx = 0; byTmplIdx < pstTemplate->bySignalCount; byTmplIdx++) {
        // 计算对齐后的模板信号中心
        short nAlignedCenter;
        nAlignedCenter = (pstTemplate->anMidPoints[byTmplIdx] + nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

        // 计算单个信号重叠度
        short nOverlap = nCalculateSingleSignalOverlap(
            nAlignedCenter,
            pstTemplate->anRadii[byTmplIdx],
            0,  // 不额外偏移
            pstSignals
        );

        // 计算信号分数
        short nTmplWidth = 2 * pstTemplate->anRadii[byTmplIdx] + 1;
        float fSignalScore = 0.0f;

        if (nTmplWidth > 0) {
            fSignalScore = (float)nOverlap / nTmplWidth;

            // 应用百分比权重
            fSignalScore *= pstTemplate->abyPercentages[byTmplIdx] / 100.0f;
        }

        fTotalScore += fSignalScore;
        byValidCount++;
//
//        PRINT_DEBUG("模板信号%d: 对齐中心=%d, 半径=%d, 宽度=%d, 重叠=%d, 分数=%.3f\n",
//                   byTmplIdx, nAlignedCenter, pstTemplate->anRadii[byTmplIdx],
//                   nTmplWidth, nOverlap, fSignalScore);
    }

    if (byValidCount > 0) {
        float fAvgScore = fTotalScore / pstTemplate->bySignalCount;
      //  PRINT_DEBUG("模板整体重叠度: 偏移=%d, 平均分数=%.3f\n", nOffset, fAvgScore);
        return fAvgScore;
    }

    return 0.0f;
}


/**
 * @brief 执行模板匹配
 * @param pstDetector 检测器指针
 * @param pstTemplate 模板指针
 * @param pstDbscan DBSCAN指针
 * @note 按照您的描述：将模板每个信号与每个检测信号对齐，计算最佳匹配
 */
void vPerformTemplateLightMatchingEx(const SignalDetectorT* pstDetector,
                               const MarkTemplateT* pstTemplate,
							   LightDbscanT* pstDbscan) {
    const SignalListT* pstSignals = &pstDetector->stSignalList;

     // 保存候选匹配
    typedef struct {
        short nAlignedBasePos;
        float fScore;
        short nOffset;
    } CandidateMatchT;

    CandidateMatchT astCandidates[60];  // 假设最大候选数
    unsigned char byCandidateCount = 0;
   // PRINT_INFO("开始模板匹配: 模板信号数=%d, 检测信号数=%d\n",
   //            pstTemplate->bySignalCount, pstSignals->byCount);

    // 遍历模板中的每个信号（作为对齐基准）
    for (unsigned char byTmplBaseIdx = 0; byTmplBaseIdx < pstTemplate->bySignalCount; byTmplBaseIdx++) {
//        float fBestScore = 0.0f;
//        short nBestOffset = 0;
//        short nBestAlignedBasePos = 0;
        float fScore = 0.0f;
        // 遍历每个检测到的信号
        for (unsigned char byDetIdx = 0; byDetIdx < pstSignals->byCount; byDetIdx++) {
            if (!pstSignals->astSignals[byDetIdx].bValid) continue;

            // 计算对齐偏移
            short nDetCenter = pstSignals->astSignals[byDetIdx].nCenter;
            short nOffset;

            nOffset = nDetCenter - pstTemplate->anMidPoints[byTmplBaseIdx];
            // 计算对齐后模板第一个信号的位置
            short nAlignedBasePos;
            nAlignedBasePos = (pstTemplate->anMidPoints[0] + nOffset + MAX_ROUND_POINT) % MAX_ROUND_POINT;

            // 计算整体重叠度
            fScore = fCalculateTemplateOverallOverlap(pstTemplate, nOffset, pstSignals);

             // 保存候选
            if (fScore > 0.3f) {  // 较低的初筛阈值
                astCandidates[byCandidateCount].nAlignedBasePos = nAlignedBasePos;
                astCandidates[byCandidateCount].fScore = fScore;
                astCandidates[byCandidateCount].nOffset = nOffset;
                byCandidateCount++;

                if (byCandidateCount >= 60) break;  // 防止溢出
            }
        }
    }
    // 第二阶段：初筛阈值筛选
    // 2026-08-17(old_v2): 阈值固定为0.3,删除原"均值+0.1×标准差"自适应段——
    // 混色场景下正确假设的分数会整体下移(部分标被叠印覆盖),自适应阈值
    // 会系统性砍掉正确假设的弱成员;去噪职责交由DBSCAN聚类承担
    // (节点数上限MAX_SIGNALS=30,候选数组上限60,容量安全)
    float fThreshold = 0.3f;
    // 第三阶段：添加符合条件的候选
    for (int i = 0; i < byCandidateCount; i++) {
        if (astCandidates[i].fScore >= fThreshold) {
        	bAddPointToLightDbscan(pstDbscan, astCandidates[i].nAlignedBasePos, astCandidates[i].fScore);
//            PRINT_INFO("添加候选: 位置=%d, 分数=%.3f, 阈值=%.3f\n",
//                        astCandidates[i].nAlignedBasePos, astCandidates[i].fScore, fThreshold);
        }
    }
}

/* 总开关 MARK_FIND_NEW_ALGO 和子宏 NEW_SIGNAL_* 的默认值在 markDetection.h(20261215 从本文件搬过去; #ifndef 写法, 工程选项里 -D 覆盖仍然有效) */
#if MARK_FIND_NEW_ALGO
/* ==================== 新增信号法(找混色): 在 gate12 基础上排除本色圈旧信号 ====================
 * 改动共三处:
 *   1. 本段: 本色圈信号起止 static 数组(放 .bss)与旧信号判定辅助函数(子宏默认值在 markDetection.h);
 *   2. vGateClusterByTriangle: 找前色时跳过三角标命中已记录旧信号的簇, 全跳过时按 NEW_SIGNAL_NONE_FOUND 处理;
 *   3. nMainMatlabInterfaceFixed_New: 全自动复位/上升沿清记录标志, 第 7 步找本色成功输出时记一次本圈有效信号起止。
 * 第二轮新增(默认全关, 全关时目标代码与上一轮逐位一致):
 *   NEW_SIGNAL_OLD_TRI_MIN_NEW: 三角标对到旧信号时, 另外三标至少 N 个对到"新增或变了"才放行该簇(仅找前色);
 *   NEW_SIGNAL_USE_MIN: "变了"判定加极值差(≥NEW_SIGNAL_MINVAL_D)或极值位置差(≥NEW_SIGNAL_MINPOS_D);
 *   极值/极值位置取自 SignalInfoT.bySignalMinValue / nSignalMinValueId, 随第 7 步一并记录。
 */

/* ==================== 密度法挪动量(找混色报找不到 -> 主站快速对版 -> 重找一次), 20261222 ====================
 * 宏和默认值在 markDetection.h. 这里是:
 *   1. 本段: nCalcOwnShiftToSparse()
 *   2. nMainMatlabInterfaceFixed_New: 第 7 步找本色成功时算一次 (只记第一次成功); 全自动复位/上升沿清;
 *      第 18 步报给主站 (nShiftToSparse + xFlag_ShiftValid)
 * 算法说明见 markDetection.h 该段开头的注释.
 */
#if DENSITY_SHIFT
static short s_nOwnShiftToSparse = 0;                      /* 密度法挪动量(点, 折±2000); 找本色成功时算一次 */
static unsigned char s_byOwnShiftDone = 0;                 /* 这轮全自动里已经算过 */

/* 环上两数之差 a-b, 折到 ±2000 内 */
static short nDensDiff(short a, short b)
{
	short nD = (short)(a - b);
	if (nD > MAX_ROUND_POINT / 2)
	{
		nD = (short)(nD - MAX_ROUND_POINT);
	}
	else if (nD < -(MAX_ROUND_POINT / 2))
	{
		nD = (short)(nD + MAX_ROUND_POINT);
	}
	return nD;
}

/**
 * @brief 密度法: 找本色成功那一圈 (只有本色), 稠密区 = 本色三角标位置, 稀疏区 = 最宽一段空白的中点, 挪动量 = 稀疏区 - 稠密区.
 *        只用信号列表里的起止点, 没有数组.
 * @param pstList  这一刻的信号列表 (stDetector.stSignalList, 第 5 步刚处理完的本色圈)
 * @param nTriPos  本色三角标位置 (点)
 * @return 挪动量 (点, 折±2000, 非零). 0 = 没量 (三角标位置无效 / 没有信号 / 挪得太少) -> 主站按没量处理
 */
static short nCalcOwnShiftToSparse(const SignalListT *pstList, short nTriPos)
{
	short nGap, nBest = -1, nS = 0, nD;
	unsigned char byI, byK, byN;

	if (nTriPos < 0)
	{
		return 0;
	}
	byN = (pstList->byCount > MAX_SIGNALS) ? MAX_SIGNALS : pstList->byCount;
	/* 稀疏区 S: 某个信号终点 -> 其它信号起点 的最宽一段空白的中点 */
	for (byI = 0; byI < byN; byI++)
	{
		if (!pstList->astSignals[byI].bValid)
		{
			continue;
		}
		nGap = MAX_ROUND_POINT;
		for (byK = 0; byK < byN; byK++)
		{
			nD = (short)(((long)pstList->astSignals[byK].nStart - pstList->astSignals[byI].nEnd - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT);
			if (byK != byI && pstList->astSignals[byK].bValid && nD < nGap)
			{
				nGap = nD;
			}
		}
		if (nGap > nBest)
		{
			nBest = nGap;
			nS = (short)((pstList->astSignals[byI].nEnd + 1 + nGap / 2) % MAX_ROUND_POINT);
		}
	}
	if (nBest < 0)
	{
		return 0;
	}
	nD = nDensDiff(nS, nTriPos);                  /* 稠密区 D = 本色三角标位置 */
	if (nD >= -DENSITY_MIN_SHIFT && nD <= DENSITY_MIN_SHIFT)
	{
		return DENSITY_HALF_TURN_SHIFT;           /* 挪得太少 (0 也在里面): 兜底挪半个版周, 再重找一次. 12-23 改, 原来这里返回 0 */
	}
	if (nD == MAX_ROUND_POINT / 2)
	{
		nD = -nD;                                /* 正好算出半个版周: 报 -2000 不报 +2000, 原因同兜底量 (主站门槛 < -80.0). 环上同一个位置 */
	}
	return nD;
}
#endif

/* 找本色成功那一圈的所有有效信号起止(不给数组初值, 放 .bss, 不占 Flash 初值) */
static short s_anOwnSigStart[MAX_SIGNALS];
static short s_anOwnSigEnd[MAX_SIGNALS];
static unsigned char s_byOwnSigCount = 0;
static unsigned char s_byOwnSigRecorded = 0;
static unsigned char s_byOwnColorId = 0;
#if NEW_SIGNAL_USE_MIN
static unsigned char s_abyOwnSigMinVal[MAX_SIGNALS]; /* 本色圈各信号极值(bySignalMinValue, 0~255) */
static short s_anOwnSigMinPos[MAX_SIGNALS];          /* 本色圈各信号极值位置(nSignalMinValueId, 点) */
#endif

#if !NEW_SIGNAL_CHANGED_AS_NEW
static inline unsigned char bPointInCircularRange(short nP, short nS, short nE)
{
    return (nS <= nE) ? (nP >= nS && nP <= nE) : (nP >= nS || nP <= nE);
}

static inline unsigned char bSignalIntervalOverlap(short nS1, short nE1, short nS2, short nE2)
{
    if (nS1 <= nE1 && nS2 <= nE2)
    {
        return (nS1 <= nE2 && nS2 <= nE1) ? 1 : 0;
    }
    return (bPointInCircularRange(nS1, nS2, nE2) || bPointInCircularRange(nS2, nS1, nE1)) ? 1 : 0;
}
#endif

/**
 * @brief 判断实测信号是否属于找本色那一圈记下的旧信号
 * @param pstSig 待检查的实测信号
 * @return 1 = 视为已记录旧信号(应跳过), 0 = 视为新增信号(可通过)
 */
static unsigned char bIsRecordedSignal(const SignalInfoT *pstSig)
{
    for (unsigned char byIdx = 0; byIdx < s_byOwnSigCount && byIdx < MAX_SIGNALS; byIdx++)
    {
        if (nCircularDistance(pstSig->nStart, s_anOwnSigStart[byIdx]) <= NEW_SIGNAL_TOL
            && nCircularDistance(pstSig->nEnd, s_anOwnSigEnd[byIdx]) <= NEW_SIGNAL_TOL)
        {
#if NEW_SIGNAL_USE_MIN
            /* 起止未变但极值变了也算"变了"(变了算新增口径下即放行该信号) */
            if ((int)pstSig->bySignalMinValue - (int)s_abyOwnSigMinVal[byIdx] >= NEW_SIGNAL_MINVAL_D
                || (int)s_abyOwnSigMinVal[byIdx] - (int)pstSig->bySignalMinValue >= NEW_SIGNAL_MINVAL_D
                || nCircularDistance(pstSig->nSignalMinValueId, s_anOwnSigMinPos[byIdx]) >= NEW_SIGNAL_MINPOS_D)
            {
                continue;
            }
#endif
            return 1;
        }
#if !NEW_SIGNAL_CHANGED_AS_NEW
        if (bSignalIntervalOverlap(pstSig->nStart, pstSig->nEnd,
                                   s_anOwnSigStart[byIdx], s_anOwnSigEnd[byIdx]))
        {
            return 1;
        }
#endif
    }
    return 0;
}

#endif
/**
 * @brief 簇级三角标门控:按分数次序遍历簇,选中第一个预测三角标处
 *        存在实测信号的簇,强制设为最佳簇(old_v3新增)
 * @param pstDbscan DBSCAN指针(聚类已完成,本函数可能改写byBestCluster)
 * @param pstDetector 检测器指针(提供本圈实测信号列表)
 * @param pstTemplate 模板指针
 * @note 修复混色场景:混色数据中前色残留标图案对模板前3标匹配更好、
 *       分数更高,但其预测三角标位置无任何实测信号(实测数据:错误簇
 *       预测2593处无信号,正确簇预测2119命中实测混色标2133),原逻辑
 *       直接取分数最高簇导致锁定理论回退位置;
 *       门控规则(与新算法一致,输出目标必须实测存在):
 *       预测三角标位置3×半径内有实测信号,且信号宽度≥模板宽度2/3
 *       (宽度门防止窄信号恰好落在预测位置骗过存在性检查);
 *       遍历顺序:平均分降序,同分点数多者优先(与old_v2簇评分规则一致),
 *       仅考察大小≥2的簇(与提取函数的可靠性检查一致);
 *       所有簇都不通过时保持原最佳簇不变,维持原有理论回退行为
 *       (第4项"回退报失败"未批准,不在本版修改范围)
 */
static void vGateClusterByTriangle(LightDbscanT *pstDbscan,
                                   const SignalDetectorT *pstDetector,
                                   const MarkTemplateT *pstTemplate)
{
    const SignalListT *pstSignals = &pstDetector->stSignalList;
    unsigned char abyTried[MAX_CLUSTERS];

    /* 三角标索引:顺序标=最后一个,逆序标=第0个(与KsAutoFindSignal规则一致) */
    unsigned char byTriMarkId = (pstTemplate->byMarkType == MARK_ARRANGE_VREV)
                              ? 0 : (unsigned char)(pstTemplate->bySignalCount - 1);
    if (byTriMarkId >= pstTemplate->bySignalCount) return;

#if MARK_FIND_NEW_ALGO
    /* 按模板颜色号区分找前色/找本色: 仅在已记录本色圈信号且当前为找前色时启用新增信号门控 */
    unsigned char bCheckNewSig = (s_byOwnSigRecorded && pstTemplate->byColorId != s_byOwnColorId) ? 1 : 0;

#endif
    short nTriRadius = pstTemplate->anRadii[byTriMarkId];
    short nTriWidthMin = (short)((2 * nTriRadius + 1) * 1 / 2);// 宽度门=模板宽度1/2
    memset(abyTried, 0, sizeof(abyTried));

    /* 外层循环天然有界:每轮要么选中并标记一个新簇(abyTried),
     * 要么无簇可选break,最多执行byClusterCount轮(≤MAX_CLUSTERS=30);
     * 此处以byRound显式限幅做双保险——即使后续维护破坏了标记逻辑,
     * 循环也不可能失控(嵌入式代码要求终止性可从循环头直接看出) */
    for (unsigned char byRound = 0; byRound < pstDbscan->byClusterCount; byRound++)
    {
        /* 找未尝试的最高分簇(平均分优先,同分点数多者,大小≥2) */
        unsigned char byPick = 0xFF;
        float fPickScore = -1.0f;
        unsigned char byPickSize = 0;
        for (unsigned char byIdx = 0; byIdx < pstDbscan->byClusterCount; byIdx++)
        {
            ClusterStatT *pstStat = &pstDbscan->astClusterStats[byIdx];
            if (abyTried[byIdx]) continue;
            if (pstStat->bySize < 2) { abyTried[byIdx] = 1; continue; }
            if (pstStat->fAverageScore > fPickScore + 0.01f ||
                (pstStat->fAverageScore > fPickScore - 0.01f && pstStat->bySize > byPickSize))
            {
                fPickScore = pstStat->fAverageScore;
                byPickSize = pstStat->bySize;
                byPick = byIdx;
            }
        }
        if (byPick == 0xFF) break;// 全部尝试完毕

        abyTried[byPick] = 1;

        /* 预测三角标位置=簇中心+模板三角标相对位置 */
        short nTriPos = (short)((pstDbscan->astClusterStats[byPick].nCenter
                + pstTemplate->anRelativePos[byTriMarkId] + MAX_ROUND_POINT) % MAX_ROUND_POINT);

        /* 找预测位置最近的实测信号 */
        short nBestDist = MAX_ROUND_POINT;
        const SignalInfoT *pstBest = 0;
        for (unsigned char bySigIdx = 0; bySigIdx < pstSignals->byCount; bySigIdx++)
        {
            if (!pstSignals->astSignals[bySigIdx].bValid) continue;
            short nDist = nCircularDistance(nTriPos, pstSignals->astSignals[bySigIdx].nCenter);
            if (nDist < nBestDist)
            {
                nBestDist = nDist;
                pstBest = &pstSignals->astSignals[bySigIdx];
            }
        }

        /* 门控:3×半径内有信号,且宽度≥模板宽度2/3 */
        if (pstBest != 0 && nBestDist <= (short)(nTriRadius * 3)
            && pstBest->nWidth >= nTriWidthMin)
        {
#if MARK_FIND_NEW_ALGO
            /* 新算法: 找前色时该三角标信号是本色圈记下的旧信号就跳过该簇(宽度门 1/2 是新老算法共用的) */
            if (bCheckNewSig && bIsRecordedSignal(pstBest))
            {
#if NEW_SIGNAL_OLD_TRI_MIN_NEW
                /* 三角标对到旧信号: 看另外三标(引导/圆/旗)预测位置(簇中心+模板该标相对位置,同三角标机制)
                 * 3×半径内最近的有效信号, 至少 N 个对到"新增或变了"的信号才放行该簇;
                 * 3×半径内没有信号 = "没对到", 不算新增或变了; 仅找前色(bCheckNewSig)生效 */
                unsigned char byNewCnt = 0;
                for (unsigned char byMk = 0; byMk < pstTemplate->bySignalCount && byMk < MARKTEMP_COUNT; byMk++)
                {
                    if (byMk == byTriMarkId) continue;
                    short nMkPos = (short)((pstDbscan->astClusterStats[byPick].nCenter
                            + pstTemplate->anRelativePos[byMk] + MAX_ROUND_POINT) % MAX_ROUND_POINT);
                    short nMkRadius = pstTemplate->anRadii[byMk];
                    short nMkBest = MAX_ROUND_POINT;
                    const SignalInfoT *pstMkSig = 0;
                    for (unsigned char byMkSig = 0; byMkSig < pstSignals->byCount; byMkSig++)
                    {
                        if (!pstSignals->astSignals[byMkSig].bValid) continue;
                        short nMkDist = nCircularDistance(nMkPos, pstSignals->astSignals[byMkSig].nCenter);
                        if (nMkDist < nMkBest)
                        {
                            nMkBest = nMkDist;
                            pstMkSig = &pstSignals->astSignals[byMkSig];
                        }
                    }
                    if (pstMkSig != 0 && nMkBest <= (short)(nMkRadius * 3)
                        && !bIsRecordedSignal(pstMkSig))
                    {
                        byNewCnt++;
                    }
                }
                if (byNewCnt >= (unsigned char)NEW_SIGNAL_OLD_TRI_MIN_NEW)
                {
                    pstDbscan->byBestCluster = byPick;/* 放行: 至少N个辅助标对到新增/变了信号 */
                    return;
                }
#endif
                continue;
            }
#endif
            pstDbscan->byBestCluster = byPick;// 门控通过,强制设为最佳簇
            return;
        }
    }
    /* 无簇通过:保持原最佳簇,维持原有理论回退行为 */
#if MARK_FIND_NEW_ALGO
#if NEW_SIGNAL_NONE_FOUND
    if (bCheckNewSig)
    {
        pstDbscan->byBestCluster = 0xFF;
    }
#endif
#endif
}

/**
 * @brief 检测标记（使用新的模板匹配逻辑）
 * @param pstDetector 检测器指针
 * @param pabyData 图像数据
 * @param pstTemplate 模板指针
 * @param pstResult 结果指针
 */

#ifndef DEBUG_Mode
void vDetectMarksWithLightNewMatching(const SignalDetectorT* pstDetector,
                                //const unsigned char* pabyData,
                                MarkTemplateT* pstTemplate,
                                MarkTemplateT* pstResult) {
    memcpy(pstResult, pstTemplate, sizeof(MarkTemplateT));
    pstResult->cFound = 0;

    //PRINT_INFO("开始检测标记，颜色ID=%d，使用新的模板匹配逻辑\n", pstTemplate->byColorId);

    LightDbscanT stDbscan;
    vInitLightDbscan(pstDetector->fGirth,&stDbscan);

    // 执行模板匹配
    vPerformTemplateLightMatchingEx(pstDetector, pstTemplate, &stDbscan);

    //PRINT_INFO("模板匹配完成，DBSCAN节点数=%d\n", stDbscan.byNodeCount);

    // 执行DBSCAN聚类
    if (stDbscan.byNodeCount >= 2)
    {
    	vPerformLightDbscanClustering(&stDbscan);
    	vGateClusterByTriangle(&stDbscan, pstDetector, pstTemplate);// 簇级三角标门控(old_v3)

        // 提取标记位置
        if (stDbscan.byClusterCount > 0)
        {
        	vExtractMarksFromLightClusterSimple(&stDbscan, pstTemplate, pstResult, pstDetector);

            if (pstResult->cFound)
            {
//                PRINT_INFO("成功找到标记\n");
            }
            else
            {
                byErrCodeMsg = 16;//DBSCAN聚类成功但未提取到标记位置
                //PRINT_WARNING("DBSCAN聚类成功但未提取到标记位置\n");
            }
        }
        else
        {
            byErrCodeMsg = 17;//DBSCAN聚类失败，没有找到有效簇
            //PRINT_WARNING("DBSCAN聚类失败，没有找到有效簇\n");
        }
    }
    else
    {
        byErrCodeMsg = 18;//DBSCAN节点数不足
       // PRINT_WARNING("DBSCAN节点数不足: %d\n", stDbscan.byNodeCount);
    }
}

#else
void vDetectMarksWithLightNewMatching(LightDbscanT* pstDbscan,
								const SignalDetectorT* pstDetector,
                                MarkTemplateT* pstTemplate,
                                MarkTemplateT* pstResult) {
    memcpy(pstResult, pstTemplate, sizeof(MarkTemplateT));
    pstResult->cFound = 0;

    //PRINT_INFO("开始检测标记，颜色ID=%d，使用新的模板匹配逻辑\n", pstTemplate->byColorId);


    vInitLightDbscan(pstDetector->fGirth,pstDbscan);

    // 执行模板匹配
    vPerformTemplateLightMatchingEx(pstDetector, pstTemplate, pstDbscan);

    //PRINT_INFO("模板匹配完成，DBSCAN节点数=%d\n", stDbscan.byNodeCount);

    // 执行DBSCAN聚类
    if (pstDbscan->byNodeCount >= 2)
    {
    	vPerformLightDbscanClustering(pstDbscan);
    	vGateClusterByTriangle(pstDbscan, pstDetector, pstTemplate);// 簇级三角标门控(old_v3)

        // 提取标记位置
        if (pstDbscan->byClusterCount > 0)
        {
        	vExtractMarksFromLightClusterSimple(pstDbscan, pstTemplate, pstResult, pstDetector);

            if (pstResult->cFound)
            {
//                PRINT_INFO("成功找到标记\n");
            }
            else
            {
                byErrCodeMsg = 16;//DBSCAN聚类成功但未提取到标记位置
                //PRINT_WARNING("DBSCAN聚类成功但未提取到标记位置\n");
            }
        }
        else
        {
            byErrCodeMsg = 17;//DBSCAN聚类失败，没有找到有效簇
            //PRINT_WARNING("DBSCAN聚类失败，没有找到有效簇\n");
        }
    }
    else
    {
        byErrCodeMsg = 18;//DBSCAN节点数不足
       // PRINT_WARNING("DBSCAN节点数不足: %d\n", stDbscan.byNodeCount);
    }
}

#endif


/****************@end@*******************************************************************/
/**
 * @brief 从MATLAB输入创建模板
 * @param pstInput MATLAB输入结构
 * @param bIsCurrent 是否为当前颜色
 * @param fGirth 版周
 * @param pstTemplate 输出模板
 */
void vCreateTemplateFromMatlabInputFixed(const MatlabInputT *pstInput,
                                         unsigned char bIsCurrent,
                                         float fGirth,
                                         MarkTemplateT *pstTemplate,
                                         unsigned char byAmendmentTemp)
{
    if (bIsCurrent)
    { // 当前颜色
        vInitMarkTemplate(pstTemplate, pstInput->byCurMarkType,
                          pstInput->byCurColorId,
                          pstInput->fCurSimilarityThreshold);

        for (unsigned char byIdx = 0; byIdx < pstInput->byCurSignalCount; byIdx++)
        {
            short iCurModeMidPoint =pstInput->paiCurModeMidPoint[byIdx];
            unsigned char byCurModeRadius = pstInput->pabyCurModeRadius[byIdx];

            bAddTemplateSignal(pstTemplate, iCurModeMidPoint, byCurModeRadius,
                               pstInput->pabyCurPercentages[byIdx],byAmendmentTemp);
        }

    }
    else
    { // 前一个颜色
        vInitMarkTemplate(pstTemplate, pstInput->byPreMarkType,
                          pstInput->byPreColorId,
                          pstInput->fPreSimilarityThreshold);

        for (unsigned char byIdx = 0; byIdx < pstInput->byPreSignalCount; byIdx++)
        {
            short iPreModeMidPoint = pstInput->paiPreModeMidPoint[byIdx];
            unsigned char byPreModeRadius = pstInput->pabyPreModeRadius[byIdx];

            bAddTemplateSignal(pstTemplate, iPreModeMidPoint, byPreModeRadius,
                               pstInput->pabyPrePercentages[byIdx],byAmendmentTemp);
        }

    }

    vPrecomputeRelativePositions(pstTemplate);

//    PRINT_INFO("从MATLAB输入创建模板完成: 颜色ID=%d, 信号数=%d\n",
//              pstTemplate->byColorId, pstTemplate->bySignalCount);
}

/*
 * 函数功能：判断索引是否在环形窗口内
 * 输入参数：
 *   iIndex - 待判断的索引
 *   iStart - 窗口起始索引
 *   iEnd   - 窗口结束索引
 * 返回值：TRUE(在窗口内)/FALSE(不在窗口内)
 */
static uint8_t KS_PointInSet(int16_t iIndex, int16_t iStart, int16_t iEnd)
{
    if(iStart <= iEnd)
    {
        // 线性窗口：例如 1870-2030，直接判断区间
        return (iIndex >= iStart && iIndex <= iEnd);
    }
    else
    {
        // 环形窗口：例如 3900-60，判断 ">=3900 或 <=60"
        return (iIndex >= iStart || iIndex <= iEnd);
    }
}

// 2026.3.30.103646  Yang.zj + 粗采样计算宽度
/*
 * 函数功能：色标宽度计算辅助函数
 * 输入参数：
 *   pbyRoundData     - 粗采样数据指针(4000个点)
 *   fBaseline        - 粗采样基线值
 *   iColorCenter     - 色标中心位置(0-3999)
 *   iGirth           - 版周
 *   byMaxValue       - 集合内最大值
 * 返回值：>=0.0表示宽度值，<0.0表示错误(如-1.0表示参数错误)
 */
static float KsColorMarkWidthCalculatebyRS(uint8_t xInclNegative10vSignal, uint8_t* pbyRoundData, float fBaseline,
                                       uint16_t iColorCenter, float iGirth,
                                       uint8_t byMaxValue)
{
    uint16_t iExtendLen = 0;           // 向前向后延伸的长度
    uint16_t iStartIndex = 0;          // 点集起始索引
    uint16_t iEndIndex = 0;            // 点集结束索引
    float fThreshold = 0.0;           // 阈值(基线+最大值的平均)
    int16_t iLeftIndex = 0;           // 左边界整数索引
    int16_t iRightIndex = 0;          // 右边界整数索引
    float fLeftPos = 0.0;             // 左边界插值后位置
    float fRightPos = 0.0;            // 右边界插值后位置
    int16_t iSearchCount = 0;
    uint8_t xFoundLeft = FALSE, xFoundRight = FALSE;
    int16_t iLeftIndexPrev = 0, iRightIndexNext = 0;
    uint8_t byLeftVal = 0, byLeftValPrev = 0, byRightVal = 0, byRightValNext = 0;
    float fSlope = 0.0;
    float fResult = 0.0;
    float fWidthRS = 0.0;


	//根据极性处理数据
	if(xInclNegative10vSignal)//双极性
	{
		//byRoundData = RSDATADEAL(pbyRoundData[i]);//双极性数据处理后的值
	 // 参数检查 (保持不变)
		if(pbyRoundData == 0 || iGirth <= 0)
			return 25.5f; // 参数错误 错误码

		if(iColorCenter < 0 || iColorCenter >= MAX_ROUND_POINT)
			return 25.5f; // 参数错误 错误码

		// 1. 计算延伸长度 (保持不变)
		if(iGirth != 0)
			iExtendLen = (uint16_t)((10 * MAX_ROUND_POINT) / iGirth);
		else
			iExtendLen = 0;


		// 2. 基于中心构建环形窗口
		iStartIndex = iColorCenter - iExtendLen;
		iEndIndex = iColorCenter + iExtendLen;

		// 处理环形回绕
		if(iStartIndex < 0)
			iStartIndex += MAX_ROUND_POINT;
		if(iEndIndex >= MAX_ROUND_POINT)
			iEndIndex -= MAX_ROUND_POINT;

		// 5. 计算阈值 (保持不变)
		fThreshold = (byMaxValue + fBaseline) / 2.0f;

		// 6. 从最大值位置向左搜索第一个小于阈值的点
		iLeftIndex = iColorCenter;
		xFoundLeft = FALSE;

		for(iSearchCount = 0; iSearchCount < (2 * iExtendLen + 1); iSearchCount++)
		{
			iLeftIndex--;
			if(iLeftIndex < 0)
				iLeftIndex = MAX_ROUND_POINT - 1;

			if(!KS_PointInSet(iLeftIndex, iStartIndex, iEndIndex))
			{
				iLeftIndex = (iLeftIndex + 1) % MAX_ROUND_POINT;
				xFoundLeft = TRUE;
				break;
			}

			if(RSDATADEAL(pbyRoundData[iLeftIndex]) < fThreshold)
			{
				xFoundLeft = TRUE;
				break;
			}

			if(iLeftIndex == iColorCenter)
			{
				iLeftIndex = (iLeftIndex + 1) % MAX_ROUND_POINT;
				break;
			}
		}

		if(!xFoundLeft)
			iLeftIndex = (iStartIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;

		// 7. 从最大值位置向右搜索第一个小于阈值的点
		iRightIndex = iColorCenter;
		xFoundRight = FALSE;

		for(iSearchCount = 0; iSearchCount < (2 * iExtendLen + 1); iSearchCount++)
		{
			iRightIndex++;
			if(iRightIndex >= MAX_ROUND_POINT)
				iRightIndex = 0;

			if(!KS_PointInSet(iRightIndex, iStartIndex, iEndIndex))
			{
				iRightIndex = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				xFoundRight = TRUE;
				break;
			}

			if(RSDATADEAL(pbyRoundData[iRightIndex]) < fThreshold)
			{
				xFoundRight = TRUE;
				break;
			}

			if(iRightIndex == iColorCenter)
			{
				iRightIndex = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				break;
			}
		}

		if(!xFoundRight)
			iRightIndex = (iEndIndex + 1) % MAX_ROUND_POINT;

		// 8. 对左边界进行线性插值
		iLeftIndexPrev = (iLeftIndex + 1) % MAX_ROUND_POINT;
		byLeftVal = RSDATADEAL(pbyRoundData[iLeftIndex]);
		byLeftValPrev = RSDATADEAL(pbyRoundData[iLeftIndexPrev]);

		if(byLeftValPrev > byLeftVal)
		{
			fSlope = (float)(byLeftValPrev - byLeftVal);
			fLeftPos = (float)iLeftIndex + (fThreshold - byLeftVal) / fSlope;
		}
		else
		{
			fLeftPos = (float)iLeftIndex;
		}

		// 9. 对右边界进行线性插值
		iRightIndexNext = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
		byRightVal = RSDATADEAL(pbyRoundData[iRightIndex]);
		byRightValNext = RSDATADEAL(pbyRoundData[iRightIndexNext]);

		if(byRightValNext > byRightVal)
		{
			fSlope = (float)(byRightValNext - byRightVal);
			fRightPos = (float)iRightIndex - (fThreshold - byRightVal) / fSlope;
		}
		else
		{
			fRightPos = (float)iRightIndex;
		}

		// 10. 计算宽度
		if(fRightPos >= fLeftPos)
		{
			fResult = fRightPos - fLeftPos;
		}
		else
		{
			fResult = (MAX_ROUND_POINT - fLeftPos) + fRightPos;
		}
		fWidthRS = fResult * iGirth / MAX_ROUND_POINT;
		if (fWidthRS == 25.5)
			fWidthRS = 25.4;//25.5作为错误码上传
		return fWidthRS;
	}
	else//单极性
	{
	//	byRoundData = pbyRoundData[i];//自己的值
	 // 参数检查 (保持不变)
		if(pbyRoundData == 0 || iGirth <= 0)
			return 25.5f; // 参数错误 错误码

		if(iColorCenter < 0 || iColorCenter >= MAX_ROUND_POINT)
			return 25.5f; // 参数错误 错误码

		// 1. 计算延伸长度 (保持不变)
		if(iGirth != 0)
			iExtendLen = (uint16_t)((10 * MAX_ROUND_POINT) / iGirth);
		else
			iExtendLen = 0;


		// 2. 基于中心构建环形窗口
		iStartIndex = iColorCenter - iExtendLen;
		iEndIndex = iColorCenter + iExtendLen;

		// 处理环形回绕
		if(iStartIndex < 0)
			iStartIndex += MAX_ROUND_POINT;
		if(iEndIndex >= MAX_ROUND_POINT)
			iEndIndex -= MAX_ROUND_POINT;

		// 5. 计算阈值 (保持不变)
		fThreshold = (byMaxValue + fBaseline) / 2.0f;

		// 6. 从最大值位置向左搜索第一个小于阈值的点
		iLeftIndex = iColorCenter;
		xFoundLeft = FALSE;

		for(iSearchCount = 0; iSearchCount < (2 * iExtendLen + 1); iSearchCount++)
		{
			iLeftIndex--;
			if(iLeftIndex < 0)
				iLeftIndex = MAX_ROUND_POINT - 1;

			if(!KS_PointInSet(iLeftIndex, iStartIndex, iEndIndex))
			{
				iLeftIndex = (iLeftIndex + 1) % MAX_ROUND_POINT;
				xFoundLeft = TRUE;
				break;
			}

			if(pbyRoundData[iLeftIndex] < fThreshold)
			{
				xFoundLeft = TRUE;
				break;
			}

			if(iLeftIndex == iColorCenter)
			{
				iLeftIndex = (iLeftIndex + 1) % MAX_ROUND_POINT;
				break;
			}
		}

		if(!xFoundLeft)
			iLeftIndex = (iStartIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;

		// 7. 从最大值位置向右搜索第一个小于阈值的点
		iRightIndex = iColorCenter;
		xFoundRight = FALSE;

		for(iSearchCount = 0; iSearchCount < (2 * iExtendLen + 1); iSearchCount++)
		{
			iRightIndex++;
			if(iRightIndex >= MAX_ROUND_POINT)
				iRightIndex = 0;

			if(!KS_PointInSet(iRightIndex, iStartIndex, iEndIndex))
			{
				iRightIndex = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				xFoundRight = TRUE;
				break;
			}

			if(pbyRoundData[iRightIndex] < fThreshold)
			{
				xFoundRight = TRUE;
				break;
			}

			if(iRightIndex == iColorCenter)
			{
				iRightIndex = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
				break;
			}
		}

		if(!xFoundRight)
			iRightIndex = (iEndIndex + 1) % MAX_ROUND_POINT;

		// 8. 对左边界进行线性插值
		iLeftIndexPrev = (iLeftIndex + 1) % MAX_ROUND_POINT;
		byLeftVal = pbyRoundData[iLeftIndex];
		byLeftValPrev = pbyRoundData[iLeftIndexPrev];

		if(byLeftValPrev > byLeftVal)
		{
			fSlope = (float)(byLeftValPrev - byLeftVal);
			fLeftPos = (float)iLeftIndex + (fThreshold - byLeftVal) / fSlope;
		}
		else
		{
			fLeftPos = (float)iLeftIndex;
		}

		// 9. 对右边界进行线性插值
		iRightIndexNext = (iRightIndex - 1 + MAX_ROUND_POINT) % MAX_ROUND_POINT;
		byRightVal = pbyRoundData[iRightIndex];
		byRightValNext = pbyRoundData[iRightIndexNext];

		if(byRightValNext > byRightVal)
		{
			fSlope = (float)(byRightValNext - byRightVal);
			fRightPos = (float)iRightIndex - (fThreshold - byRightVal) / fSlope;
		}
		else
		{
			fRightPos = (float)iRightIndex;
		}

		// 10. 计算宽度
		if(fRightPos >= fLeftPos)
		{
			fResult = fRightPos - fLeftPos;
		}
		else
		{
			fResult = (MAX_ROUND_POINT - fLeftPos) + fRightPos;
		}
		fWidthRS = fResult * iGirth / MAX_ROUND_POINT;
		if (fWidthRS == 25.5)
			fWidthRS = 25.4;//25.5作为错误码上传
		return fWidthRS;
	}

}


/**
 * @brief 寻找接近的值
 * @param panLabelPosTemp 位置数组指针
 * @param byFindCurCount 数据个数
 * @param nThreshold 阈值
 * @return 成功返回正确位置，失败返回-1
 */
//static short nStatisticalLocation( short *panLabelPosTemp, unsigned char byFindCurCount,short nThreshold)
//{
//	short nDistances[REPEAT_SEARCH_ROUNDS]={0};
//	unsigned char byStatisticalCount=0;//统计个数
//	short nMeanLocation = 0;
//	for (unsigned char byIdx = 0; byIdx < byFindCurCount; byIdx++)
//	{
//		for (unsigned char byIdy = byIdx+1; byIdy < byFindCurCount; byIdy++)
//		{
//			nDistances[byIdx] = nCircularDistance(panLabelPosTemp[byIdx], panLabelPosTemp[byIdy]);
//			if (abs(nDistances[byIdx]) < nThreshold)
//			{
//				nMeanLocation = nMeanLocation + panLabelPosTemp[byIdx];
//				byStatisticalCount++;
//			}
//		}
//	}
//
//	if (byStatisticalCount >=2 )
//	{
//		return (short )(nMeanLocation / byStatisticalCount);
//	}
//	else
//	{
//		return -1;
//	}
//}

///**
// * @brief 主MATLAB接口函数
// * @param pstInput MATLAB输入参数
// * @param pstOutput MATLAB输出结果
// * @return 成功返回1，失败返回0
// */
//#ifndef DEBUG_Mode
//int nMainMatlabInterfaceFixed(const MatlabInputT *pstInput, MatlabOutputT *pstOutput ,StGlobalParam *i_pstStGlobalParam,uint8_t xDealRsData)
//{
//   // PRINT_INFO("========== 开始MATLAB接口处理 ==========\n");
//	if ( pstInput == 0 || pstOutput == 0 || i_pstStGlobalParam == 0)
//	{
//		i_pstStGlobalParam->iError_Msg =201; //指针错误
//		return 0;
//	}
//	static BYTE byMarkStep = 0;  // 状态机控制
//	BYTE byErrorMark_Msg=0;//错误码
//	static MarkTemplateT stPreTemplate = {0}; // 创建当前颜色模板
//	static MarkTemplateT stCurTemplate = {0}; // 创建前一个颜色模板
//	static MarkTemplateT stCurResult = {0};
//	static MarkTemplateT stPreResult = {0}; // 检测前一个颜色标记
//	static SignalDetectorT stDetector = {0};
//	static BYTE xPreFlag_AutoAdj_En = 0; //记录上一次的值，进行一次初始化模版
//	//static BYTE xPerLocalAxisRollerDn = 0;//记录一下合压状态
//	static BYTE byFindCurCount=0;//本色寻找次数
//	static BYTE byFindPerCount = 0;//前色寻找次数
//	unsigned char xInclNegative10vSignal = KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,9);//双极性;
//	if (pstInput==0 || pstOutput==0 || i_pstStGlobalParam==0  )return -1;
//	if (i_pstStGlobalParam->xFlag_AutoAdj_En == 0)
//	{
////		byErrCodeMsg=0;
////		i_pstStGlobalParam->byDetectedSignalCount = 0;
////		i_pstStGlobalParam->iError_Msg =0;
////		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
////		i_pstStGlobalParam->iCurLabelPos = -1;
////		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
////		i_pstStGlobalParam->iPreLabelPos = -1;
////		byMarkStep = 0;
//	}
//	if (xPreFlag_AutoAdj_En == 0 && i_pstStGlobalParam->xFlag_AutoAdj_En == 1)
//	{
//		byErrCodeMsg=0;
//		i_pstStGlobalParam->iError_Msg =0;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
//		i_pstStGlobalParam->iCurLabelPos = -1;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
//        byMarkStep = 1;
//	}
//	xPreFlag_AutoAdj_En = i_pstStGlobalParam->xFlag_AutoAdj_En;
//	//2026.03.24.225105+对粗采样数据按照极性处理
//
//
//	switch (byMarkStep) {
//	case 1:  //打开了该色的全自动套印 初始化一次模版
//		 vInitDualWindowDetector(&stDetector, pstInput->fGirth, pstInput->cMeanOffset,
//								pstInput->nMinWidth, pstInput->nMaxWidth, pstInput->nMaxGap);
//
//		 unsigned char byAmendmentTemp = (unsigned char) sqrt(stDetector.nInnerWindowSize*stDetector.nOuterWindowSize/4.0);
//		 vCreateTemplateFromMatlabInputFixed(pstInput, 1, pstInput->fGirth, &stCurTemplate,byAmendmentTemp);
//		 vCreateTemplateFromMatlabInputFixed(pstInput, 0, pstInput->fGirth, &stPreTemplate,byAmendmentTemp);
//		 byErrorMark_Msg =0;
//		 byMarkStep = 2;//等待本色本色合压
//		break;
//	case 2: //等待本色本色合压以及粗采样更新
//		//粗采样更新时 pstStAxisParam -> iARMRunNum==1
//		if ((i_pstStGlobalParam -> xLocalAxisRollerDn ) && i_pstStGlobalParam->xFlag_FindFirstMark && xDealRsData)
//		{
//			pstOutput->uiRSampleCounter = i_pstStGlobalParam -> uiRSampleCounter; //初始化一下使用的粗采样计数
//			byFindCurCount=0; //初始化寻找次数
//			byErrorMark_Msg =0;
//			byMarkStep = 3; // 初始化信号检测器
//		}
//
//		break;
//	case 3: // 初始化信号检测器
//		if (byFindCurCount > REPEAT_SEARCH_ROUNDS) //已经找3圈了还没找到
//		{
//			byErrorMark_Msg =55 ; //本色三次都没有找到
//			byMarkStep = 8; //跳转到本色寻找失败
//			break;
//		}
//		if(pstOutput->uiRSampleCounter != i_pstStGlobalParam -> uiRSampleCounter )//保证使用的是新的一圈的数据，从后续步骤跳转来的，需要等到粗采样计数更新后再来一次
//		{
//
//			i_pstStGlobalParam -> xFlag_FindFirstMark = 1;//开始寻找当前色
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			vInitStateMachine(&(stDetector));
//			byErrorMark_Msg =0;
//			byMarkStep = 4;
//		}
//		break;
//	case 4: // 处理信号帧
//		 vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
//		 i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
//		 //信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
//		 if(stDetector.stSignalList.byCount == (MAX_SIGNALS -1))
//		 {
//			 byErrorMark_Msg =51; //当前色信号数量太多
//			 byMarkStep = 3; //重新初始化重新找标
//		 }
//		 else
//		 {
//			 byErrorMark_Msg =0;
//			 byMarkStep = 5;//进行模版匹配
//		 }
//		break;
//	case 5: //进行模版匹配
//
//		vDetectMarksWithLightNewMatching(&stDetector, &stCurTemplate, &stCurResult);
//		byFindCurCount = byFindCurCount +1;
//		 if ( stCurResult.cFound == 1)
//		 {
//			 byErrorMark_Msg =0;
//			 byMarkStep = 6; //输出结果
//		 }
//		 else
//		 {
//			 byErrorMark_Msg =53; //找本色模版匹配没有对上
//			 byMarkStep = 3; ////再来一圈
//
//		 }
//		break;
//	case 6://统计二三圈的值
//		stDetector.anCurLabelPosTemp[1]=stDetector.anCurLabelPosTemp[0];
//		stDetector.anCurLabelPosTemp[0]=stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		if (byFindCurCount > 1 &&
//				abs(nCircularDistance(stDetector.anCurLabelPosTemp[1],stDetector.anCurLabelPosTemp[0]))<
//				stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId]*2)
//		{
//			byErrorMark_Msg =0;
//			byMarkStep = 7; //输出结果
//		}
//		else
//		{
//			byErrorMark_Msg =53; //找本色模版匹配没有对上
//			byMarkStep = 3; ////再来一圈
//		}
//		byFindCurCount = byFindCurCount +1;
////		 if ( stCurResult.cFound == 1)
////		 {
////			 stDetector.anCurLabelPosTemp[byFindCurCount]=stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
////			 byFindCurCount = byFindCurCount +1;
////
////			 if (byFindCurCount < REPEAT_SEARCH_ROUNDS-1)//已经寻找3圈了
////			 {
////				 byErrorMark_Msg =0;
////				 byMarkStep = 3; //重新初始化重新找标
////			 }
////			 else if (byFindCurCount >= REPEAT_SEARCH_ROUNDS-1)
////			 {
////				 stCurResult.anLabelPos[pstInput->byCurTriangleMarkId] =
////						 nStatisticalLocation(&(stDetector.anCurLabelPosTemp[0]), byFindCurCount,stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId]*3);
////				 if(stCurResult.anLabelPos[pstInput->byCurTriangleMarkId] != -1)
////				 {
////					 if (byFindCurCount == REPEAT_SEARCH_ROUNDS -1)
////					 {
////						 byErrorMark_Msg =0;
////						 byMarkStep = 7; //输出结果
////					 }
////					 else
////					 {
////						 byErrorMark_Msg =54;//三圈没找到，再找一圈
////						 byMarkStep = 3; //输出结果
////					 }
////				 }
////				 else
////				 {
////					 byErrorMark_Msg =53; //找本色模版匹配没有对上
////					 byMarkStep = 8; //输出结果
////				 }
////			 }
////		 }
////		 else
////		 {
////			 byFindCurCount = byFindCurCount +1;
////			 byErrorMark_Msg =52; //找本色模版匹配没有对上
////			 byMarkStep = 3;//重新初始化重新找标
////			 if (byFindCurCount > REPEAT_SEARCH_ROUNDS)
////			 {
////				 byErrorMark_Msg =53; //找本色模版匹配没有对上
////				 byMarkStep = 8; //输出结果
////			 }
////		 }
//		break;
//	case 7://输出本色结果
//		pstOutput->anCurLabelPos = stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		pstOutput->anCurLabelRadius = stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId];
//		pstOutput->cCurFound = stCurResult.cFound;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = pstOutput->cCurFound;
//		i_pstStGlobalParam->iCurLabelPos = pstOutput->anCurLabelPos;
//		byErrorMark_Msg =0;
//		byMarkStep = 12; //准备寻找前一色
//		//SignalDetectorT *pstDetector = &stDetector;
//		break;
//	case 8: //本色寻找失败
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
//		i_pstStGlobalParam->iCurLabelPos = -1;
//		if (i_pstStGlobalParam->xCurManuAdjust == 1)
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byErrorMark_Msg =0; //初始化寻找次数
//			byMarkStep = 2;
//		}
//		break;
//	case 12://准备寻找前一色
//		//粗采样更新时 i_pstStGlobalParam -> iARMRunNum==1
//		if (i_pstStGlobalParam->xFlag_FindPreMark == 1 && xDealRsData)//主站根据料长计算可以开始寻找前一色
//		{
//			byFindPerCount=0; //初始化寻找次数
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byErrorMark_Msg =0;
//			byMarkStep = 13; // 初始化信号检测器
//		}
//		break;
//	case 13:// 初始化信号检测器
//		if (byFindPerCount > REPEAT_SEARCH_ROUNDS ) //已经找3圈了还没找到
//		{
//			byErrorMark_Msg =65; //前色寻找失败
//			byMarkStep = 18; //跳转到前色寻找失败
//			break;
//		}
//		if(pstOutput->uiRSampleCounter != i_pstStGlobalParam -> uiRSampleCounter)//不论是后续跳转来的，还是第一次进来的，都等一圈
//		{
//			//byFindPerCount = byFindPerCount +1;
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			vInitStateMachine(&(stDetector));
//			byErrorMark_Msg =0;
//			byMarkStep = 14;// 处理信号帧
//		}
//		break;
//	case 14:// 处理信号帧
//		//2026.03.24.225105+对粗采样数据按照极性处理
//		vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
//		i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
//		//信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
//		if(i_pstStGlobalParam->byDetectedSignalCount == (MAX_SIGNALS -1))
//		{
//			byErrorMark_Msg =61; //找前色信号数量太多
//			byMarkStep = 13; //重新初始化重新找标
//		}
//		else
//		{
//			byErrorMark_Msg =0;
//			 byMarkStep = 15;//进行模版匹配
//		}
//		break;
//	case 15://进行模版匹配前一色
//		vDetectMarksWithLightNewMatching(&stDetector,  &stPreTemplate, &stPreResult);
//		byFindPerCount = byFindPerCount +1;
//		 if ( stPreResult.cFound == 1)
//		 {
//			 byErrorMark_Msg =0;
//			 byMarkStep = 16; //输出结果
//		 }
//		 else
//		 {
//			 byErrorMark_Msg =63; //找本色模版匹配没有对上
//			 byMarkStep = 13; //再来一圈
//		 }
//		//byMarkStep = 16; //统计三圈的值
//		break;
//	case 16://统计三圈的值
//		stDetector.anPreLabelPosTemp[1]=stDetector.anPreLabelPosTemp[0];
//		stDetector.anPreLabelPosTemp[0]=stPreResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		if (byFindPerCount > 1 &&
//				abs(nCircularDistance(stDetector.anPreLabelPosTemp[1],stDetector.anPreLabelPosTemp[0]))<
//				stPreResult.anLabelRadius[pstInput->byCurTriangleMarkId]*2)
//		{
//			byErrorMark_Msg =0;
//			byMarkStep = 17; //输出结果
//		}
//		else
//		{
//			byErrorMark_Msg =63; //找本色模版匹配没有对上
//			byMarkStep = 13; ////再来一圈
//		}
////		 if ( stPreResult.cFound == 1)
////		 {
////			 stDetector.anPreLabelPosTemp[byFindPerCount]=stPreResult.anLabelPos[pstInput->byPreTriangleMarkId];
////			 byFindPerCount = byFindPerCount +1;
////
////			 if (byFindPerCount < REPEAT_SEARCH_ROUNDS-1)//已经寻找3圈了
////			 {
////				 byErrorMark_Msg =0;
////				 byMarkStep = 13; //重新初始化重新找标
////			 }
////			 else if (byFindPerCount >= REPEAT_SEARCH_ROUNDS-1)
////			 {
////				 stPreResult.anLabelPos[pstInput->byPreTriangleMarkId] =
////						 nStatisticalLocation(&(stDetector.anPreLabelPosTemp[0]), byFindPerCount,stPreResult.anLabelRadius[pstInput->byPreTriangleMarkId]*3);
////				 if(stPreResult.anLabelPos[pstInput->byPreTriangleMarkId] != -1)
////				 {
////					 if (byFindPerCount == REPEAT_SEARCH_ROUNDS -1)
////					 {
////						 byErrorMark_Msg =0;
////						 byMarkStep = 17; //输出结果
////					 }
////					 else
////					 {
////						 byErrorMark_Msg =64;//三圈没找到，再找一圈
////						 byMarkStep = 13; //再找一圈
////					 }
////				 }
////				 else
////				 {
////					 byErrorMark_Msg =53; //找本色模版匹配没有对上
////					 byMarkStep = 8; //输出结果
////				 }
////			 }
////		 }
////		 else
////		 {
////			 byFindPerCount = byFindPerCount +1;
////			 byErrorMark_Msg =52; //找本色模版匹配没有对上
////			 byMarkStep = 3;//重新初始化重新找标
////			 if (byFindPerCount > REPEAT_SEARCH_ROUNDS)
////			 {
////				 byErrorMark_Msg =63; //找本色模版匹配没有对上
////				 byMarkStep = 18; //输出结果
////			 }
////		 }
//		break;
//	case 17://输出前一色结果
//		pstOutput->anPreLabelPos = stPreResult.anLabelPos[pstInput->byPreTriangleMarkId];
//		pstOutput->anPreLabelRadius = stPreResult.anLabelRadius[pstInput->byPreTriangleMarkId];
//		pstOutput->cPreFound = stPreResult.cFound;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = pstOutput->cPreFound;
//		i_pstStGlobalParam->iPreLabelPos = pstOutput->anPreLabelPos;
//		byMarkStep = 0; //本色与当前色都找到了，任务完成
//		byErrorMark_Msg =0; //找前一色未寻找到KCODE或者Taps
//		break;
//	case 18://需要人工干预调整
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
//		if (i_pstStGlobalParam->xPreCurManuAdjust == 1 )
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byFindPerCount = 0;
//			byErrorMark_Msg =0;
//			byMarkStep = 12;
//		}
//		break;
//	case 0://空闲状态
//		break;
//	default:
//		;
//	}
//	i_pstStGlobalParam->byErrorMark_Msg =byErrorMark_Msg;
//	i_pstStGlobalParam->byMarkStep =byMarkStep;
//    return 1;
//}
//
//#else
//int nMainMatlabInterfaceFixed(const MatlabInputT *pstInput, MatlabOutputT *pstOutput ,StGlobalParam *i_pstStGlobalParam,uint8_t xDealRsData)
//{
//   // PRINT_INFO("========== 开始MATLAB接口处理 ==========\n");
//	if ( pstInput == 0 || pstOutput == 0 || i_pstStGlobalParam == 0)
//	{
//		i_pstStGlobalParam->iError_Msg =201; //指针错误
//		return 0;
//	}
//	static BYTE byMarkStep = 0;  // 状态机控制
////	static BYTE byErrorMark_Msg=0;//错误码
//	static MarkTemplateT stPreTemplate = {0}; // 创建当前颜色模板
//	static MarkTemplateT stCurTemplate = {0}; // 创建前一个颜色模板
//	static MarkTemplateT stCurResult = {0};
//	static MarkTemplateT stPreResult = {0}; // 检测前一个颜色标记
//	static SignalDetectorT stDetector = {0};
//	static BYTE xPreFlag_AutoAdj_En = 0; //记录上一次的值，进行一次初始化
//	//static BYTE xPerLocalAxisRollerDn = 0;//记录一下合压状态
//	static BYTE byFindCurCount=0;//本色寻找次数
//	static BYTE byFindPerCount = 0;//前色寻找次数
//
//
//	unsigned char xInclNegative10vSignal = KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,9);//双极性;
//	if (pstInput==0 || pstOutput==0 || i_pstStGlobalParam==0  )return -1;
//	if (i_pstStGlobalParam->xFlag_AutoAdj_En == 0)
//	{
////		byErrCodeMsg=0;
////		i_pstStGlobalParam->byDetectedSignalCount = 0;
////		i_pstStGlobalParam->iError_Msg =0;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
////		i_pstStGlobalParam->iCurLabelPos = -1;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
////		i_pstStGlobalParam->iPreLabelPos = -1;
////		byMarkStep = 0;
//	}
//	if (xPreFlag_AutoAdj_En == 0 && i_pstStGlobalParam->xFlag_AutoAdj_En == 1)
//	{
//		byErrCodeMsg=0;
//		i_pstStGlobalParam->byFlag_CommFromMaster =0;
//		i_pstStGlobalParam->xFlag_FindCurDone = 0;
//		i_pstStGlobalParam->iError_Msg =0;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
//		i_pstStGlobalParam->iCurLabelPos = -1;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
//        byMarkStep = 1;
//
//	}
//	xPreFlag_AutoAdj_En = i_pstStGlobalParam->xFlag_AutoAdj_En;
//	//2026.03.24.225105+对粗采样数据按照极性处理
//
//
//	switch (byMarkStep) {
//	case 1:  //打开了该色的全自动套印 初始化一次模版
//		 stDetector.rOuterCoff = i_pstStGlobalParam->rOuterCoff;
//		 stDetector.rInnerCoff = i_pstStGlobalParam->rInnerCoff;
//		 stDetector.rSpotWidth = i_pstStGlobalParam->rSpotWidth;
//		 vInitDualWindowDetector(&stDetector, pstInput->fGirth, pstInput->cMeanOffset,
//								pstInput->nMinWidth, pstInput->nMaxWidth, pstInput->nMaxGap);
//
//		 unsigned char byAmendmentTemp = (unsigned char) sqrt(stDetector.nInnerWindowSize*stDetector.nOuterWindowSize/4.0);
//		 vCreateTemplateFromMatlabInputFixed(pstInput, 1, pstInput->fGirth, &stCurTemplate,byAmendmentTemp);
//		 vCreateTemplateFromMatlabInputFixed(pstInput, 0, pstInput->fGirth, &stPreTemplate,byAmendmentTemp);
//		 //byErrorMark_Msg =0;
//		 byMarkStep = 2;//等待本色本色合压
//		break;
//	case 2: //等待本色本色合压以及粗采样更新
//		//粗采样更新时 pstStAxisParam -> iARMRunNum==1 //xDealRsData
//		if ((i_pstStGlobalParam -> xLocalAxisRollerDn ) && i_pstStGlobalParam->xFlag_FindFirstMark )
//		{
//			i_pstStGlobalParam->xFlag_FindCurDone = 0;
//			//i_pstStGlobalParam->xFlag_FindCurDone = 0;//当前色寻找完成
//			pstOutput->uiRSampleCounter = i_pstStGlobalParam -> uiRSampleCounter; //初始化一下使用的粗采样计数
//			byFindCurCount=0; //初始化寻找次数
//			//byErrorMark_Msg =0;
//			byMarkStep = 3; // 初始化信号检测器
//		}
//		break;
//	case 3: // 初始化信号检测器
////		if (byFindCurCount > REPEAT_SEARCH_ROUNDS) //已经找3圈了还没找到
////		{
////			byErrorMark_Msg =55 ; //本色三次都没有找到
////			byMarkStep = 8; //跳转到本色寻找失败
////			break;
////		}
//		i_pstStGlobalParam->xFlag_FindCurDone = 0;
//		if(abs (pstOutput->uiRSampleCounter - i_pstStGlobalParam -> uiRSampleCounter)>1 )//保证使用的是新的一圈的数据，从后续步骤跳转来的，需要等到粗采样计数更新后再来一次
//		{
//			i_pstStGlobalParam -> xFlag_FindFirstMark = 1;//开始寻找当前色
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			vInitStateMachine(&(stDetector));
//			//byErrorMark_Msg =0;
//			byMarkStep = 4;
//		}
//		break;
//	case 4: // 处理信号帧
//		 vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
//		 i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
//		 //信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
//		 if(stDetector.stSignalList.byCount == (MAX_SIGNALS -1))
//		 {
//			 //byErrorMark_Msg =51; //当前色信号数量太多
//			 byMarkStep = 3; //重新初始化重新找标
//		 }
//		 else
//		 {
//			 //byErrorMark_Msg =0;
//			 byMarkStep = 5;//进行模版匹配
//		 }
//		break;
//	case 5: //进行模版匹配
//		static LightDbscanT stDbscanCur={0};
//		vDetectMarksWithLightNewMatching(&stDbscanCur,&stDetector, &stCurTemplate, &stCurResult);
//		byFindCurCount = byFindCurCount +1;
//		 if ( stCurResult.cFound == 1)
//		 {
//			 //byErrorMark_Msg =0;
//			 byMarkStep = 7; //输出结果
//		 }
//		 else
//		 {
//			 //byErrorMark_Msg =53; //找本色模版匹配没有对上
//			 byMarkStep = 8; ////输出失败结果
//		 }
//		break;
////	case 6: //无效了，因为现在靠主站反馈来进行确认是否成功
////		stDetector.anCurLabelPosTemp[1]=stDetector.anCurLabelPosTemp[0];
////		stDetector.anCurLabelPosTemp[0]=stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
////		if (byFindCurCount > 1 &&
////				abs(nCircularDistance(stDetector.anCurLabelPosTemp[1],stDetector.anCurLabelPosTemp[0]))<
////				stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId]*2)
////		{
////			byErrorMark_Msg =0;
////			byMarkStep = 7; //输出结果
////		}
////		else
////		{
////			byErrorMark_Msg =53; //找本色模版匹配没有对上
////			byMarkStep = 3; ////再来一圈
////		}
////
////		break;
//	case 7://输出本色结果
//		float fWidthRS = KsColorMarkWidthCalculatebyRS(xInclNegative10vSignal, pstInput->pabyImageData, pstInput->fBaseLine,
//				pstOutput->anCurLabelPos,pstInput->fGirth,
//				 stCurResult.abySignalMinValue[pstInput->byCurTriangleMarkId]);
//		pstOutput->anCurLabelPos = stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		pstOutput->anCurLabelRadius = stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId];
//		pstOutput->cCurFound = stCurResult.cFound;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = pstOutput->cCurFound;
//		i_pstStGlobalParam->iCurLabelPos = pstOutput->anCurLabelPos;
//		i_pstStGlobalParam-> byWidthRS =  (unsigned char) (fWidthRS *10);
//		//byErrorMark_Msg =0;
//		i_pstStGlobalParam->xFlag_FindCurDone = 1;
//		//byMarkStep = 12; //准备寻找前一色
//		//  && //主站获取信息成功了
//		if	(GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) || i_pstStGlobalParam->xCurManuAdjust == 1) //程序或者人工复位再来一圈
//		{
//			i_pstStGlobalParam->xFlag_FindCurDone = 0;
//			//byErrorMark_Msg =0;
//			byMarkStep = 3;//再来一圈
//		}
//		if (i_pstStGlobalParam->xFlag_FindPreMark == 1)//主站根据料长计算可以开始寻找前一色，前一色到后寻找前一色
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byFindPerCount=0; //初始化寻找次数
//			//byErrorMark_Msg =0;
//			byMarkStep = 13; // 初始化信号检测器
//		}
//		//SignalDetectorT *pstDetector = &stDetector;
//		break;
//	case 8: //本色寻找失败
//		i_pstStGlobalParam->xFlag_FindFirstSuccess =0;//必须是1，否则主站不执行左三右六
//		i_pstStGlobalParam->iCurLabelPos = -1;
//		i_pstStGlobalParam-> byWidthRS =  255 ;//错误宽度
//		i_pstStGlobalParam->xFlag_FindCurDone = 1;
//		// (GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) && //主站处理获取信息成功了
//		 if(GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) ||  i_pstStGlobalParam->xCurManuAdjust == 1) //程序或者人工复位再来一圈
//		{
//			i_pstStGlobalParam->xFlag_FindCurDone = 0;
//			//byErrorMark_Msg =0;
//			byMarkStep = 3;//再来一圈
//		}
//		if (i_pstStGlobalParam->xFlag_FindPreMark == 1)//主站根据料长计算可以开始寻找前一色，前一色到后寻找前一色
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byFindPerCount=0; //初始化寻找次数
//			//byErrorMark_Msg =0;
//			byMarkStep = 13; // 初始化信号检测器
//		}
//		break;
////	case 12://该步无效准备寻找前一色
////		//粗采样更新时 i_pstStGlobalParam -> iARMRunNum==1
////		if (i_pstStGlobalParam->xFlag_FindPreMark == 1 && xDealRsData)//主站根据料长计算可以开始寻找前一色
////		{
////			byFindPerCount=0; //初始化寻找次数
////			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
////			byErrorMark_Msg =0;
////			byMarkStep = 13; // 初始化信号检测器
////		}
////		break;
//	case 13:// 初始化信号检测器
//		if (byFindPerCount > REPEAT_SEARCH_ROUNDS ) //已经找3圈了还没找到
//		{
//			//byErrorMark_Msg =65; //前色寻找失败
//			byMarkStep = 18; //跳转到前色寻找失败
//			break;
//		}
//		if(pstOutput->uiRSampleCounter != i_pstStGlobalParam -> uiRSampleCounter)//不论是后续跳转来的，还是第一次进来的，都等一圈
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			vInitStateMachine(&(stDetector));
//			//byErrorMark_Msg =0;
//			byMarkStep = 14;// 处理信号帧
//		}
//		break;
//	case 14:// 处理信号帧
//		//2026.03.24.225105+对粗采样数据按照极性处理
//		vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
//		i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
//		//信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
//		if(i_pstStGlobalParam->byDetectedSignalCount == (MAX_SIGNALS -1))
//		{
//			//byErrorMark_Msg =61; //找前色信号数量太多
//			byMarkStep = 13; //重新初始化重新找标
//		}
//		else
//		{
//			//byErrorMark_Msg =0;
//			 byMarkStep = 15;//进行模版匹配
//		}
//		break;
//	case 15://进行模版匹配前一色
//		static LightDbscanT stDbscanPre={0};
//		vDetectMarksWithLightNewMatching(&stDbscanPre,&stDetector,  &stPreTemplate, &stPreResult);
//		byFindPerCount = byFindPerCount +1;
//		 if ( stPreResult.cFound == 1)
//		 {
//			 //byErrorMark_Msg =0;
//			 byMarkStep = 16; //输出结果
//		 }
//		 else
//		 {
//			 //byErrorMark_Msg =63; //找本色模版匹配没有对上
//			 byMarkStep = 13; //再来一圈
//		 }
//		//byMarkStep = 16; //统计三圈的值
//		break;
//	case 16://统计三圈的值
//		stDetector.anPreLabelPosTemp[1]=stDetector.anPreLabelPosTemp[0];
//		stDetector.anPreLabelPosTemp[0]=stPreResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		if (byFindPerCount > 1 &&
//				abs(nCircularDistance(stDetector.anPreLabelPosTemp[1],stDetector.anPreLabelPosTemp[0]))<
//				stPreResult.anLabelRadius[pstInput->byCurTriangleMarkId]*2)
//		{
//			//byErrorMark_Msg =0;
//			byMarkStep = 17; //输出结果
//		}
//		else
//		{
//			//byErrorMark_Msg =63; //找本色模版匹配没有对上
//			byMarkStep = 13; ////再来一圈
//		}
//		break;
//	case 17://输出前一色结果
//		pstOutput->anPreLabelPos = stPreResult.anLabelPos[pstInput->byPreTriangleMarkId];
//		pstOutput->anPreLabelRadius = stPreResult.anLabelRadius[pstInput->byPreTriangleMarkId];
//		pstOutput->cPreFound = stPreResult.cFound;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = pstOutput->cPreFound;
//		i_pstStGlobalParam->iPreLabelPos = pstOutput->anPreLabelPos;
//		byMarkStep = 0; //本色与当前色都找到了，任务完成
//		//byErrorMark_Msg =0; //找前一色未寻找到KCODE或者Taps
//		break;
//	case 18://需要人工干预调整
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
//		if (i_pstStGlobalParam->xPreCurManuAdjust == 1 )
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byFindPerCount = 0;
//			//byErrorMark_Msg =0;
//			byMarkStep = 13;
//		}
//		break;
//	case 0://空闲状态
//		break;
//	default:
//		;
//	}
//	i_pstStGlobalParam->byMarkStep =byMarkStep;
//    return 1;
//}
//#endif
//
//// 定义线段数量
/**
 * @brief 主MATLAB接口函数
 * @param pstInput MATLAB输入参数
 * @param pstOutput MATLAB输出结果
 * @return 成功返回1，失败返回0
 */
int nMainMatlabInterfaceFixed_New(const MatlabInputT *pstInput, MatlabOutputT *pstOutput ,StGlobalParam *i_pstStGlobalParam,uint8_t xDealRsData)
{
   // PRINT_INFO("========== 开始MATLAB接口处理 ==========\n");
	if ( pstInput == 0 || pstOutput == 0 || i_pstStGlobalParam == 0)
	{
		i_pstStGlobalParam->iError_Msg =201; //指针错误
		return 0;
	}
	static BYTE byMarkStep = 0;  // 状态机控制
//	static BYTE byErrorMark_Msg=0;//错误码
	static MarkTemplateT stPreTemplate = {0}; // 创建当前颜色模板
	static MarkTemplateT stCurTemplate = {0}; // 创建前一个颜色模板
	static MarkTemplateT stCurResult = {0};
	static MarkTemplateT stPreResult = {0}; // 检测前一个颜色标记
	static SignalDetectorT stDetector = {0};
	static BYTE xPreFlag_AutoAdj_En = 0; //记录上一次的值，进行一次初始化
	//static BYTE xPerLocalAxisRollerDn = 0;//记录一下合压状态
	static BYTE byFindCurCount=0;//本色寻找次数
	static BYTE byFindPerCount = 0;//前色寻找次数
	static BYTE xFind_IDLE = 0;//状态机空闲
	unsigned char xInclNegative10vSignal = KSGetDataBit(&i_pstStGlobalParam->dwFlag_Ctl,9);//双极性;
	if (pstInput==0 || pstOutput==0 || i_pstStGlobalParam==0  )return -1;
	if (i_pstStGlobalParam->xFlag_AutoAdj_En == 0)
	{
//		byErrCodeMsg=0;
//		i_pstStGlobalParam->byDetectedSignalCount = 0;
//		i_pstStGlobalParam->iError_Msg =0;
		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
//		i_pstStGlobalParam->iCurLabelPos = -1;
		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
		byMarkStep = 0;
		xFind_IDLE = 1;
#if MARK_FIND_NEW_ALGO
		s_byOwnSigCount = 0;
		s_byOwnSigRecorded = 0;
#endif
#if DENSITY_SHIFT
		s_nOwnShiftToSparse = 0;
		s_byOwnShiftDone = 0;
		i_pstStGlobalParam->xFlag_ShiftValid = 0;
		i_pstStGlobalParam->nShiftToSparse = 0;
#endif
	}
	if (xPreFlag_AutoAdj_En == 0 && i_pstStGlobalParam->xFlag_AutoAdj_En == 1)
	{
		byErrCodeMsg=0;
		i_pstStGlobalParam->byFlag_CommFromMaster =0;
		i_pstStGlobalParam->xFlag_FindCurDone = 0;
		i_pstStGlobalParam->iError_Msg =0;
		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
		i_pstStGlobalParam->iCurLabelPos = -1;
		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
		i_pstStGlobalParam->iPreLabelPos = -1;
#if MARK_FIND_NEW_ALGO
		s_byOwnSigCount = 0;
		s_byOwnSigRecorded = 0;
#endif
#if DENSITY_SHIFT
		s_nOwnShiftToSparse = 0;
		s_byOwnShiftDone = 0;
		i_pstStGlobalParam->xFlag_ShiftValid = 0;
		i_pstStGlobalParam->nShiftToSparse = 0;
#endif
		stDetector.rOuterCoff = i_pstStGlobalParam->rOuterCoff;
		stDetector.rInnerCoff = i_pstStGlobalParam->rInnerCoff;
		stDetector.rSpotWidth = i_pstStGlobalParam->rSpotWidth;
		vInitDualWindowDetector(&stDetector, pstInput->fGirth, pstInput->cMeanOffset,
							pstInput->nMinWidth, pstInput->nMaxWidth, pstInput->nMaxGap);
		xFind_IDLE = 1;
		unsigned char byAmendmentTemp = (unsigned char) sqrt(stDetector.nInnerWindowSize*stDetector.nOuterWindowSize/4.0);
		vCreateTemplateFromMatlabInputFixed(pstInput, 1, pstInput->fGirth, &stCurTemplate,byAmendmentTemp);
		vCreateTemplateFromMatlabInputFixed(pstInput, 0, pstInput->fGirth, &stPreTemplate,byAmendmentTemp);
		 //byErrorMark_Msg =0;
		 byMarkStep = 2;//等待本色本色合压
	}
	xPreFlag_AutoAdj_En = i_pstStGlobalParam->xFlag_AutoAdj_En;

	switch (byMarkStep) {
	case 2:
		//(i_pstStGlobalParam -> xLocalAxisRollerDn ) &&
		xFind_IDLE = 1;
		if ( i_pstStGlobalParam->xFlag_FindFirstMark  && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			i_pstStGlobalParam->xFlag_FindCurDone = 0;
			//i_pstStGlobalParam->xFlag_FindCurDone = 0;//当前色寻找完成
			pstOutput->uiRSampleCounter = i_pstStGlobalParam -> uiRSampleCounter; //初始化一下使用的粗采样计数
			byFindCurCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 3; // 初始化信号检测器
		}
		//主站根据料长计算可以开始寻找前一色，前一色到后寻找前一色 (i_pstStGlobalParam -> xLocalAxisRollerDn ) &&
		if (  i_pstStGlobalParam->xFlag_FindPreMark && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			byFindPerCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 13; // 初始化信号检测器
		}
		break;
	case 3: // 初始化信号检测器
//		if (byFindCurCount > REPEAT_SEARCH_ROUNDS) //已经找3圈了还没找到
//		{
//			byErrorMark_Msg =55 ; //本色三次都没有找到
//			byMarkStep = 8; //跳转到本色寻找失败
//			break;
//		}
		xFind_IDLE = 0;
		i_pstStGlobalParam->xFlag_FindCurDone = 0;
		if(ABS (pstOutput->uiRSampleCounter - i_pstStGlobalParam -> uiRSampleCounter)>1 )//保证使用的是新的一圈的数据，从后续步骤跳转来的，需要等到粗采样计数更新后再来一次
		{
			i_pstStGlobalParam -> xFlag_FindFirstMark = 1;//开始寻找当前色
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			vInitStateMachine(&(stDetector));
			//byErrorMark_Msg =0;
			byMarkStep = 4;
		}
		break;
	case 4: // 处理信号帧
		 xFind_IDLE = 0;
		 vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
		 i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
		 //信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
		 if(stDetector.stSignalList.byCount == (MAX_SIGNALS -1))
		 {
			 //byErrorMark_Msg =51; //当前色信号数量太多
			 byMarkStep = 3; //重新初始化重新找标
		 }
		 else
		 {
			 //byErrorMark_Msg =0;
			 byMarkStep = 5;//进行模版匹配
		 }
		break;
	case 5: //进行模版匹配
		xFind_IDLE = 0;
		static LightDbscanT stDbscanCur={0};
		vDetectMarksWithLightNewMatching(&stDbscanCur,&stDetector, &stCurTemplate, &stCurResult);
		byFindCurCount = byFindCurCount + 1;
		 if ( stCurResult.cFound == 1)
		 {
			 //byErrorMark_Msg =0;
			 byMarkStep = 7; //输出结果
		 }
		 else
		 {
			 //byErrorMark_Msg =53; //找本色模版匹配没有对上
			 byMarkStep = 8; ////输出失败结果
		 }
		break;
//	case 6: //无效了，因为现在靠主站反馈来进行确认是否成功
//		stDetector.anCurLabelPosTemp[1]=stDetector.anCurLabelPosTemp[0];
//		stDetector.anCurLabelPosTemp[0]=stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
//		if (byFindCurCount > 1 &&
//				abs(nCircularDistance(stDetector.anCurLabelPosTemp[1],stDetector.anCurLabelPosTemp[0]))<
//				stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId]*2)
//		{
//			byErrorMark_Msg =0;
//			byMarkStep = 7; //输出结果
//		}
//		else
//		{
//			byErrorMark_Msg =53; //找本色模版匹配没有对上
//			byMarkStep = 3; ////再来一圈
//		}
//
//		break;
	case 7://输出本色结果

		//pstOutput->anCurLabelPos = stCurResult.anLabelPos[pstInput->byCurTriangleMarkId];
		pstOutput->anCurLabelPos =stCurResult.anSignalMinValueId[pstInput->byCurTriangleMarkId];
		pstOutput->anCurLabelRadius = stCurResult.anLabelRadius[pstInput->byCurTriangleMarkId];
#if MARK_FIND_NEW_ALGO
		/* 新增信号法: 找本色成功输出时记下本圈所有有效信号起止(仅首次记一次) */
		if (!s_byOwnSigRecorded)
		{
			unsigned char byCnt = 0;
			for (unsigned char byIdx = 0; byIdx < stDetector.stSignalList.byCount && byIdx < MAX_SIGNALS; byIdx++)
			{
				if (!stDetector.stSignalList.astSignals[byIdx].bValid) continue;
				s_anOwnSigStart[byCnt] = stDetector.stSignalList.astSignals[byIdx].nStart;
				s_anOwnSigEnd[byCnt] = stDetector.stSignalList.astSignals[byIdx].nEnd;
#if NEW_SIGNAL_USE_MIN
				s_abyOwnSigMinVal[byCnt] = stDetector.stSignalList.astSignals[byIdx].bySignalMinValue;
				s_anOwnSigMinPos[byCnt] = stDetector.stSignalList.astSignals[byIdx].nSignalMinValueId;
#endif
				byCnt++;
			}
			s_byOwnSigCount = byCnt;
			s_byOwnColorId = stCurTemplate.byColorId;
			s_byOwnSigRecorded = 1;
		}
#endif
		//将色标位置替换为极值位置  pstOutput->anCurLabelPos -》stCurResult.anSignalMinValueId[pstInput->byCurTriangleMarkId]
		float fWidthRS = KsColorMarkWidthCalculatebyRS(xInclNegative10vSignal, pstInput->pabyImageData, pstInput->fBaseLine,
				stCurResult.anSignalMinValueId[pstInput->byCurTriangleMarkId],pstInput->fGirth,
				 stCurResult.abySignalMinValue[pstInput->byCurTriangleMarkId]);

		pstOutput->cCurFound = stCurResult.cFound;
		i_pstStGlobalParam->xFlag_FindFirstSuccess = pstOutput->cCurFound;
		i_pstStGlobalParam->iCurLabelPos = pstOutput->anCurLabelPos;
#if DENSITY_SHIFT
		/* 密度法: 找本色成功, 用这一圈 (只有本色) 的信号列表算"本色三角标 -> 最宽空白中点"的挪动量, 只记第一次成功 */
		if (pstOutput->cCurFound && !s_byOwnShiftDone)
		{
			s_nOwnShiftToSparse = nCalcOwnShiftToSparse(&stDetector.stSignalList, pstOutput->anCurLabelPos);
			s_byOwnShiftDone = 1;
			i_pstStGlobalParam->nShiftToSparse = s_nOwnShiftToSparse;
		}
#endif
		i_pstStGlobalParam-> byWidthRS =  (unsigned char) (fWidthRS *10);
		xFind_IDLE = 1;
		//byErrorMark_Msg =0;
		//byMarkStep = 2;
		i_pstStGlobalParam->xFlag_FindCurDone = 1;
		if ( i_pstStGlobalParam->xMasterComplete  && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			i_pstStGlobalParam->xFlag_FindCurDone = 0;
			//i_pstStGlobalParam->xFlag_FindCurDone = 0;//当前色寻找完成
			pstOutput->uiRSampleCounter = i_pstStGlobalParam -> uiRSampleCounter; //初始化一下使用的粗采样计数
			byFindCurCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 3; // 初始化信号检测器
		}
		if (  i_pstStGlobalParam->xFlag_FindPreMark && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			byFindPerCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 13; // 初始化信号检测器
		}
		break;
//		//byMarkStep = 12; //准备寻找前一色
//		//  && //主站获取信息成功了
//		if	(GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) || i_pstStGlobalParam->xCurManuAdjust == 1) //程序或者人工复位再来一圈
//		{
//			i_pstStGlobalParam->xFlag_FindCurDone = 0;
//			//byErrorMark_Msg =0;
//			byMarkStep = 3;//再来一圈
//		}

		//SignalDetectorT *pstDetector = &stDetector;

	case 8: //本色寻找失败
		i_pstStGlobalParam->xFlag_FindFirstSuccess =0;//必须是1，否则主站不执行左三右六
		i_pstStGlobalParam->iCurLabelPos = -1;
		i_pstStGlobalParam-> byWidthRS =  255 ;//错误宽度
		xFind_IDLE = 1;
		i_pstStGlobalParam->xFlag_FindCurDone = 1;
		if ( i_pstStGlobalParam->xMasterComplete  && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			i_pstStGlobalParam->xFlag_FindCurDone = 0;
			//i_pstStGlobalParam->xFlag_FindCurDone = 0;//当前色寻找完成
			pstOutput->uiRSampleCounter = i_pstStGlobalParam -> uiRSampleCounter; //初始化一下使用的粗采样计数
			byFindCurCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 3; // 初始化信号检测器
		}
		if (  i_pstStGlobalParam->xFlag_FindPreMark && xFind_IDLE == 1 )
		{
			xFind_IDLE = 0;
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			byFindPerCount=0; //初始化寻找次数
			//byErrorMark_Msg =0;
			byMarkStep = 13; // 初始化信号检测器
		}
		break;

		// (GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) && //主站处理获取信息成功了
//		 if(GetBit((WORD)i_pstStGlobalParam->byFlag_CommFromMaster,6) ||  i_pstStGlobalParam->xCurManuAdjust == 1) //程序或者人工复位再来一圈
//		{
//			i_pstStGlobalParam->xFlag_FindCurDone = 0;
//			//byErrorMark_Msg =0;
//			byMarkStep = 3;//再来一圈
//		}
//		break;
//		if (i_pstStGlobalParam->xFlag_FindPreMark == 1)//主站根据料长计算可以开始寻找前一色，前一色到后寻找前一色
//		{
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byFindPerCount=0; //初始化寻找次数
//			//byErrorMark_Msg =0;
//			byMarkStep = 13; // 初始化信号检测器
//		}
//
//	case 12://该步无效准备寻找前一色
//		//粗采样更新时 i_pstStGlobalParam -> iARMRunNum==1
//		if (i_pstStGlobalParam->xFlag_FindPreMark == 1 && xDealRsData)//主站根据料长计算可以开始寻找前一色
//		{
//			byFindPerCount=0; //初始化寻找次数
//			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
//			byErrorMark_Msg =0;
//			byMarkStep = 13; // 初始化信号检测器
//		}
//		break;
	case 13:// 初始化信号检测器
		xFind_IDLE = 0;
		if (byFindPerCount > REPEAT_SEARCH_ROUNDS ) //已经找3圈了还没找到
		{
			//byErrorMark_Msg =65; //前色寻找失败
			byMarkStep = 18; //跳转到前色寻找失败
			break;
		}
		if(pstOutput->uiRSampleCounter != i_pstStGlobalParam -> uiRSampleCounter)//不论是后续跳转来的，还是第一次进来的，都等一圈
		{
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			vInitStateMachine(&(stDetector));
			//byErrorMark_Msg =0;
			byMarkStep = 14;// 处理信号帧
		}
		break;
	case 14:// 处理信号帧
		//2026.03.24.225105+对粗采样数据按照极性处理
		xFind_IDLE = 0;
		vProcessDualWindowFrame(&stDetector, pstInput->pabyImageData,i_pstStGlobalParam ->xFlag_SlaveUseCmm_Pro,xInclNegative10vSignal);
		i_pstStGlobalParam->byDetectedSignalCount = stDetector.stSignalList.byCount;
		//信号数量等于最大信号数量,表示信号个数太多了需要重新计算二值信号
		if(i_pstStGlobalParam->byDetectedSignalCount == (MAX_SIGNALS -1))
		{
			//byErrorMark_Msg =61; //找前色信号数量太多
			byMarkStep = 13; //重新初始化重新找标
		}
		else
		{
			//byErrorMark_Msg =0;
			 byMarkStep = 15;//进行模版匹配
		}
		break;
	case 15://进行模版匹配前一色
		xFind_IDLE = 0;
		static LightDbscanT stDbscanPre={0};
		vDetectMarksWithLightNewMatching(&stDbscanPre,&stDetector,  &stPreTemplate, &stPreResult);
		byFindPerCount = byFindPerCount +1;
		 if ( stPreResult.cFound == 1)
		 {
			 //byErrorMark_Msg =0;
			 byMarkStep = 16; //输出结果
		 }
		 else
		 {
			 //byErrorMark_Msg =63; //找本色模版匹配没有对上
			 byMarkStep = 13; //再来一圈
		 }
		//byMarkStep = 16; //统计三圈的值
		break;
	case 16://统计三圈的值
		xFind_IDLE = 0;
		stDetector.anPreLabelPosTemp[1]=stDetector.anPreLabelPosTemp[0];
		stDetector.anPreLabelPosTemp[0]=stPreResult.anLabelPos[pstInput->byPreTriangleMarkId];
		if (byFindPerCount > 1 &&
				ABS(nCircularDistance(stDetector.anPreLabelPosTemp[1],stDetector.anPreLabelPosTemp[0]))<
				stPreResult.anLabelRadius[pstInput->byPreTriangleMarkId]*2)
		{
			//byErrorMark_Msg =0;
			byMarkStep = 17; //输出结果
		}
		else
		{
			//byErrorMark_Msg =63; //找本色模版匹配没有对上
			byMarkStep = 13; ////再来一圈
		}
		break;
	case 17://输出前一色结果
		pstOutput->anPreLabelPos = stPreResult.anLabelPos[pstInput->byPreTriangleMarkId];
		pstOutput->anPreLabelRadius = stPreResult.anLabelRadius[pstInput->byPreTriangleMarkId];
		pstOutput->cPreFound = stPreResult.cFound;
		i_pstStGlobalParam->xFlag_FindPreSuccess = pstOutput->cPreFound;
		i_pstStGlobalParam->iPreLabelPos = pstOutput->anPreLabelPos;
		xFind_IDLE = 1;
		byMarkStep = 0; //本色与当前色都找到了，任务完成
		//byErrorMark_Msg =0; //找前一色未寻找到KCODE或者Taps
		break;
	case 18://需要人工干预调整
		i_pstStGlobalParam->xFlag_FindPreSuccess = 1;
		i_pstStGlobalParam->iPreLabelPos = -1;
		xFind_IDLE = 1;
#if DENSITY_SHIFT
		/* 密度法: 报挪动量 (找本色成功时算好的那个). nShiftToSparse 走邮箱字 iWidth_FindMarkCenter
		   (comm.c 放 点数-DENSITY_MAILBOX_BIAS, 恒为负, 和原来的标宽区分开); xFlag_ShiftValid 走 PDU05 bit7.
		   量为 0 (找本色没成功过 / 算不出) = 没量, 主站直接转人工. */
		i_pstStGlobalParam->xFlag_ShiftValid = (s_nOwnShiftToSparse != 0) ? 1 : 0;
#endif
		if (i_pstStGlobalParam->xPreCurManuAdjust == 1 )
		{
#if DENSITY_SHIFT
			i_pstStGlobalParam->xFlag_ShiftValid = 0; /* 主站已拿到挪动量并让重找: 清"量有效" */
#endif
			pstOutput->uiRSampleCounter =  i_pstStGlobalParam -> uiRSampleCounter; //记录一下当前使用的粗采样计数
			byFindPerCount = 0;
			//byErrorMark_Msg =0;
			byMarkStep = 13;
		}
		break;
	case 0://空闲状态
		xFind_IDLE = 1;
		break;
	default:
		xFind_IDLE = 1;
		;
	}
	i_pstStGlobalParam -> xFind_IDLE =xFind_IDLE;
	i_pstStGlobalParam->byMarkStep =byMarkStep;
    return 1;
}

/**
 * @brief 从顺视角模板生成逆视角模板（直接修改传入指针）
 *
 * @param forward_start 顺视角起点数组
 * @param forward_end 顺视角终点数组
 * @param reverse_start 输出的逆视角起点数组
 * @param reverse_end 输出的逆视角终点数组
 */
void generate_reverse_template_direct(const float *forward_start, const float *forward_end,
                                     float *reverse_start, float *reverse_end)
{
    // 获取最大坐标值（最后一个线段的终点）
    float L = forward_end[MARKTEMP_COUNT - 1];

    // 从右向左遍历（d,c,b,a）
    for (int i = 0; i < MARKTEMP_COUNT; i++) {
        int reverse_index = i;  // 逆视角索引
        int forward_index = MARKTEMP_COUNT - 1 - i;  // 顺视角索引

        // 逆视角起点 = L - 顺视角终点
        reverse_start[reverse_index] = L - forward_end[forward_index];

        // 逆视角终点 = L - 顺视角起点
        reverse_end[reverse_index] = L - forward_start[forward_index];
    }
}

/**
 * @brief 构建输入的模版
 * @param bySignalType 色标形式
 * @param byColorId 色序号
 * @param pafStartMM 参数数组起点指针
 * @param pafEndMM 参数数组终点起点指针
 */
void vGenerateTestData(unsigned char bySignalType,MatlabInputT *pstInput ,BYTE byColorId,float *pafStartMM, float *pafEndMM)
{

	if (bySignalType == 1) //目前仅支持北人标
	{
		//色序2标准顺序模版 先是Taps 之后是三角标
		const float af2UStartMM_F[MARKTEMP_COUNT] = {0.0f, 6.0f, 9.0f, 84.5f}; // 毫米单位
		const float af2UEndMM_F[MARKTEMP_COUNT] = {1.5f, 7.5f, 10.5f, 91.5f};
		//色序1标准顺序模版 先是Kcode 之后是三角标
		const float af1UStartMM_F[MARKTEMP_COUNT] = {0.0f, 4.0f, 9.0f, 34.0f}; // 毫米单位
		const float af1UEndMM_F[MARKTEMP_COUNT] = {2.0f, 7.5f, 14.5f, 41.0f};
		if (pstInput->byCurMarkType == MARK_ARRANGE_VFOR)//顺序标
		{
			if (byColorId > 0)
			{
				if (byColorId == 1) //首色
				{
					for (int i = 0; i < 3; i++)
				   {
						pafStartMM[i] = af1UStartMM_F[i];
						pafEndMM[i] = af1UEndMM_F[i];
				   }
					//pafStartMM[3] = i_pstStAxisParam-> rKcode_Mark_Interval;

				}
				else //2U
				{
					for (int i = 0; i < 4; i++)
				   {
						pafStartMM[i] = af2UStartMM_F[i];
						pafEndMM[i] = af2UEndMM_F[i];
				   }
					//其他色序
					if ( byColorId > 2)
					{   //顺序只用调整三角标位置
						pafStartMM[3] = af2UStartMM_F[3]+ (byColorId-2)*20.0;
						pafEndMM[3] = af2UEndMM_F[3]+ (byColorId-2)*20.0;
					}
				}
			}
		}
		else if(pstInput->byCurMarkType == MARK_ARRANGE_VREV)//逆序标
		{
			//先计算一下逆序的标准模版
			//色序2标准逆顺序模版 先是三角标 之后是Taps
			const float af2UStartMM_R[MARKTEMP_COUNT] = {0.0f, 81.0f,84.0f, 90.0f}; // 毫米单位
			const float af2UEndMM_R[MARKTEMP_COUNT] = {7.0f, 82.5f, 85.5f, 91.5f};
			//色序1标准逆顺序模版 先是三角标 之后是Kcode
			const float af1UStartMM_R[MARKTEMP_COUNT] = {0.0f, 26.5f, 33.5f, 37.0f}; // 毫米单位
			const float af1UEndMM_R[MARKTEMP_COUNT] = {7.0f, 32.0f, 37.5f, 41.0f};
			if (byColorId > 0)
			{
				if (byColorId == 1) //首色
				{
					for (int i = 0; i < 4; i++)
				   {
						pafStartMM[i] = af1UStartMM_R[i];
						pafEndMM[i] = af1UEndMM_R[i];
				   }
				}
				else //2U
				{
					for (int i = 0; i < MARKTEMP_COUNT; i++)
					{
						pafStartMM[i] = af2UStartMM_R[i];
						pafEndMM[i] = af2UEndMM_R[i];
					}
					//其他色序
					if ( byColorId > 2)
					{   //逆序需要调整后续所有特殊标的位置
						for (int i = 1; i < MARKTEMP_COUNT; i++)
						{ //+21.5的原因是一个三角标向前移动20mm，另外引导标向后移动1.5mm
							pafStartMM[i] = af2UStartMM_R[i]+ (byColorId-2)*21.5;
							pafEndMM[i] = af2UEndMM_R[i]+ (byColorId-2)*21.5;
						}
					}
				}
			}
		}
	}
}


void vGenerateKESAIData(unsigned char bySignalType,MatlabInputT *pstInput ,BYTE byColorId,float *pafStartMM,
			float *pafEndMM,unsigned char *pbycentages)
{
	pafStartMM[0] = 0; pafEndMM[0] = 8;
	//byColorId=byColorId;
	if (bySignalType <=0)
	{
		bySignalType=1;
	}
	switch (bySignalType)
	{
		case 1:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 126.3+(byColorId-1)*3; pafEndMM[2] = 127.3+(byColorId-1)*3;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=010; pbycentages[2]=100; pbycentages[3]=100;
			break;
		case 2:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 126.3+(byColorId-1)*3.5; pafEndMM[2] = 127.3+(byColorId-1)*3.5;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		case 4:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 126.3+(byColorId-1)*4; pafEndMM[2] = 127.3+(byColorId-1)*4;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		case 5:
		case 6:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 179.3+(byColorId-1)*20; pafEndMM[2] = 179.3+(byColorId-1)*20;
			pafStartMM[3] = 179.3+(byColorId-1)*20; pafEndMM[3] = 182.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=0; pbycentages[3]=100;
			break;
		case 7:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 179.3+(byColorId-1)*20; pafEndMM[2] = 179.3+(byColorId-1)*20;
			pafStartMM[3] = 179.3+(byColorId-1)*20; pafEndMM[3] = 182.3+(byColorId-1)*20;
			pbycentages[0]=50; pbycentages[1]=100; pbycentages[2]=0; pbycentages[3]=100;
			break;
		case 8:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 182.3+(byColorId-1)*20; pafEndMM[2] = 182.3+(byColorId-1)*20;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=50; pbycentages[1]=100; pbycentages[2]=0; pbycentages[3]=100;
			break;
		case 9:
		case 10:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 126.3+(byColorId-1)*0; pafEndMM[2] = 129.3+(byColorId-1)*0;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		default:
			pafStartMM[1] = 57.7+(byColorId-1)*5.5; pafEndMM[1] = 62.3+(byColorId-1)*5.5;
			pafStartMM[2] = 182.3+(byColorId-1)*0; pafEndMM[2] = 182.3+(byColorId-1)*0;
			pafStartMM[3] = 182.3+(byColorId-1)*20; pafEndMM[3] = 185.3+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=0; pbycentages[3]=100;
			break;
	}
	if (pstInput->byCurMarkType == MARK_ARRANGE_VFOR)//顺序
	{

	}
	else if(pstInput->byCurMarkType == MARK_ARRANGE_VREV)//逆序
	{
		float afStartTemp[MARKTEMP_COUNT] = {0}; // 毫米单位
		float afEndTemp[MARKTEMP_COUNT] = {0};
		unsigned char abycentages[MARKTEMP_COUNT]={0};
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			afStartTemp[i] = pafStartMM[i];
			afEndTemp[i] =  pafEndMM[i];
			abycentages[i] = pbycentages[i];
		}
		generate_reverse_template_direct( afStartTemp, afEndTemp,pafStartMM, pafEndMM);
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			pbycentages[MARKTEMP_COUNT-i-1]=abycentages[i];
		}

	}

}

void vGenerateOUNOData(unsigned char bySignalType,MatlabInputT *pstInput ,BYTE byColorId,float *pafStartMM,
			float *pafEndMM,unsigned char *pbycentages)
{
	pafStartMM[0] = 5; pafEndMM[0] = 10;
	//byColorId=byColorId;
	if (bySignalType <=0)
	{
		bySignalType=1;
	}
	switch (byColorId)
	{
		case 1:
			pafStartMM[1] = 61.0; pafEndMM[1] = 64.0;
			pafStartMM[2] = 176.0; pafEndMM[2] = 178.0;
			pafStartMM[3] = 210.0; pafEndMM[3] = 213.0;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		case 2:
			pafStartMM[1] = 66.0; pafEndMM[1] = 69.0;
			pafStartMM[2] = 145.0; pafEndMM[2] = 147.0;
			pafStartMM[3] = 230; pafEndMM[3] = 233.0;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		default:
			pafStartMM[1] = 61.0+(byColorId-1)*5; pafEndMM[1] = 64.0+(byColorId-1)*5;
			pafStartMM[2] = 145.5-(byColorId-2)*1.5; pafEndMM[2] = 147.0-(byColorId-2)*1.5;
			pafStartMM[3] = 210.0+(byColorId-1)*20; pafEndMM[3] = 213.0+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
	}
	if (pstInput->byCurMarkType == MARK_ARRANGE_VFOR)//顺序
	{

	}
	else if(pstInput->byCurMarkType == MARK_ARRANGE_VREV)//逆序
	{
		float afStartTemp[MARKTEMP_COUNT] = {0}; // 毫米单位
		float afEndTemp[MARKTEMP_COUNT] = {0};
		unsigned char abycentages[MARKTEMP_COUNT]={0};
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			afStartTemp[i] = pafStartMM[i];
			afEndTemp[i] =  pafEndMM[i];
			abycentages[i] = pbycentages[i];
		}
		generate_reverse_template_direct( afStartTemp, afEndTemp,pafStartMM, pafEndMM);
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			pbycentages[MARKTEMP_COUNT-i-1]=abycentages[i];
		}

	}

}

void vGenerateOUNOD1ata(unsigned char bySignalType,MatlabInputT *pstInput ,BYTE byColorId,float *pafStartMM,
			float *pafEndMM,unsigned char *pbycentages)
{
	pafStartMM[0] = 4.5; pafEndMM[0] = 9;
	//byColorId=byColorId;
	if (bySignalType <=0)
	{
		bySignalType=1;
	}
	switch (byColorId)
	{
		case 1:
			pafStartMM[1] = 56.0; pafEndMM[1] = 59.0;
			pafStartMM[2] = 167.0; pafEndMM[2] = 170.0;
			pafStartMM[3] = 167.0; pafEndMM[3] = 170.0;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		case 2:
			pafStartMM[1] = 60.0; pafEndMM[1] = 63.0;
			pafStartMM[2] = 187.0; pafEndMM[2] = 190.0;
			pafStartMM[3] = 187.0; pafEndMM[3] = 190.0;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
		default:
			pafStartMM[1] = 56.0+(byColorId-1)*4; pafEndMM[1] = 59.0+(byColorId-1)*4;
			pafStartMM[2] = 167.0+(byColorId-1)*20; pafEndMM[2] = 170.0+(byColorId-1)*20;
			pafStartMM[3] = 167.0+(byColorId-1)*20; pafEndMM[3] = 170.0+(byColorId-1)*20;
			pbycentages[0]=100; pbycentages[1]=100; pbycentages[2]=100; pbycentages[3]=100;
			break;
	}
	if (pstInput->byCurMarkType == MARK_ARRANGE_VFOR)//顺序
	{

	}
	else if(pstInput->byCurMarkType == MARK_ARRANGE_VREV)//逆序
	{
		float afStartTemp[MARKTEMP_COUNT] = {0}; // 毫米单位
		float afEndTemp[MARKTEMP_COUNT] = {0};
		unsigned char abycentages[MARKTEMP_COUNT]={0};
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			afStartTemp[i] = pafStartMM[i];
			afEndTemp[i] =  pafEndMM[i];
			abycentages[i] = pbycentages[i];
		}
		generate_reverse_template_direct( afStartTemp, afEndTemp,pafStartMM, pafEndMM);
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			pbycentages[MARKTEMP_COUNT-i-1]=abycentages[i];
		}

	}

}
/**
 * @brief 独立运行主函数
 * @param argc 参数个数
 * @param argv 参数数组
 * @return 返回码
 */
int KsAutoFindSignal(uint8_t* pbyRoundData1,				//粗采样T1_R起始地址
		uint8_t* pbyRoundData2,				//粗采样T2_R起始地址
		uint8_t* pbyRoundData3,				//粗采样T1_G起始地址
		uint8_t* pbyRoundData4,				//粗采样T2_G起始地址
		uint8_t* pbyRoundData5,				//粗采样T1_B起始地址
		uint8_t* pbyRoundData6,				//粗采样T2_B起始地址
		unsigned char i_xEn,
			StGlobalParam* i_pstStGlobalParam,
			uint8_t xDealRsData
			)
{
//	if (i_xEn)
//	{
		static MatlabInputT stInput = {0};
		static MatlabOutputT stOutput = {0};
		// 检测参数
		stInput.fGirth = i_pstStGlobalParam->rGirth_Sam;
		stInput.cMeanOffset = i_pstStGlobalParam->byMeanOffset;
		stInput.nMinWidth = nMMtoPixel(i_pstStGlobalParam->rWidth_Mark_Min, stInput.fGirth);
		stInput.nMaxWidth = nMMtoPixel(i_pstStGlobalParam->rWidth_Mark_Max, stInput.fGirth);
		stInput.nMaxGap = nMMtoPixel(i_pstStGlobalParam->rMaxGap, stInput.fGirth);

		// 当前颜色模板参数
		stInput.byCurMarkType = i_pstStGlobalParam->byMarkArrangeModal;//顺逆序
		stInput.byCurColorId = i_pstStGlobalParam->byColorIdCur;//色序
		stInput.fCurSimilarityThreshold =(float)(i_pstStGlobalParam-> bySimilarityThreshold)/100.0;//匹配阈值
		stInput.byCurSignalCount = MARKTEMP_COUNT;//模版色标个数
		stInput.nDataLength = MAX_ROUND_POINT;
		uint8_t abyRonndList[2] = {0};
		abyRonndList[0] = GET_CUR_CHANNEL_RGB(i_pstStGlobalParam->bySignalSelect,1);//T1当前通道选择
		abyRonndList[1] = GET_CUR_CHANNEL_RGB(i_pstStGlobalParam->bySignalSelect,2);//T2当前通道选择
		if (stInput.byCurMarkType == MARK_ARRANGE_VFOR)//顺序
		{
			// 图像数据
			switch (abyRonndList[0])
			{
			case 0:
				stInput.pabyImageData =pbyRoundData1;
				break;
			case 1:
				stInput.pabyImageData =pbyRoundData3;
				break;
			case 2:
				stInput.pabyImageData =pbyRoundData5;
				break;
			default:
				break;
			}
			stInput.fBaseLine = i_pstStGlobalParam-> fBaseLine_T1_OffsetCtl;
			stInput.byCurSpecialMarkId = 0;//
			stInput.byCurTriangleMarkId = 3;// 当前颜色三角形标记ID = 0;
		}
		else if(stInput.byCurMarkType == MARK_ARRANGE_VREV)//逆序
		{
			switch (abyRonndList[1])
			{
			case 0:
				stInput.pabyImageData =pbyRoundData2;
				break;
			case 1:
				stInput.pabyImageData =pbyRoundData4;
				break;
			case 2:
				stInput.pabyImageData =pbyRoundData6;
				break;
			default:
				break;
			}
			stInput.fBaseLine = i_pstStGlobalParam-> fBaseLine_T2_OffsetCtl;
			stInput.byCurSpecialMarkId =1;//
			stInput.byCurTriangleMarkId =0;// 当前颜色三角形标记ID = 0;
		}
		//特殊标使能，为-1时只进行模版匹配，为大于-1时会按照间隙寻找特殊标，目前效果不是很好，所以主站就默认关掉
		if (!i_pstStGlobalParam->xSpecialMarkEn)
		{
			stInput.byCurSpecialMarkId = -1;//
		}

		short aiCurModeMidPoint[MARKTEMP_COUNT] = {0};// 当前前一颜色位置中心位置点数数组
		unsigned char abyCurModeRadius[MARKTEMP_COUNT] = {0};// 当前前一颜色半径数组
		short aiPreModeMidPoint[MARKTEMP_COUNT] = {0};// 前一颜色位置中心位置点数数组
		unsigned char abyPreModeRadius[MARKTEMP_COUNT] = {0};// 前一颜色半径数组
		unsigned char abyCurPercentages[MARKTEMP_COUNT] = {100, 100, 100, 100};
		//vGenerateKESAIData(i_pstStGlobalParam->bySignalType,&stInput,stInput.byCurColorId,afCurStartMM, afCurEndMM,abyCurPercentages);
		//vGenerateOUNOData(i_pstStGlobalParam->bySignalType,&stInput,stInput.byCurColorId,afCurStartMM, afCurEndMM,abyCurPercentages);
		for (int i = 0; i < MARKTEMP_COUNT; i++)
		{
			aiCurModeMidPoint[i]=i_pstStGlobalParam->aiCurModeMidPoint[i];
			abyCurModeRadius[i]	=i_pstStGlobalParam->abyCurModeRadius[i];
			aiPreModeMidPoint[i] = i_pstStGlobalParam->aiPreModeMidPoint[i];
			abyPreModeRadius[i] = i_pstStGlobalParam->abyPreModeRadius[i];
		}
		stInput.paiCurModeMidPoint = aiCurModeMidPoint;
		stInput.pabyCurModeRadius = abyCurModeRadius;
		stInput.pabyCurPercentages = abyCurPercentages;
		//stInput.pachCurMarkIds = achCurMarkIds;


		// 前一个颜色模板参数
		stInput.byPreMarkType =   i_pstStGlobalParam->byMarkArrangeModal;//i_pstStGlobalParam->byMarkArrangeModal;
		stInput.byPreColorId =  i_pstStGlobalParam->byColorIdCur -1 ;
		stInput.byPreTriangleMarkId = 3;
		stInput.byPreSpecialMarkId = 0;
		stInput.fPreSimilarityThreshold =(float)( i_pstStGlobalParam-> bySimilarityThreshold)/100;
		stInput.byPreSignalCount = MARKTEMP_COUNT;
		if (stInput.byPreMarkType == MARK_ARRANGE_VFOR)//顺序
		{
		stInput.byPreSpecialMarkId = 0;//
		stInput.byPreTriangleMarkId = 3;// 当前颜色三角形标记ID = 0;
		}
		else if(stInput.byCurMarkType == MARK_ARRANGE_VREV)//逆序
		{
			stInput.byPreSpecialMarkId =1;//
			stInput.byPreTriangleMarkId =0;// 当前颜色三角形标记ID = 0;
		}
		unsigned char abyPrePercentages[MARKTEMP_COUNT] = {100, 100, 100, 100};
		//vGenerateKESAIData(i_pstStGlobalParam->bySignalType,&stInput,stInput.byPreColorId ,afPreStartMM, afPreEndMM,abyPrePercentages);
//		vGenerateOUNOData(i_pstStGlobalParam->bySignalType,&stInput,stInput.byPreColorId ,afPreStartMM, afPreEndMM,abyPrePercentages);

		stInput.paiPreModeMidPoint = aiPreModeMidPoint;
		stInput.pabyPreModeRadius = abyPreModeRadius;
		stInput.pabyPrePercentages = abyPrePercentages;
		//stInput.pachPreMarkIds = achPreMarkIds;
		// 执行检测

		nMainMatlabInterfaceFixed_New(&stInput, &stOutput,i_pstStGlobalParam, xDealRsData);

//	}
//	else
//	{
//		i_pstStGlobalParam->byDetectedSignalCount = 0;
//		i_pstStGlobalParam->iError_Msg =0;
//		i_pstStGlobalParam->xFlag_FindFirstSuccess = 0;
//		i_pstStGlobalParam->iCurLabelPos = -1;
//		i_pstStGlobalParam->xFlag_FindPreSuccess = 0;
//		i_pstStGlobalParam->iPreLabelPos = -1;
//	}
	return 0;
}


