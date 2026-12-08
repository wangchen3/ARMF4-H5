
#include "KS_RsMorphFilter.h"

/**
 * @brief 静态工作缓冲区

 */
static uint8_t  s_arBuf_Tmp[KS_RS_MORPH_MAX_POINTS];    /**< 临时复用缓冲 */
static uint8_t  s_arBuf_Opened[KS_RS_MORPH_MAX_POINTS]; /**< 开运算结果：信号下包络线 */
static uint8_t  s_arBuf_Closed[KS_RS_MORPH_MAX_POINTS];/**< 闭运算结果：信号上包络线 */
/* 单调队列索引缓存，用于滑动窗口加速。
 * 2026.11.19越界修复：队列用逻辑下标(单调递增,总压栈数=点数+窗口-1,满点800+大窗时
 * 逻辑尾会越过数组尾,恒定/平台输入下尾弹出为零时实测写到s_awDeque[800]以后,静默
 * 破坏.bss后续内存)——访问一律按容量取模复用物理槽位。安全性依据单调队列硬不变式:
 * 活跃元素数≤窗口长(元素入栈满窗口步必被队头弹出),而CheckWindowValid保证窗口≤点数
 * ≤数组容量,故取模后队头/队尾永不越过活跃区,无覆盖 |Yang.zj代+单调队列越界修复 2026.11.19 */
static uint16_t s_awDeque[KS_RS_MORPH_MAX_POINTS];

/**
 * @brief  获取镜像边界索引，处理信号边缘延拓
 * @param  i_wPointNum   信号总点数
 * @param  i_iIndex      当前计算索引（可能越界）
 * @return 合法镜像索引
 * @note   索引<0返回0，索引>=长度返回最后一个点，防止数组越界
 */
static uint16_t s_KsRsMorph_GetMirrorIndex(uint16_t i_wPointNum, int32_t i_iIndex)
{
    if(i_wPointNum == 0u) return 0u;
    if(i_iIndex < 0) return 0u;
    if(i_iIndex >= (int32_t)i_wPointNum) return (uint16_t)(i_wPointNum - 1u);
    return (uint16_t)i_iIndex;
}

/**
 * @brief  检查滤波窗口参数是否合法
 * @param  i_wPointNum   信号点数
 * @param  i_wWindowLen  滤波窗口长度
 * @return 1=有效 0=无效
 * @note   窗口必须为奇数，且长度不能大于信号长度
 */
uint8_t KS_RsMorphFilter_CheckWindowValid(uint16_t i_wPointNum, uint16_t i_wWindowLen)
{
    if(i_wPointNum == 0u || i_wPointNum > KS_RS_MORPH_MAX_POINTS) return 0u;
    if(i_wWindowLen < KS_RS_MORPH_MIN_WINDOW) return 0u;
    if((i_wWindowLen & 0x0001u) == 0u) return 0u;
    if(i_wWindowLen > i_wPointNum) return 0u;
    return 1u;
}

/**
 * @brief  8位信号滑动最小值（形态学腐蚀）
 * @param  i_arSrc       原始信号数组
 * @param  i_wPointNum   信号长度
 * @param  i_wWindowLen  滑动窗口长度
 * @param  o_arDst       输出最小值序列
 * @note   使用单调队列实现
 */
static void s_KsRsMorph_SlidingMin_U8(const uint8_t i_arSrc[], uint16_t i_wPointNum, uint16_t i_wWindowLen, uint8_t o_arDst[])
{
    uint16_t wHalfWin = (uint16_t)(i_wWindowLen >> 1);
    uint16_t wDequeHead = 0u, wDequeTail = 0u;
    uint16_t wExtNum = (uint16_t)(i_wPointNum + i_wWindowLen - 1u);

    for(uint16_t wExtIndex = 0u; wExtIndex < wExtNum; wExtIndex++) {
        int32_t iRealIndex = (int32_t)wExtIndex - (int32_t)wHalfWin;
        uint16_t wSrcIndex = s_KsRsMorph_GetMirrorIndex(i_wPointNum, iRealIndex);

        // 维护递增队列，移除尾部大于当前值的元素
        while(wDequeHead < wDequeTail) {
            uint16_t wTailIndex = s_awDeque[(wDequeTail - 1u) % KS_RS_MORPH_MAX_POINTS];
            uint16_t wTailSrc = s_KsRsMorph_GetMirrorIndex(i_wPointNum, (int32_t)wTailIndex - (int32_t)wHalfWin);
            if(i_arSrc[wTailSrc] <= i_arSrc[wSrcIndex]) break;
            wDequeTail--;
        }
        s_awDeque[wDequeTail % KS_RS_MORPH_MAX_POINTS] = wExtIndex;
        wDequeTail++;

        // 移除超出窗口范围的队首元素
        while(wDequeHead < wDequeTail && (wExtIndex - s_awDeque[wDequeHead % KS_RS_MORPH_MAX_POINTS]) >= i_wWindowLen) {
            wDequeHead++;
        }

        // 窗口形成后输出结果
        if(wExtIndex >= i_wWindowLen - 1u) {
            uint16_t wOutIndex = wExtIndex - (i_wWindowLen - 1u);
            uint16_t wMinSrc = s_KsRsMorph_GetMirrorIndex(i_wPointNum, (int32_t)s_awDeque[wDequeHead % KS_RS_MORPH_MAX_POINTS] - (int32_t)wHalfWin);
            o_arDst[wOutIndex] = i_arSrc[wMinSrc];
        }
    }
}

/**
 * @brief  8位信号滑动最大值（形态学膨胀）
 * @param  i_arSrc       原始信号数组
 * @param  i_wPointNum   信号长度
 * @param  i_wWindowLen  滑动窗口长度
 * @param  o_arDst       输出最大值序列
 * @note   与滑动最小值逻辑对称，用于膨胀操作
 */
static void s_KsRsMorph_SlidingMax_U8(const uint8_t i_arSrc[], uint16_t i_wPointNum, uint16_t i_wWindowLen, uint8_t o_arDst[])
{
    uint16_t wHalfWin = (uint16_t)(i_wWindowLen >> 1);
    uint16_t wDequeHead = 0u, wDequeTail = 0u;
    uint16_t wExtNum = (uint16_t)(i_wPointNum + i_wWindowLen - 1u);

    for(uint16_t wExtIndex = 0u; wExtIndex < wExtNum; wExtIndex++) {
        int32_t iRealIndex = (int32_t)wExtIndex - (int32_t)wHalfWin;
        uint16_t wSrcIndex = s_KsRsMorph_GetMirrorIndex(i_wPointNum, iRealIndex);

        // 维护递减队列，移除尾部小于当前值的元素
        while(wDequeHead < wDequeTail) {
            uint16_t wTailIndex = s_awDeque[(wDequeTail - 1u) % KS_RS_MORPH_MAX_POINTS];
            uint16_t wTailSrc = s_KsRsMorph_GetMirrorIndex(i_wPointNum, (int32_t)wTailIndex - (int32_t)wHalfWin);
            if(i_arSrc[wTailSrc] >= i_arSrc[wSrcIndex]) break;
            wDequeTail--;
        }
        s_awDeque[wDequeTail % KS_RS_MORPH_MAX_POINTS] = wExtIndex;
        wDequeTail++;

        // 移除超出窗口范围的队首元素
        while(wDequeHead < wDequeTail && (wExtIndex - s_awDeque[wDequeHead % KS_RS_MORPH_MAX_POINTS]) >= i_wWindowLen) {
            wDequeHead++;
        }

        // 窗口形成后输出结果
        if(wExtIndex >= i_wWindowLen - 1u) {
            uint16_t wOutIndex = wExtIndex - (i_wWindowLen - 1u);
            uint16_t wMaxSrc = s_KsRsMorph_GetMirrorIndex(i_wPointNum, (int32_t)s_awDeque[wDequeHead % KS_RS_MORPH_MAX_POINTS] - (int32_t)wHalfWin);
            o_arDst[wOutIndex] = i_arSrc[wMaxSrc];
        }
    }
}

/* ===================== 淹没根部色标还原(根部补全) 2026.12.07 =====================
 * 问题: 色标压在比色标宽的基线鼓包上时(如前一色没刮干净), 开运算得到的根部曲线会上到
 *       鼓包顶, 减除后鼓包被当成基线一起去掉, 色标只剩高出鼓包顶的那一段(根部被掩埋)。
 * 做法(整圈统计, 与上位机 BaselineTuning 工具同一套规则):
 *   根部曲线 = 开运算结果(正极性)/闭运算结果(反极性);
 *   减除值 S = 原信号-根部曲线(正极性)/上包络-原信号(反极性, 取幅值);
 *   色标点  = S >= 阈值(阈值 = max(5, 5*整圈平均S), 不分连续段长, 用于噪声校正量);
 *   色标段  = S >= 阈值 且 长度>=3 的连续段(只有这些段会被补偿);
 *   基线值  = 根部曲线整圈平均 + 噪声校正量(非色标点上S的平均);
 *   补回量  = max(0, 根部曲线(段内峰顶处) - 基线值);
 *   还原    = 按比例拉高: y = S*(S峰+补回量)/S峰 (脚下平滑, 边沿同比变陡);
 *   安全性  : 不需要补的段(段太短/补回量为0)与非色标点的输出和原实现逐位一致;
 *             本函数只用于屏显波形, 不参与误差计算。
 * ================================================================================ */

/**
 * @brief  淹没根部色标还原: 一个色标段内一点的"还原后减除值"
 * @param  i_wS        该点原减除值
 * @param  i_wPeakVal  段内峰顶减除值
 * @param  i_iLift     补回量(>0)
 * @return 还原后的减除值
 * @note   按比例拉高: y = S*(S峰+补回量)/S峰, 脚下平滑, 边沿同比变陡
 *         (整数除法截断, 仅屏显, 边沿点最多差1个计数) |根部补全(按比例拉高) 2026.12.07
 */
static uint16_t s_KsRsMorph_RestoreVal(uint16_t i_wS, uint16_t i_wPeakVal, int32_t i_iLift)
{
    return (uint16_t)(((uint32_t)i_wS * (uint32_t)(i_wPeakVal + (uint16_t)i_iLift)) / i_wPeakVal);
}

/**
 * @brief  淹没根部色标还原: 求一个极性的基线值
 * @param  i_arHigh     减除值的"高侧"数组: 正极性=原信号, 反极性=闭运算上包络
 * @param  i_arLow      减除值的"低侧"数组: 正极性=开运算下包络, 反极性=原信号
 * @param  i_wPointNum  信号长度
 * @param  i_wThresh    色标判定阈值(S>=阈值算色标点, 不分连续段长)
 * @param  i_dwSumS     整圈减除值之和(主函数已累计)
 * @param  i_iRootMean  根部曲线整圈平均: 正极性=开运算平均, 反极性=闭运算平均
 * @return 基线值 = 根部曲线整圈平均 + 噪声校正量(非色标点上减除值的平均)
 */
static int32_t s_KsRsMorph_CalcBaseLevel(const uint8_t i_arHigh[], const uint8_t i_arLow[], uint16_t i_wPointNum,
                                         uint16_t i_wThresh, uint32_t i_dwSumS, int32_t i_iRootMean)
{
    uint32_t dwSumMark = 0u;
    uint16_t wMarkCnt = 0u;

    for(uint16_t i = 0u; i < i_wPointNum; i++)
    {
        uint16_t wS = (uint16_t)((uint16_t)i_arHigh[i] - (uint16_t)i_arLow[i]);

        if(wS >= i_wThresh)
        {
            dwSumMark += wS;
            wMarkCnt++;
        }
    }

    if(wMarkCnt >= i_wPointNum)
    {
        return i_iRootMean;    /* 整圈都是色标点: 无非色标点, 噪声校正量取0 */
    }

    return i_iRootMean + (int32_t)((i_dwSumS - dwSumMark) / ((uint32_t)i_wPointNum - wMarkCnt));
}

/**
 * @brief  淹没根部色标还原: 补偿一个色标段(把还原后的减除值写进暂存数组)
 * @param  i_arHigh/i_arLow  同 s_KsRsMorph_CalcBaseLevel
 * @param  i_wStart/i_wEnd   段起止下标(含)
 * @param  i_wPeakPos/i_wPeakVal  段内峰顶(首个最大)位置与减除值
 * @param  i_iRef     本极性基线值(见 s_KsRsMorph_CalcBaseLevel)
 * @param  i_xInverted 0=正极性(根部曲线=低侧, 色标朝上); 1=反极性(根部曲线=高侧, 色标朝下)
 * @param  o_arRestored [out] 还原后的减除值
 * @note   段长<3 或 补回量<=0 的段原样保留(暂存里已是原值)
 */
static void s_KsRsMorph_RestoreOneRun(const uint8_t i_arHigh[], const uint8_t i_arLow[],
                                      uint16_t i_wStart, uint16_t i_wEnd,
                                      uint16_t i_wPeakPos, uint16_t i_wPeakVal,
                                      int32_t i_iRef, uint8_t i_xInverted, uint16_t o_arRestored[])
{
    int32_t iLift = 0;

    if((uint16_t)(i_wEnd - i_wStart + 1u) < 3u) return;    /* 太短的段不当作色标 */
    if(i_wPeakVal == 0u) return;

    if(i_xInverted != 0u)
    {
        /* 反极性: 色标朝下, 根部曲线(高侧=上包络)在峰顶处低于基线值多少就补多少 */
        iLift = i_iRef - (int32_t)i_arHigh[i_wPeakPos];
    }
    else
    {
        /* 正极性: 色标朝上, 根部曲线(低侧=下包络)在峰顶处高出基线值多少就补多少 */
        iLift = (int32_t)i_arLow[i_wPeakPos] - i_iRef;
    }

    if(iLift <= 0) return;    /* 根部曲线不高(低)于基线值 -> 不需要补, 这一段原样保留 */

    for(uint16_t j = i_wStart; j <= i_wEnd; j++)
    {
        uint16_t wS = (uint16_t)((uint16_t)i_arHigh[j] - (uint16_t)i_arLow[j]);

        o_arRestored[j] = s_KsRsMorph_RestoreVal(wS, i_wPeakVal, iLift);
    }
}

/**
 * @brief  淹没根部色标还原: 整圈计算一个极性"还原后的减除值"
 * @param  i_arHigh/i_arLow/i_iRef  同上
 * @param  i_xInverted 0=正极性 1=反极性
 * @param  o_arRestored [out] 每点还原后的减除值(段外=原值)
 * @note   色标段状态机: S>=阈值进入段, S<阈值段结束; 段延伸到圈尾时循环结束后补一次
 */
static void s_KsRsMorph_RestoreMarks(const uint8_t i_arHigh[], const uint8_t i_arLow[],
                                     uint16_t i_wPointNum, uint16_t i_wThresh,
                                     int32_t i_iRef, uint8_t i_xInverted, uint16_t o_arRestored[])
{
    uint8_t  xInRun = 0u;
    uint16_t wRunStart = 0u;
    uint16_t wPeakPos = 0u;
    uint16_t wPeakVal = 0u;

    for(uint16_t i = 0u; i < i_wPointNum; i++)
    {
        uint16_t wS = (uint16_t)((uint16_t)i_arHigh[i] - (uint16_t)i_arLow[i]);

        if(wS >= i_wThresh)
        {
            if(xInRun == 0u)
            {
                xInRun = 1u;
                wRunStart = i;
                wPeakPos = i;
                wPeakVal = wS;
            }
            else if(wS > wPeakVal)
            {
                wPeakPos = i;
                wPeakVal = wS;
            }
        }
        else
        {
            if(xInRun != 0u)
            {
                /* 段在 i-1 处结束 */
                s_KsRsMorph_RestoreOneRun(i_arHigh, i_arLow, wRunStart, (uint16_t)(i - 1u),
                                          wPeakPos, wPeakVal, i_iRef, i_xInverted, o_arRestored);
                xInRun = 0u;
            }
        }

        o_arRestored[i] = wS;    /* 默认原值; 被补偿的段随后由 RestoreOneRun 改写 */
    }

    if(xInRun != 0u)
    {
        /* 段延伸到圈尾 */
        s_KsRsMorph_RestoreOneRun(i_arHigh, i_arLow, wRunStart, (uint16_t)(i_wPointNum - 1u),
                                  wPeakPos, wPeakVal, i_iRef, i_xInverted, o_arRestored);
    }
}

/**
 * @brief  淹没根部色标还原: 正极性段补偿后回写输出缓冲(显示量程, 含基线平移与限幅)
 * @param  i_arSignal  原信号(未被修改)
 * @param  i_arOpened  开运算下包络(正极性根部曲线)
 * @param  i_wStart/i_wEnd/i_wPeakPos/i_wPeakVal/i_iRef  同上
 * @param  i_byExtractMode 提取模式(与主函数一致, 仅正极性/双极性会走到这里)
 * @param  i_byBaseAvg 显示基线平移量(原实现的上下包络平均)
 * @param  i_arSNegRestored 反极性还原后的减除值(仅双极性模式使用)
 * @param  o_arOut     [out] 输出缓冲, 段内各点被改写
 */
static void s_KsRsMorph_FixupPosRun(const uint8_t i_arSignal[], const uint8_t i_arOpened[],
                                    uint16_t i_wStart, uint16_t i_wEnd,
                                    uint16_t i_wPeakPos, uint16_t i_wPeakVal, int32_t i_iRef,
                                    uint8_t i_byExtractMode, uint8_t i_byBaseAvg,
                                    const uint16_t i_arSNegRestored[], uint8_t o_arOut[])
{
    int32_t iLift = 0;

    if((uint16_t)(i_wEnd - i_wStart + 1u) < 3u) return;    /* 太短的段不当作色标 */
    if(i_wPeakVal == 0u) return;

    iLift = (int32_t)i_arOpened[i_wPeakPos] - i_iRef;    /* 补回量: 根部曲线在峰顶处高出基线值多少 */
    if(iLift <= 0) return;                                /* 不需要补 -> 这一段原样保留 */

    for(uint16_t j = i_wStart; j <= i_wEnd; j++)
    {
        uint16_t wS = (uint16_t)((uint16_t)i_arSignal[j] - (uint16_t)i_arOpened[j]);
        uint16_t wR = s_KsRsMorph_RestoreVal(wS, i_wPeakVal, iLift);
        int16_t iPureVal = 0;
        int16_t iDisplayVal = 0;

        if(i_byExtractMode == KS_MORPH_MODE_POSITIVE)
        {
            iPureVal = (int16_t)wR;
        }
        else    /* 双极性(含默认): 正极性减除值 - 反极性减除值 */
        {
            iPureVal = (int16_t)((int32_t)wR - (int32_t)i_arSNegRestored[j]);
        }

        // 基线校正 + 限幅输出
        iDisplayVal = (int16_t)(iPureVal + (int16_t)i_byBaseAvg);

        if(iDisplayVal < 0) iDisplayVal = 0;
        else if(iDisplayVal > 255) iDisplayVal = 255;

        o_arOut[j] = (uint8_t)iDisplayVal;
    }
}

/**
 * @brief  8位信号形态学滤波
 * @param  io_abySignal  输入/输出信号数组（原地修改）
 * @param  i_wPointNum   信号长度
 * @param  i_wWindowLen  结构元素窗口长度
 * @param  i_byExtractMode  波形提取模式，1：保留双极性，2：正极性，3：反极性
 * @return 1=滤波成功 0=参数错误
 * @note   算法：开运算(下包络)+闭运算(上包络)→计算基线→信号提纯输出
 *         2026.12.07 末尾增加淹没根部色标还原: 按整圈统计的基线值把被基线鼓包
 *         掩埋的色标根部高度补回(仅屏显波形), 非色标点输出与原实现逐位一致
 */
uint8_t KS_RsMorphFilter_U8(uint8_t io_abySignal[], uint16_t i_wPointNum, uint16_t i_wWindowLen, uint8_t i_byExtractMode)
{
    uint32_t dwBaseSum = 0u;
    uint32_t dwSumOpened = 0u;    /* Σ开运算(正极性根部曲线) 2026.12.07 */
    uint32_t dwSumClosed = 0u;    /* Σ闭运算(反极性根部曲线) 2026.12.07 */
    uint32_t dwSumSPos = 0u;      /* Σ(原信号-开运算): 正极性减除值之和 2026.12.07 */
    uint32_t dwSumSNeg = 0u;      /* Σ(闭运算-原信号): 反极性减除值之和(取幅值) 2026.12.07 */
    uint32_t dwMeanS = 0u;
    uint8_t  byBaseAvg = 128u;
    uint8_t  xUsePos = 1u;         /* 本模式处理正极性色标段(双极性/仅正极性) */
    uint8_t  xUseNeg = 1u;         /* 本模式处理反极性色标段(双极性/仅反极性) */
    uint16_t wThPos = 5u;          /* 正极性色标判定阈值(8位量程下限5) */
    uint16_t wThNeg = 5u;          /* 反极性色标判定阈值 */
    int32_t  iRefPos = 0;          /* 正极性基线值 = 开运算平均 + 噪声校正量 */
    int32_t  iRefNeg = 0;          /* 反极性基线值 = 闭运算平均 + 噪声校正量 */
    uint8_t  xPosInRun = 0u;       /* 正极性段状态机(输出循环里同步跑) */
    uint16_t wPosRunStart = 0u;
    uint16_t wPosPeakPos = 0u;
    uint16_t wPosPeakVal = 0u;

    if(io_abySignal == 0) return 0u;
    if(!KS_RsMorphFilter_CheckWindowValid(i_wPointNum, i_wWindowLen)) return 0u;

    // 开运算 = 腐蚀 + 膨胀 → 下包络线
    s_KsRsMorph_SlidingMin_U8(io_abySignal, i_wPointNum, i_wWindowLen, s_arBuf_Tmp);
    s_KsRsMorph_SlidingMax_U8(s_arBuf_Tmp, i_wPointNum, i_wWindowLen, s_arBuf_Opened);

    // 闭运算 = 膨胀 + 腐蚀 → 上包络线
    s_KsRsMorph_SlidingMax_U8(io_abySignal, i_wPointNum, i_wWindowLen, s_arBuf_Tmp);
    s_KsRsMorph_SlidingMin_U8(s_arBuf_Tmp, i_wPointNum, i_wWindowLen, s_arBuf_Closed);

    // 整圈统计: 原有的平均基线 + 2026.12.07 根部色标还原用的平均值/减除值之和
    for(uint16_t i = 0u; i < i_wPointNum; i++)
    {
        uint16_t wSig = io_abySignal[i];
        uint16_t wOpened = s_arBuf_Opened[i];
        uint16_t wClosed = s_arBuf_Closed[i];

        dwBaseSum += (wOpened + wClosed) >> 1;
        dwSumOpened += wOpened;
        dwSumClosed += wClosed;
        dwSumSPos += wSig - wOpened;
        dwSumSNeg += wClosed - wSig;
    }
    byBaseAvg = (uint8_t)(dwBaseSum / i_wPointNum);

    /* 2026.12.07 淹没根部色标还原: 按模式选择要处理的极性(与下方提纯分支一致) */
    if(i_byExtractMode == KS_MORPH_MODE_POSITIVE) xUseNeg = 0u;
    if(i_byExtractMode == KS_MORPH_MODE_NEGATIVE) xUsePos = 0u;

    dwMeanS = dwSumSPos / i_wPointNum;
    if((5u * dwMeanS) > 5u) wThPos = (uint16_t)(5u * dwMeanS);
    dwMeanS = dwSumSNeg / i_wPointNum;
    if((5u * dwMeanS) > 5u) wThNeg = (uint16_t)(5u * dwMeanS);

    if(xUsePos != 0u)
    {
        iRefPos = s_KsRsMorph_CalcBaseLevel(io_abySignal, s_arBuf_Opened, i_wPointNum, wThPos, dwSumSPos,
                                            (int32_t)(dwSumOpened / i_wPointNum));
    }
    if(xUseNeg != 0u)
    {
        iRefNeg = s_KsRsMorph_CalcBaseLevel(s_arBuf_Closed, io_abySignal, i_wPointNum, wThNeg, dwSumSNeg,
                                            (int32_t)(dwSumClosed / i_wPointNum));
        /* 反极性整圈先算好还原后的减除值; 暂存进单调队列缓冲(它只在滑窗阶段使用, 此处已空闲) */
        s_KsRsMorph_RestoreMarks(s_arBuf_Closed, io_abySignal, i_wPointNum, wThNeg, iRefNeg, 1u, s_awDeque);
    }

    // 根据模式进行极性提纯 + 正极性色标段补偿 + 基线校正限幅, 输出先写临时缓冲
    for(uint16_t i = 0u; i < i_wPointNum; i++)
    {
        uint16_t wSPos = (uint16_t)((uint16_t)io_abySignal[i] - (uint16_t)s_arBuf_Opened[i]);    /* 正极性减除值(>=0) */
        uint16_t wSNegR = 0u;     /* 反极性还原后的减除值 */
        int16_t iPureVal = 0;
        int16_t iDisplayVal = 0;

        if(xUseNeg != 0u)
        {
            wSNegR = s_awDeque[i];
        }

        /* 正极性色标段状态机(与 CalcBaseLevel 的色标点口径一致), 段结束时把补偿写回本段 */
        if(xUsePos != 0u)
        {
            if(wSPos >= wThPos)
            {
                if(xPosInRun == 0u)
                {
                    xPosInRun = 1u;
                    wPosRunStart = i;
                    wPosPeakPos = i;
                    wPosPeakVal = wSPos;
                }
                else if(wSPos > wPosPeakVal)
                {
                    wPosPeakPos = i;
                    wPosPeakVal = wSPos;
                }
            }
            else
            {
                if(xPosInRun != 0u)
                {
                    /* 段在 i-1 处结束 */
                    s_KsRsMorph_FixupPosRun(io_abySignal, s_arBuf_Opened, wPosRunStart, (uint16_t)(i - 1u),
                                            wPosPeakPos, wPosPeakVal, iRefPos, i_byExtractMode, byBaseAvg,
                                            s_awDeque, s_arBuf_Tmp);
                    xPosInRun = 0u;
                }
            }
        }

        switch(i_byExtractMode)
        {
            case KS_MORPH_MODE_DUAL: // 1: 双极性
                iPureVal = (int16_t)((int32_t)wSPos - (int32_t)wSNegR);
                break;

            case KS_MORPH_MODE_POSITIVE: // 2: 仅正极性 (白顶帽)
                iPureVal = (int16_t)wSPos;
                break;

            case KS_MORPH_MODE_NEGATIVE: // 3: 仅反极性 (黑底帽)
                iPureVal = (int16_t)0 - (int16_t)wSNegR;
                break;

            default: // 默认双极性
                iPureVal = (int16_t)((int32_t)wSPos - (int32_t)wSNegR);
                break;
        }

        // 基线校正 + 限幅输出
        iDisplayVal = iPureVal + (int16_t)byBaseAvg;

        if(iDisplayVal < 0) iDisplayVal = 0;
        else if(iDisplayVal > 255) iDisplayVal = 255;

        s_arBuf_Tmp[i] = (uint8_t)iDisplayVal;
    }

    if(xPosInRun != 0u)
    {
        /* 段延伸到圈尾 */
        s_KsRsMorph_FixupPosRun(io_abySignal, s_arBuf_Opened, wPosRunStart, (uint16_t)(i_wPointNum - 1u),
                                wPosPeakPos, wPosPeakVal, iRefPos, i_byExtractMode, byBaseAvg,
                                s_awDeque, s_arBuf_Tmp);
    }

    // 输出拷回原缓冲(信号此前未被修改, 全部统计与补偿都基于原始数据)
    for(uint16_t i = 0u; i < i_wPointNum; i++)
    {
        io_abySignal[i] = s_arBuf_Tmp[i];
    }

    return 1u;
}

//计算形态学滑窗大小2026.4.10.160826
uint16_t KsCalcMorphWindowLen(float i_fMarkWidthMm, float i_fGirthMm)
{
	float fSpotWidthMm = 1.5f;
	float fWindowTheory = 0.0f;
	uint16_t wLen = 11u;

	if(i_fGirthMm <= 0.0f)
	{
		return 11u;
	}

	if(i_fMarkWidthMm < 0.0f)
	{
		i_fMarkWidthMm = 0.0f;
	}

	fWindowTheory = (i_fMarkWidthMm + fSpotWidthMm) * 800.0f / i_fGirthMm;
	wLen = (uint16_t)(fWindowTheory + 0.5f); // 四舍五入

	if(wLen < 3u)
	{
		wLen = 3u;
	}

	if((wLen & 0x0001u) == 0u)
	{
		wLen += 1u;
	}

	if(wLen >= PUMPPOINT)
	{
		wLen = (PUMPPOINT - 1u); // 800是偶数，最大合法奇数取799
	}

	return wLen;
}
