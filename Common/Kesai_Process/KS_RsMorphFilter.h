/*
 * KS_RsMorphFilter.h
 */
#include "base.h"
#include "stdint.h"

#ifndef KS_RS_MORPHFILTER_H_
#define KS_RS_MORPHFILTER_H_

#define KS_MORPH_MODE_DUAL       1u  /* 模式1：双极性提取 (正负共存) */
#define KS_MORPH_MODE_POSITIVE   2u  /* 模式2：仅正极性 (白顶帽, 滤除反极性色标) */
#define KS_MORPH_MODE_NEGATIVE   3u  /* 模式3：仅反极性 (黑底帽, 滤除正极性色标) */

/* 2026.12.07 淹没根部色标还原(根部补全, 仅屏显波形): 色标压在比色标宽的基线鼓包上时,
 * 开运算根部曲线会爬上鼓包顶, 减除后鼓包被当成基线一起去掉, 色标只剩高出鼓包顶的部分。
 * KS_RsMorphFilter_U8 末尾按整圈统计的基线值把这部分高度补回, 只改色标段内的点,
 * 其它点输出与原实现逐位一致。补偿方式: 按比例拉高 y = S*(S峰+补回量)/S峰
 * |2026.12.8修复: 本注释块原漏闭合记号——下方PUMPPOINT与KS_RS_MORPH_MAX_POINTS
 * 两个定义被吞进注释, F4首次编译即报未声明(吞到第23行行尾注释的星斜杠才闭合); 补上。 */

#ifndef PUMPPOINT
#define PUMPPOINT 800u
#endif

#define KS_RS_MORPH_MAX_POINTS   PUMPPOINT       /* 默认按界面显示800点设计 */
#define KS_RS_MORPH_MIN_WINDOW   3u         /* 最小窗口长度，必须为奇数 */

/*
 * @brief 检查滑窗参数是否合法
 * @return 1=合法 0=非法
 */
uint8_t KS_RsMorphFilter_CheckWindowValid(uint16_t i_wPointNum, uint16_t i_wWindowLen);

/*
 * @brief  8位信号形态学滤波（带多模式选择）
 * @param  io_abySignal    输入/输出信号数组
 * @param  i_wPointNum     信号长度
 * @param  i_wWindowLen    结构元素窗口长度
 * @param  i_byExtractMode 提取模式 (1=双极性, 2=仅正极性, 3=仅反极性)
 * @return 1=成功 0=失败
 * @note   2026.12.07 起包含淹没根部色标还原(按比例拉高, 见上)
 */
uint8_t KS_RsMorphFilter_U8(uint8_t io_abySignal[], uint16_t i_wPointNum, uint16_t i_wWindowLen, uint8_t i_byExtractMode);

uint16_t KsCalcMorphWindowLen(float i_fMarkWidthMm, float i_fGirthMm);
#endif /* KS_RS_MORPHFILTER_H_ */
