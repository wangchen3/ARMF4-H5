#ifndef KS_PHASE_TEMPLATE_H_
#define KS_PHASE_TEMPLATE_H_

#include <stdint.h>

#define KS_PHASE_SPOT_WIDTH_MM   1.5f
#define KS_PHASE_SPOT_HEIGHT_MM  3.5f
#define KS_PHASE_TEMPLATE_CAPACITY 2049
#define KS_PHASE_GATE_CAPACITY 3000

typedef enum
{
    KS_PHASE_TEMPLATE_UNSUPPORTED = 0,
    KS_PHASE_TEMPLATE_STRAIGHT_FIRST,
    KS_PHASE_TEMPLATE_STRAIGHT_LAST
} KsPhaseTemplateDirection;

typedef struct
{
    KsPhaseTemplateDirection Direction;
    int16_t WidthMm;              /* C：扫描方向总宽 */
    int16_t HeightMm;             /* B：垂直于扫描方向的高度 */
    float ScanHeightMm;           /* 居中扫描，B/2 */
    float OriginMm;               /* 第 0 个模板点，范围起点为色标左端之前 */
    float StepMm;
    uint16_t Count;               /* 0 表示当前标记无可用模板 */
    uint16_t Samples[KS_PHASE_TEMPLATE_CAPACITY]; /* 归一化深度，65535 为峰值 */
} KsPhaseTemplate;

extern KsPhaseTemplate g_stKsPhaseTemplate;

/* 标记几何改变时重建；位置信息与实测波形的极性由误差链处理。 */
void KS_PhaseTemplatePrepare(KsPhaseTemplateDirection direction, int16_t width_mm, int16_t height_mm);

typedef struct
{
    float Leading50;             /* 波门内坐标，单位为采样点 */
    float Trailing50;
    float Delta;                 /* 相对粗对齐的相位修正，正值沿采样方向 */
    float NormalizedRmse;        /* 匹配窗口 RMSE / 拟合幅值 */
    uint8_t AtLimit;
    uint8_t Valid;
} KsPhaseMatch;

/* seed 是固件在直边一侧找到的过阈点。seed_fraction 为对应的归一阈值。 */
KsPhaseMatch KS_PhaseTemplateMatch(const uint16_t *samples, int count, float pitch_mm,
                                  float seed, float seed_fraction, int negative, uint16_t max_adc);

typedef struct
{
    uint32_t Sequence;
    uint32_t MatchCycles;         /* DWT 旁路耗时；计数器未启用时为 0 */
    int16_t OldError;            /* 与旧路径比较，平均和飞点处理前，单位 0.01 mm */
    int16_t NewError;
    uint8_t Valid;
    uint8_t FollowOther;
    KsPhaseMatch First;          /* 实际参与纵向相减的两路，按相减顺序记录 */
    KsPhaseMatch Second;
} KsPhaseShadow;

extern KsPhaseShadow g_stKsPhaseShadow;

#endif
