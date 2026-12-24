#ifndef KS_PHASE_TEMPLATE_H_
#define KS_PHASE_TEMPLATE_H_

#include <stdint.h>
#if defined(USE_HAL_DRIVER)
#include "bsp_compat.h"
#endif

//Yang.zj 2026.12.24.135852 波形补全总开关(F4裁掉,H5保留)
/* 波形补全总开关。0 裁掉模板匹配及误差融合，1 允许主站 dwFlag_Ctl.16 控制。
 * 关闭时副字段沿用另一路阈值误差，0159 固定为 0。宿主算法测试默认开启。 */
#ifndef KS_USE_WAVE_COMPLETION
#if defined(BSP_CPU_F4) && BSP_CPU_F4
#define KS_USE_WAVE_COMPLETION 0
#else
#define KS_USE_WAVE_COMPLETION 1
#endif
#endif

#if !KS_USE_WAVE_COMPLETION
#undef KS_PHASE_REPORT_V_RAW_1
#undef KS_PHASE_FUSION_ENABLE
#define KS_PHASE_REPORT_V_RAW_1 0
#define KS_PHASE_FUSION_ENABLE 0
#define KS_PHASE_ENABLED(flags) 0
#else

#define KS_PHASE_SPOT_WIDTH_MM   1.5f
#define KS_PHASE_SPOT_HEIGHT_MM  3.5f
#define KS_PHASE_TEMPLATE_CAPACITY 2049
#define KS_PHASE_GATE_CAPACITY 3000

/* Mailbox dwFlag_Ctl.16 由主站按物理轴设置。V3 只覆盖副字段，主字段始终走阈值法。 */
#ifndef KS_PHASE_REPORT_V_RAW_1
#define KS_PHASE_REPORT_V_RAW_1 1
#endif
#define KS_PHASE_CTL_MASK (1u << 16)
#define KS_PHASE_ENABLED(flags) (KS_PHASE_REPORT_V_RAW_1 && (((flags) & KS_PHASE_CTL_MASK) != 0u))

/* 0 恢复 V3 未融合的副字段。 */
#ifndef KS_PHASE_FUSION_ENABLE
#define KS_PHASE_FUSION_ENABLE 1
#endif
/* 1 使用主站 95 号报文，0 使用下方固定值调试。1 丝 = 0.01 mm。 */
#ifndef KS_FUSION_USE_MASTER_PARAM
#define KS_FUSION_USE_MASTER_PARAM 1
#endif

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
    int16_t OldError;            /* 与旧路径比较，平均和飞点处理前，单位 0.01 mm */
    int16_t NewError;
#if KS_PHASE_FUSION_ENABLE
    float ErrorSilk;              /* 同一圈的 V3 未取整值，仅 Valid 时有效 */
#endif
    uint8_t Valid;
    uint8_t FollowOther;
    KsPhaseMatch First;          /* 实际参与纵向相减的两路，按相减顺序记录 */
    KsPhaseMatch Second;
} KsPhaseShadow;

extern KsPhaseShadow g_stKsPhaseShadow;

#ifndef KS_FUSION_REF_SILK
#define KS_FUSION_REF_SILK 3.0f
#endif
#ifndef KS_FUSION_RADIUS_SILK
#define KS_FUSION_RADIUS_SILK 9.0f
#endif
#define KS_FUSION_HISTORY_SIZE 40
#define KS_FUSION_CENTER_SIZE  15

#if KS_PHASE_FUSION_ENABLE
#if KS_FUSION_HISTORY_SIZE > 255 || KS_FUSION_HISTORY_SIZE % 2 != 0 || \
    KS_FUSION_CENTER_SIZE >= KS_FUSION_HISTORY_SIZE || KS_FUSION_CENTER_SIZE % 2 != 1
#error "Fusion needs an even history size <= 255 and a shorter odd center window"
#endif

typedef struct
{
    float RefSilk;
    float RadiusSilk;
} KsFusionParam;

const KsFusionParam *KS_PhaseFusionParams(void);
void KS_PhaseFusionReset(void);
#if KS_FUSION_USE_MASTER_PARAM
/* GLINKII 每轮 5 × 60 ms，连续约 5 轮未更新则直通。 */
#define KS_FUSION_TIMEOUT_10MS 150u
//Yang.zj 2026.12.24.135852 95号包ξ/融合半径单位改为0.001丝
/* 95 号报文中的 ξ、r 使用 0.001 丝为一个码。字段仍为 int16_t，
 * 因此接收门槛的上限受 INT16_MAX 限制。R 与 3×ξ 的允许误差为 0.2 丝。 */
#define KS_FUSION_PARAM_SCALE 1000
#define KS_FUSION_PARAM_REL_TOL 200
void KS_PhaseFusionMasterPoll(uint32_t now, uint8_t fresh95, int16_t ref1000, int16_t radius1000);
#endif

/* 每个字段都来自本圈参数，按字节比较，不包含逐圈变化的波门位置。 */
typedef struct
{
    uint8_t Color, Follow, Signal, Polarity;
    uint8_t MarkType, Arrange, Width, Height;
    uint8_t DoubleGate, FollowOther, Bipolar, Device;
} KsFusionKey;

typedef struct
{
    float RefSilk, RadiusSilk;
    float LocalJump, Center, Weight;
    float InputError, OutputError, Correction;
    uint8_t ValidCount, Ready, Valid, Paused; /* Ready 为历史已满，Valid 为本圈有值 */
} KsPhaseFusionDebug;

extern volatile KsPhaseFusionDebug g_stKsPhaseFusion;

/* 单站单任务，每个精采样帧调用一次。无结果传丢标码，暂停时清空历史并直通。 */
float KS_PhaseFusionProcess(const KsFusionParam *param, const KsFusionKey *key,
                            float errorSilk, uint8_t paused);
#endif

#endif /* KS_USE_WAVE_COMPLETION */
#endif
