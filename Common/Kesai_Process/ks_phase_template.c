#include "ks_phase_template.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#if defined(__arm__) || defined(__thumb__) || defined(__ARMCC_VERSION)
#include "ks_dwt_time.h"
#endif

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif

/* 矩形光斑：沿高度均匀，沿扫描方向使用截断在 ±6σ 的高斯。 */
#define KS_PHASE_SPOT_SIGMA_MM (KS_PHASE_SPOT_WIDTH_MM / 4.0f)
#define KS_PHASE_KERNEL_TAIL_MM (6.0f * KS_PHASE_SPOT_SIGMA_MM)
#define KS_PHASE_KERNEL_INTERVALS 72
#define KS_PHASE_KERNEL_STEP_MM (2.0f * KS_PHASE_KERNEL_TAIL_MM / KS_PHASE_KERNEL_INTERVALS)
#define KS_PHASE_TEMPLATE_TARGET_STEP_MM 0.005f

typedef struct
{
    float Mass;
    float Integral;
} KsPhaseKernelIntegral;

KsPhaseTemplate g_stKsPhaseTemplate;
volatile KsPhaseTiming g_stKsPhaseTiming;

static KsPhaseKernelIntegral kernel[KS_PHASE_KERNEL_INTERVALS + 1];

static void prepare_kernel(void)
{
    if (kernel[KS_PHASE_KERNEL_INTERVALS].Mass > 0.0f)
    {
        return;
    }

    float last_density = expf(-18.0f);
    for (int i = 1; i <= KS_PHASE_KERNEL_INTERVALS; ++i)
    {
        const float x = i * KS_PHASE_KERNEL_STEP_MM - KS_PHASE_KERNEL_TAIL_MM;
        const float z = x / KS_PHASE_SPOT_SIGMA_MM;
        const float density = expf(-0.5f * z * z);
        kernel[i].Mass = kernel[i - 1].Mass + 0.5f * (last_density + density) * KS_PHASE_KERNEL_STEP_MM;
        kernel[i].Integral = kernel[i - 1].Integral +
                             0.5f * (kernel[i - 1].Mass + kernel[i].Mass) * KS_PHASE_KERNEL_STEP_MM;
        last_density = density;
    }

    const float scale = 1.0f / kernel[KS_PHASE_KERNEL_INTERVALS].Mass;
    for (int i = 1; i <= KS_PHASE_KERNEL_INTERVALS; ++i)
    {
        kernel[i].Mass *= scale;
        kernel[i].Integral *= scale;
    }
    kernel[KS_PHASE_KERNEL_INTERVALS].Mass = 1.0f;
}

static KsPhaseKernelIntegral kernel_at(float x_mm)
{
    const float index = (x_mm + KS_PHASE_KERNEL_TAIL_MM) / KS_PHASE_KERNEL_STEP_MM;
    if (index <= 0.0f)
    {
        return (KsPhaseKernelIntegral){0.0f, 0.0f};
    }
    if (index >= KS_PHASE_KERNEL_INTERVALS)
    {
        return (KsPhaseKernelIntegral){1.0f,
            kernel[KS_PHASE_KERNEL_INTERVALS].Integral + x_mm - KS_PHASE_KERNEL_TAIL_MM};
    }

    const int i = (int)index;
    const float fraction = index - i;
    const float mass = kernel[i].Mass + fraction * (kernel[i + 1].Mass - kernel[i].Mass);
    return (KsPhaseKernelIntegral){mass,
        kernel[i].Integral + 0.5f * (kernel[i].Mass + mass) * fraction * KS_PHASE_KERNEL_STEP_MM};
}

void KS_PhaseTemplatePrepare(KsPhaseTemplateDirection direction, int16_t width_mm, int16_t height_mm)
{
    KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    if (shape->Direction == direction && shape->WidthMm == width_mm && shape->HeightMm == height_mm)
    {
        return;
    }

    g_stKsPhaseTiming = (KsPhaseTiming){0};
#ifdef KS_DWT_CYCCNT
    const int timing = g_byCalcErr_DwtInited && !g_byCalcErr_DwtFail;
    const uint32_t start = timing ? KS_DWT_CYCCNT : 0;
#endif
    shape->Count = 0;
    shape->Direction = direction;
    shape->WidthMm = width_mm;
    shape->HeightMm = height_mm;
    shape->ScanHeightMm = 0.5f * height_mm;
    shape->OriginMm = -KS_PHASE_KERNEL_TAIL_MM;
    shape->StepMm = 0.0f;

    if (width_mm <= 0 || height_mm <= 0 ||
        (direction != KS_PHASE_TEMPLATE_STRAIGHT_FIRST && direction != KS_PHASE_TEMPLATE_STRAIGHT_LAST))
    {
        return;
    }

    prepare_kernel();

    /* 顶宽为 0。居中光斑与色标高度域取交集，斜边在这段内形成线性下降。 */
    const float strip = height_mm < KS_PHASE_SPOT_HEIGHT_MM ? (float)height_mm : KS_PHASE_SPOT_HEIGHT_MM;
    const float ramp_width = width_mm * strip / height_mm;
    const float ramp_start = 0.5f * (width_mm - ramp_width);
    const float ramp_end = 0.5f * (width_mm + ramp_width);
    const float span = width_mm + 2.0f * KS_PHASE_KERNEL_TAIL_MM;
    const float target_intervals = span / KS_PHASE_TEMPLATE_TARGET_STEP_MM;
    const int intervals = target_intervals >= KS_PHASE_TEMPLATE_CAPACITY - 1
        ? KS_PHASE_TEMPLATE_CAPACITY - 1 : (int)ceilf(target_intervals);
    const float step_mm = span / intervals;
    uint16_t peak = 0;

    for (int i = 0; i <= intervals; ++i)
    {
        const float x_mm = shape->OriginMm + i * step_mm;
        /* 卷积结果 = 左侧阶跃响应 - 右侧线性下降的响应。反向标记在写入时镜像。 */
        float depth = kernel_at(x_mm).Mass -
                      (kernel_at(x_mm - ramp_start).Integral - kernel_at(x_mm - ramp_end).Integral) / ramp_width;
        if (depth < 0.0f)
        {
            depth = 0.0f;
        }
        if (depth > 1.0f)
        {
            depth = 1.0f;
        }

        const uint16_t sample = (uint16_t)(depth * 65535.0f + 0.5f);
        shape->Samples[direction == KS_PHASE_TEMPLATE_STRAIGHT_FIRST ? i : intervals - i] = sample;
        if (sample > peak)
        {
            peak = sample;
        }
    }

    if (peak == 0)
    {
        return;
    }
    for (int i = 0; i <= intervals; ++i)
    {
        shape->Samples[i] = (uint16_t)(((uint32_t)shape->Samples[i] * 65535u + peak / 2u) / peak);
    }
    shape->StepMm = step_mm;
    shape->Count = (uint16_t)(intervals + 1);
#ifdef KS_DWT_CYCCNT
    if (timing)
        g_stKsPhaseTiming.BuildMs = (KS_DWT_CYCCNT - start) * 1000.0f / SystemCoreClock;
#endif
}

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif

/* 粗细搜索保留 ±6 点范围与 0.25 点分辨率。匹配核单独优化，便于 Debug 版上板计时。 */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("O2")
#endif

#define KS_PHASE_QUARTER_LIMIT 24
#define KS_PHASE_SAMPLE_SCALE (1.0f / 65535.0f)

/* 两路依次匹配，共用一份窗口缓存。每个相位直接按 4 倍步长读取模板。 */
static uint16_t fit_template[4 * (KS_PHASE_GATE_CAPACITY - 1) + 2 * KS_PHASE_QUARTER_LIMIT + 1];
static float fit_signal[KS_PHASE_GATE_CAPACITY];

static uint16_t oriented_sample(int index, int reversed)
{
    const KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    return shape->Samples[reversed ? shape->Count - 1 - index : index];
}

static float template_edge_mm(float fraction, int reversed)
{
    const KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    const float target = 65535.0f * fraction;
    uint16_t before = oriented_sample(0, reversed);
    for (int i = 1; i < shape->Count; ++i)
    {
        const uint16_t after = oriented_sample(i, reversed);
        if (after >= target)
        {
            const float position = i - 1 + (target - before) / (after - before);
            return shape->OriginMm + position * shape->StepMm;
        }
        before = after;
    }
    return NAN;
}

static uint16_t sample_template(float x_mm, int reversed)
{
    const KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    const float index = (x_mm - shape->OriginMm) / shape->StepMm;
    if (index <= 0.0f || index >= shape->Count - 1)
    {
        return 0;
    }
    const int i = (int)index;
    const uint16_t a = oriented_sample(i, reversed);
    const uint16_t b = oriented_sample(i + 1, reversed);
    return (uint16_t)(a + (b - a) * (index - i) + 0.5f);
}

static int slope_at(const uint16_t *wave, int stride, int sign, int index)
{
    return sign * ((int)wave[(index + 1) * stride] - (int)wave[index * stride]);
}

static float slope_centroid(const uint16_t *wave, int stride, int sign, int count, float seed)
{
    /* 与 V3 一致：在过阈点 ±90 点找最大斜率，取 20% 以上的连续陡坡段。 */
    const int center = (int)seed;
    const int lo = center < 90 ? 0 : center - 90;
    const int hi = center + 89 < count - 2 ? center + 89 : count - 2;
    int peak = lo;
    int slope_max = 0;
    for (int i = lo; i <= hi; ++i)
    {
        const int slope = slope_at(wave, stride, sign, i);
        if (slope > slope_max)
        {
            slope_max = slope;
            peak = i;
        }
    }
    if (slope_max <= 0)
    {
        return seed;
    }

    const int threshold = (slope_max + 4) / 5;
    int first = peak;
    int last = peak;
    while (first > 0 && slope_at(wave, stride, sign, first - 1) >= threshold)
    {
        --first;
    }
    while (last < count - 2 && slope_at(wave, stride, sign, last + 1) >= threshold)
    {
        ++last;
    }

    float weighted_position = 0.0f;
    float total = 0.0f;
    for (int i = first; i <= last; ++i)
    {
        const int slope = slope_at(wave, stride, sign, i);
        weighted_position += (i + 0.5f) * slope;
        total += slope;
    }
    return weighted_position / total;
}

typedef struct
{
    int QuarterShift;
    float Loss;
    float Rmse;
    float Base;
    float Amp;
} KsPhaseCandidate;

static KsPhaseCandidate fit_phase(int quarter_shift, int n, float inv_scale, int rounds)
{
    const uint16_t *const shape = fit_template + KS_PHASE_QUARTER_LIMIT - quarter_shift;
    float amp = 0.0f;
    float base = 0.0f;
    KsPhaseCandidate result = {quarter_shift, INFINITY, INFINITY, 0, 0};
    for (int round = 0; round < rounds; ++round)
    {
        float sw = 0.0f, sr = 0.0f, srr = 0.0f, sy = 0.0f, sry = 0.0f;
        for (int i = 0; i < n; ++i)
        {
            const float r = shape[4 * i] * KS_PHASE_SAMPLE_SCALE;
            const float y = fit_signal[i];
            const float error = (y - base - amp * r) * inv_scale;
            const float w = round == 0 ? 1.0f : 1.0f / (1.0f + error * error);
            const float wr = w * r;
            sw += w;
            sr += wr;
            srr += wr * r;
            sy += w * y;
            sry += wr * y;
        }
        const float det = sw * srr - sr * sr;
        if (det <= 0.0f)
        {
            return result;
        }
        amp = (sw * sry - sr * sy) / det;
        base = (srr * sy - sr * sry) / det;
    }
    if (!(amp > 0.0f))
    {
        return result;
    }

    float loss = 0.0f;
    float squared = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        const float residual = fit_signal[i] - base - amp * (shape[4 * i] * KS_PHASE_SAMPLE_SCALE);
        squared += residual * residual;
        if (rounds > 1)
        {
            const float error = residual * inv_scale;
            loss += log1pf(error * error);
        }
    }
    result.Loss = rounds == 1 ? squared : loss;
    if (rounds > 1)
    {
        result.Rmse = sqrtf(squared / n) / amp;
        result.Base = base;
        result.Amp = amp;
    }
    return result;
}

static void rank_phase(KsPhaseCandidate best[3], KsPhaseCandidate candidate)
{
    for (int i = 0; i < 3; ++i)
    {
        if (candidate.Loss < best[i].Loss)
        {
            const KsPhaseCandidate displaced = best[i];
            best[i] = candidate;
            candidate = displaced;
        }
    }
}

KsPhaseMatch KS_PhaseTemplateMatch(const uint16_t *samples, int count, float pitch_mm,
                                  float seed, float seed_fraction, int negative, uint16_t max_adc)
{
    KsPhaseMatch result = {0};
    const KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    if (shape->Count == 0 || samples == NULL || count < 12 || count > KS_PHASE_GATE_CAPACITY ||
        !isfinite(pitch_mm) || pitch_mm <= 0.0f || max_adc == 0 ||
        !(seed >= 0.0f && seed < count - 1) || !(seed_fraction > 0.0f && seed_fraction < 1.0f))
    {
        return result;
    }

    /* 后直边反向读波形；恢复坐标时，前后沿和 Δ 一起反转。 */
    const int reverse = shape->Direction == KS_PHASE_TEMPLATE_STRAIGHT_LAST;
    const uint16_t *const wave = samples + (reverse ? count - 1 : 0);
    const int stride = reverse ? -1 : 1;
    const int sign = negative ? -1 : 1;
    const float seed_oriented = reverse ? count - 1 - seed : seed;
    const float center = slope_centroid(wave, stride, sign, count, seed_oriented);
    const float align = 0.5f * (seed_oriented + center) - template_edge_mm(seed_fraction, reverse) / pitch_mm;
    const float low = align + template_edge_mm(0.10f, reverse) / pitch_mm - 60.0f;
    const float high = align + template_edge_mm(0.90f, reverse) / pitch_mm + 15.0f;
    if (!(low <= count - 1 && high >= 0.0f))
    {
        return result;
    }
    const int first = low <= 0.0f ? 0 : (int)ceilf(low);
    const int last = high >= count - 1 ? count - 1 : (int)floorf(high);
    const int n = last - first + 1;
    if (n < 12)
    {
        return result;
    }

    const uint16_t base_adc = wave[first * stride];
    for (int i = 0; i < n; ++i)
    {
        fit_signal[i] = (float)(sign * ((int)wave[(first + i) * stride] - base_adc));
    }
    const int template_count = 4 * (n - 1) + 2 * KS_PHASE_QUARTER_LIMIT + 1;
    for (int i = 0; i < template_count; ++i)
    {
        const float u_mm = (first - align + 0.25f * (i - KS_PHASE_QUARTER_LIMIT)) * pitch_mm;
        fit_template[i] = sample_template(u_mm, reverse);
    }

    const float inv_scale = 10.0f / max_adc;
    KsPhaseCandidate best[3] = {{0, INFINITY, INFINITY, 0, 0}, {0, INFINITY, INFINITY, 0, 0}, {0, INFINITY, INFINITY, 0, 0}};
    for (int d = -KS_PHASE_QUARTER_LIMIT; d <= KS_PHASE_QUARTER_LIMIT; d += 4)
    {
        rank_phase(best, fit_phase(d, n, inv_scale, 1));
    }
    const int coarse = best[0].QuarterShift;
    for (int d = coarse - 2; d <= coarse + 2; ++d)
    {
        if (d != coarse && d >= -KS_PHASE_QUARTER_LIMIT && d <= KS_PHASE_QUARTER_LIMIT)
        {
            rank_phase(best, fit_phase(d, n, inv_scale, 1));
        }
    }

    KsPhaseCandidate winner = {0, INFINITY, INFINITY, 0, 0};
    for (int i = 0; i < 3 && isfinite(best[i].Loss); ++i)
    {
        const KsPhaseCandidate fitted = fit_phase(best[i].QuarterShift, n, inv_scale, 4);
        if (fitted.Loss < winner.Loss)
        {
            winner = fitted;
        }
    }
    if (!isfinite(winner.Loss))
    {
        return result;
    }

    const float delta = 0.25f * winner.QuarterShift;
    const float leading = align + delta + template_edge_mm(0.50f, reverse) / pitch_mm;
    const float trailing = align + delta + (shape->WidthMm - template_edge_mm(0.50f, !reverse)) / pitch_mm;
    result.Leading50 = reverse ? count - 1 - trailing : leading;
    result.Trailing50 = reverse ? count - 1 - leading : trailing;
    result.Delta = reverse ? -delta : delta;
    result.NormalizedRmse = winner.Rmse;
    result.FitOriginPoint = align + delta;
    result.FitBaselineADC = base_adc + sign * winner.Base;
    result.FitAmplitudeADC = sign * winner.Amp;
    result.AtLimit = winner.QuarterShift == -KS_PHASE_QUARTER_LIMIT || winner.QuarterShift == KS_PHASE_QUARTER_LIMIT;
    /* 弱色标缺另一侧边沿时仍可配准；只要求用于定位的直边落在有效波门内。 */
    result.Valid = !result.AtLimit && leading >= 0.0f && leading <= count - 1;
    return result;
}

/* V3 纵向误差融合。只使用补全后的原始浮点误差更新历史。 */
#if KS_PHASE_FUSION_ENABLE
volatile KsPhaseFusionDebug g_stKsPhaseFusion;

static struct
{
    KsFusionKey key;
    float raw[KS_FUSION_HISTORY_SIZE];
    uint8_t next, count;
} fusionHistory;

/* 只重置本站历史，保留 95 号参数和超时计时。 */
void KS_PhaseFusionReset(void)
{
    fusionHistory.next = fusionHistory.count = 0;
    g_stKsPhaseFusion = (KsPhaseFusionDebug){ .Weight = 1.0f };
}

#if KS_FUSION_USE_MASTER_PARAM
/* 通信和精采样均在主循环执行。停机时可能没有精采样，收到清零帧就复位。 */
static KsFusionParam fusionParam;
typedef enum { WA_WAIT, WA_READY, WA_ZERO, WA_INVALID, WA_TIMEOUT } KsMasterState;
static KsMasterState masterState;
static uint32_t last95;

void KS_PhaseFusionMasterPoll(uint32_t now, uint8_t fresh95, int16_t ref10, int16_t radius10)
{
    if (masterState != WA_WAIT && masterState != WA_TIMEOUT &&
        (uint32_t)(now - last95) >= KS_FUSION_TIMEOUT_10MS)
    {
        masterState = WA_TIMEOUT;
        fusionParam = (KsFusionParam){0};
        KS_PhaseFusionReset();
    }
    if (!fresh95) return;
    last95 = now;

    /* PLC 筛选 1 <= ref < 50，R = 3*ref。两项分别取整，允许 2 个码的偏差。
     * 旧主站的预留字节和越界值不能直接作为参数使用。 */
    const int delta = radius10 - 3 * ref10;
    if (ref10 >= 10 && ref10 <= 500 && radius10 >= 30 && radius10 <= 1500 &&
        delta >= -2 && delta <= 2)
    {
        fusionParam = (KsFusionParam){ref10 * 0.1f, radius10 * 0.1f};
        masterState = WA_READY;
        return;
    }

    /* 0/0 表示停机或主站预热。只在进入该状态时清一次，随后允许并行积累。 */
    const KsMasterState state = (ref10 == 0 && radius10 == 0) ? WA_ZERO : WA_INVALID;
    if (masterState != state) KS_PhaseFusionReset();
    masterState = state;
    fusionParam = (KsFusionParam){0};
}
#else
static const KsFusionParam fusionParam = {KS_FUSION_REF_SILK, KS_FUSION_RADIUS_SILK};
#endif

const KsFusionParam *KS_PhaseFusionParams(void)
{
    return &fusionParam;
}

static float fusion_median(float *v, unsigned n)
{
    for (unsigned i = 1; i < n; ++i)
    {
        float value = v[i];
        unsigned j = i;
        while (j && v[j-1] > value)
        {
            v[j] = v[j-1];
            --j;
        }
        v[j] = value;
    }
    return v[n/2];  /* 39 个差分或 15 个历史值，均为奇数 */
}

static void fusion_apply(KsPhaseFusionDebug *d)
{
    /* next 是满窗中最早的样本。临时数组只排序差分或中位数副本。 */
    static float work[KS_FUSION_HISTORY_SIZE-1];
    const unsigned n = KS_FUSION_HISTORY_SIZE - 1;
    unsigned pos = fusionHistory.next;
    for (unsigned i = 0; i < n; ++i)
    {
        const float previous = fusionHistory.raw[pos];
        if (++pos == KS_FUSION_HISTORY_SIZE) pos = 0;
        work[i] = fusionHistory.raw[pos] - previous;
    }
    const float change = fusion_median(work, n);
    for (unsigned i = 0; i < n; ++i)
        work[i] = fabsf(work[i] - change);
    d->LocalJump = (1.4826f / 1.41421356237f) * fusion_median(work, n);

    /* pos 为当前圈，先后退再取样，中心不含当前圈。 */
    for (unsigned i = 0; i < KS_FUSION_CENTER_SIZE; ++i)
    {
        if (!pos) pos = KS_FUSION_HISTORY_SIZE;
        work[i] = fusionHistory.raw[--pos];
    }
    d->Center = fusion_median(work, KS_FUSION_CENTER_SIZE);
    if (!(d->LocalJump > 0 && d->RefSilk > 0 && d->RadiusSilk > 0))
        return;

    const float ratio = d->RefSilk / d->LocalJump;
    const float weight = ratio * ratio + 0.1122f;
    if (weight >= 1.0f) return;
    d->Weight = weight;
    float offset = d->InputError - d->Center;
    if (offset > d->RadiusSilk) offset = d->RadiusSilk;
    if (offset < -d->RadiusSilk) offset = -d->RadiusSilk;
    d->Correction = (weight - 1.0f) * offset;
    d->OutputError += d->Correction;
}

float KS_PhaseFusionProcess(const KsFusionParam *param, const KsFusionKey *key,
                            float errorSilk, uint8_t paused)
{
#ifdef KS_DWT_CYCCNT
    const int timing = g_byCalcErr_DwtInited && !g_byCalcErr_DwtFail;
    const uint32_t start = timing ? KS_DWT_CYCCNT : 0;
#endif
    if (paused || memcmp(&fusionHistory.key, key, sizeof(*key)) != 0)
    {
        fusionHistory.key = *key;
        fusionHistory.next = fusionHistory.count = 0;
    }

    /* int16 最低三个编码依次为丢标、飞点和让料头，均不作为历史样本。 */
    const uint8_t valid = errorSilk > INT16_MIN + 2 && errorSilk <= INT16_MAX;
    KsPhaseFusionDebug d = {
        .RefSilk = param->RefSilk, .RadiusSilk = param->RadiusSilk,
        .InputError = errorSilk, .OutputError = errorSilk, .Weight = 1.0f,
        .Valid = valid, .Paused = paused
    };
    if (valid && !paused)
    {
        fusionHistory.raw[fusionHistory.next] = errorSilk;
        if (++fusionHistory.next == KS_FUSION_HISTORY_SIZE) fusionHistory.next = 0;
        if (fusionHistory.count < KS_FUSION_HISTORY_SIZE) ++fusionHistory.count;
        if (fusionHistory.count == KS_FUSION_HISTORY_SIZE) fusion_apply(&d);
    }
    d.ValidCount = fusionHistory.count;
    d.Ready = fusionHistory.count == KS_FUSION_HISTORY_SIZE;
#ifdef KS_DWT_CYCCNT
    if (timing) d.FusionCycles = KS_DWT_CYCCNT - start;
#endif
    g_stKsPhaseFusion = d;
    return d.OutputError;
}

#endif /* KS_PHASE_FUSION_ENABLE */

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
