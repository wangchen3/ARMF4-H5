#include "../Common/Kesai_Process/ks_phase_template.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 独立数值积分，验证台阶和斜边的高斯卷积。 */
static double reference_sample(double x, double width, double height)
{
    const double strip = fmin(height, 3.5);
    const double bottom = (height - strip) / 2.0;
    double weighted = 0.0;
    double weights = 0.0;
    for (int i = 0; i < 9000; ++i)
    {
        const double offset = -2.25 + (i + 0.5) * 0.0005;
        const double position = x - offset;
        const double z = offset / 0.375;
        const double weight = exp(-0.5 * z * z);
        double depth = 0.0;
        if (position >= 0.0 && position <= width)
        {
            const double mark_height = height * (1.0 - position / width);
            depth = fmin(1.0, fmax(0.0, (mark_height - bottom) / strip));
        }
        weighted += weight * depth;
        weights += weight;
    }
    return weighted / weights;
}

static void check_shape(int16_t width, int16_t height)
{
    static KsPhaseTemplate forward;
    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, width, height);
    forward = g_stKsPhaseTemplate;
    assert(forward.Count > 1 && forward.Count <= KS_PHASE_TEMPLATE_CAPACITY);
    assert(forward.ScanHeightMm == height * 0.5f);
    assert(forward.OriginMm == -2.25f);
    assert(forward.WidthMm == width && forward.HeightMm == height);
    assert(fabs(forward.OriginMm + (forward.Count - 1) * forward.StepMm - (width + 2.25)) < 0.0001);
    assert(forward.Samples[0] == 0 && forward.Samples[forward.Count - 1] == 0);

    int peak = 0;
    for (int i = 1; i < forward.Count; ++i)
    {
        if (forward.Samples[i] > forward.Samples[peak])
        {
            peak = i;
        }
    }
    assert(forward.Samples[peak] == 65535);
    const double reference_peak = reference_sample(forward.OriginMm + peak * forward.StepMm, width, height);
    for (int i = 0; i < forward.Count; i += 17)
    {
        const double x = forward.OriginMm + i * forward.StepMm;
        const double actual = forward.Samples[i] / 65535.0;
        assert(fabs(actual - reference_sample(x, width, height) / reference_peak) < 0.003);
    }

    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, width, height);
    assert(g_stKsPhaseTemplate.Count == forward.Count);
    assert(memcmp(forward.Samples, g_stKsPhaseTemplate.Samples, forward.Count * sizeof(uint16_t)) == 0);

    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_STRAIGHT_LAST, width, height);
    assert(g_stKsPhaseTemplate.Count == forward.Count);
    for (int i = 0; i < forward.Count; ++i)
    {
        assert(g_stKsPhaseTemplate.Samples[i] == forward.Samples[forward.Count - 1 - i]);
    }
}

static void check_phase(KsPhaseTemplateDirection direction, int negative, int clip_other_edge)
{
    enum { COUNT = 720 };
    uint16_t wave[COUNT];
    const int use_last = direction == KS_PHASE_TEMPLATE_STRAIGHT_LAST;
    const float pitch = 0.02f;
    const float align = clip_other_edge ? (use_last ? -180.4f : 595.6f) : 190.4f;
    KS_PhaseTemplatePrepare(direction, 6, 6);
    const KsPhaseTemplate *const shape = &g_stKsPhaseTemplate;
    for (int i = 0; i < COUNT; ++i)
    {
        const float index = ((i - align) * pitch - shape->OriginMm) / shape->StepMm;
        float strength = 0.0f;
        if (index > 0 && index < shape->Count - 1)
        {
            const int p = (int)index;
            const float a = shape->Samples[p];
            const float b = shape->Samples[p + 1];
            strength = (a + (b - a) * (index - p)) / 65535.0f;
        }
        wave[i] = (uint16_t)(12000.0f + (negative ? -5700.0f : 5700.0f) * strength + 0.5f);
    }

    int i = use_last ? COUNT - 1 : 0;
    const int step = use_last ? -1 : 1;
    const int sign = negative ? -1 : 1;
    const int threshold = 2850;
    while (i + step >= 0 && i + step < COUNT && sign * (wave[i + step] - 12000) < threshold)
    {
        i += step;
    }
    assert(i + step >= 0 && i + step < COUNT);
    const float crossing = i + step * (threshold - sign * (wave[i] - 12000)) /
                                (float)(sign * ((int)wave[i + step] - wave[i]));
    const KsPhaseMatch fit = KS_PhaseTemplateMatch(wave, COUNT, pitch, crossing + 3.0f,
                                                   0.50f, negative, negative ? 12000 : 17700);
    assert(fit.Valid && !fit.AtLimit && fabs(fit.Delta) > 0.25f);
    assert(fabs((use_last ? fit.Trailing50 : fit.Leading50) - crossing) < 0.35f);
    assert(fit.NormalizedRmse < 0.015f);
    /* 现场导出的值应能直接画回原 ADC 坐标，包括反极性和反向扫描。 */
    assert(fabsf(fit.FitBaselineADC - 12000.0f) < 100.0f);
    assert(fabsf(fit.FitAmplitudeADC - (negative ? -5700.0f : 5700.0f)) < 150.0f);
    const float expected_origin = use_last ? COUNT - 1 - align - shape->WidthMm / pitch : align;
    assert(fabsf(fit.FitOriginPoint - expected_origin) < 0.35f);
    if (clip_other_edge)
    {
        assert(use_last ? fit.Leading50 < 0.0f : fit.Trailing50 > COUNT - 1);
    }
}

#if KS_PHASE_FUSION_ENABLE
static const KsFusionParam params = {3.0f, 9.0f};

static void check_phase_reset(void)
{
    KsFusionKey key = {.Color = 5};
    const KsFusionParam *p = KS_PhaseFusionParams();
    const KsFusionParam before = *p;
    for (unsigned i = 0; i < KS_FUSION_HISTORY_SIZE; ++i)
        KS_PhaseFusionProcess(p, &key, (float)i, 0);
    assert(g_stKsPhaseFusion.Ready);
    KS_PhaseFusionReset();
    assert(!g_stKsPhaseFusion.Ready && !g_stKsPhaseFusion.ValidCount && !g_stKsPhaseFusion.Valid);
    assert(p->RefSilk == before.RefSilk && p->RadiusSilk == before.RadiusSilk);
    assert(KS_PhaseFusionProcess(p, &key, 12.5f, 0) == 12.5f);
    assert(g_stKsPhaseFusion.ValidCount == 1);
    KS_PhaseFusionReset();
}

static void check_param_source(void)
{
    const KsFusionParam *p = KS_PhaseFusionParams();
#if KS_FUSION_USE_MASTER_PARAM
    KsFusionKey key = {0};
    assert(p->RefSilk == 0 && p->RadiusSilk == 0);
    KS_PhaseFusionMasterPoll(0, 0, 20, 60); /* 未收到新 95 */
    assert(p->RefSilk == 0 && p->RadiusSilk == 0);
    KS_PhaseFusionMasterPoll(1, 1, 0, 0);
    for (int i = 0; i < 39; ++i)
    {
        if (i == 5) KS_PhaseFusionMasterPoll(31, 1, 0, 0);
        if (i == 10) KS_PhaseFusionMasterPoll(61, 1, 20, 60);
        const float z = (float)((i*i*3) % 23) - 11;
        assert(KS_PhaseFusionProcess(p, &key, z, 0) == z);
        assert(g_stKsPhaseFusion.ValidCount == i + 1);
    }
    assert(p->RefSilk == 2 && p->RadiusSilk == 6);
    assert(KS_PhaseFusionProcess(p, &key, 80, 0) < 80);
    assert(g_stKsPhaseFusion.Ready && g_stKsPhaseFusion.Correction >= -6);
    /* PLC 独立取整，R 用收到的值。正常参数变化不丢历史。 */
    KS_PhaseFusionMasterPoll(91, 1, 23, 70);
    KS_PhaseFusionProcess(p, &key, 12, 0);
    assert(fabsf(g_stKsPhaseFusion.RefSilk - 2.3f) < 1e-5f);
    assert(g_stKsPhaseFusion.RadiusSilk == 7 && g_stKsPhaseFusion.Ready);

    /* 停机期间没有精采样，即使下一帧之前已恢复有效参数也必须重新预热。 */
    KS_PhaseFusionMasterPoll(121, 1, 0, 0);
    assert(!g_stKsPhaseFusion.Ready && !g_stKsPhaseFusion.ValidCount);
    KS_PhaseFusionMasterPoll(151, 1, 500, 1500);
    assert(p->RefSilk == 50 && p->RadiusSilk == 150);
    assert(KS_PhaseFusionProcess(p, &key, 80, 0) == 80);
    assert(g_stKsPhaseFusion.ValidCount == 1);

    const int16_t bad[][2] = {{-1,30}, {10,0}, {0,30}, {9,30}, {501,1500},
                              {500,1501}, {30,60}, {INT16_MIN,INT16_MAX}};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    {
        KS_PhaseFusionMasterPoll(181, 1, 10, 30);
        assert(p->RefSilk == 1 && p->RadiusSilk == 3);
        KS_PhaseFusionMasterPoll(182, 1, bad[i][0], bad[i][1]);
        assert(p->RefSilk == 0 && p->RadiusSilk == 0);
        assert(KS_PhaseFusionProcess(p, &key, -12, 0) == -12);
    }
    const uint32_t tick = UINT32_MAX - 10;
    KS_PhaseFusionMasterPoll(tick, 1, 20, 60);
    KS_PhaseFusionMasterPoll(tick + KS_FUSION_TIMEOUT_10MS - 1, 0, 20, 60);
    assert(p->RefSilk == 2);
    KS_PhaseFusionMasterPoll(tick + KS_FUSION_TIMEOUT_10MS, 0, 20, 60);
    assert(p->RefSilk == 0 && p->RadiusSilk == 0);
    assert(!g_stKsPhaseFusion.ValidCount);
#else
    assert(p->RefSilk == KS_FUSION_REF_SILK && p->RadiusSilk == KS_FUSION_RADIUS_SILK);
#endif
}

static void check_fusion(void)
{
    KsFusionKey key = {.Color = 2};
    for (int i = 1; i <= 40; ++i)
    {
        assert(KS_PhaseFusionProcess(&params, &key, 12.25f, 0) == 12.25f);
        assert(g_stKsPhaseFusion.Ready == (i == 40));
        assert(g_stKsPhaseFusion.ValidCount == i);
    }
    assert(g_stKsPhaseFusion.LocalJump == 0 && g_stKsPhaseFusion.Weight == 1);
    for (int code = -32768; code <= -32766; ++code)
    {
        assert(KS_PhaseFusionProcess(&params, &key, (float)code, 0) == code);
        assert(!g_stKsPhaseFusion.Valid && g_stKsPhaseFusion.ValidCount == 40);
    }
    assert(KS_PhaseFusionProcess(&params, &key, 19.5f, 1) == 19.5f);
    assert(g_stKsPhaseFusion.Paused && g_stKsPhaseFusion.ValidCount == 0);
    assert(KS_PhaseFusionProcess(&params, &key, 19.5f, 0) == 19.5f);
    assert(g_stKsPhaseFusion.ValidCount == 1 && !g_stKsPhaseFusion.Ready);

    /* 所有测量基准字段切换时都重新预热，切换当圈丢标也要复位。 */
    for (size_t i = 0; i < sizeof(key); ++i)
    {
        KS_PhaseFusionProcess(&params, &key, 8, 0);
        assert(g_stKsPhaseFusion.ValidCount == 2);
        ((unsigned char *)&key)[i] ^= 1;
        KS_PhaseFusionProcess(&params, &key, -32768, 0);
        assert(g_stKsPhaseFusion.ValidCount == 0);
        KS_PhaseFusionProcess(&params, &key, 8, 0);
    }

    const KsFusionParam bypass[] = {{0,9}, {3,0}, {100,9}};
    for (int sign = -1; sign <= 1; sign += 2)
    {
        KS_PhaseFusionProcess(&params, &key, 0, 1);
        for (int i = 0; i < 39; ++i)
        {
            float z = (float)((i*i*3) % 23) - 11;
            assert(KS_PhaseFusionProcess(&params, &key, z, 0) == z);
            if (i == 17) KS_PhaseFusionProcess(&params, &key, -32768, 0);
        }
        assert(g_stKsPhaseFusion.ValidCount == 39);
        const float step = sign * 80.0f;
        const float out = KS_PhaseFusionProcess(&params, &key, step, 0);
        assert(g_stKsPhaseFusion.Ready && g_stKsPhaseFusion.Weight < 1);
        assert(fabsf(out - step + sign * (1 - g_stKsPhaseFusion.Weight) * 9) < 0.0001f);
        for (int i = 0; i < 3; ++i)
            assert(KS_PhaseFusionProcess(&bypass[i], &key, step, 0) == step);
        for (int i = 0; i < 80; ++i)
        {
            float y = KS_PhaseFusionProcess(&params, &key, step, 0);
            assert(fabsf(y-step) <= (1-g_stKsPhaseFusion.Weight)*9 + 0.0001f);
        }
        assert(g_stKsPhaseFusion.Center == step && g_stKsPhaseFusion.LocalJump == 0);
    }
}

/* 可选命令行参数为 MATLAB V3 导出的逐圈 CSV，每个文件独立冷启动。 */
static void replay_fusion(const char *path)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    assert(file && fgets(line, sizeof(line), file));
    assert(strstr(line, "CompletedSilk,OutputSilk,CorrectionSilk,Ready,CenterSilk,LocalJumpSilk,Weight,"));
    KsFusionKey key = {0};
    KS_PhaseFusionProcess(&params, &key, 0, 1);
    double maxError = 0;
    unsigned rows = 0, ready = 0;
    while (fgets(line, sizeof(line), file))
    {
        double v[15];
        char *p = line;
        for (int i = 0; i < 15; ++i)
        {
            char *end;
            v[i] = strtod(p, &end);
            assert(end != p && (i == 14 || *end == ','));
            p = end + 1;
        }
        KsFusionParam setting = {(float)v[13], (float)v[14]};
        const float input = isfinite(v[5]) ? (float)v[5] : -32768.0f;
        const float result = KS_PhaseFusionProcess(&setting, &key, input, 0);
        ++rows;
        if (input == -32768.0f)
        {
            assert(result == input && !g_stKsPhaseFusion.Valid);
            continue;
        }
        const double diff = fabs(result - v[6]);
        assert(diff < 0.001 && g_stKsPhaseFusion.Ready == v[8]);
        if (diff > maxError) maxError = diff;
        assert(fabs(g_stKsPhaseFusion.Correction - v[7]) < 0.001);
        assert(fabsf(g_stKsPhaseFusion.Correction) <= (1-g_stKsPhaseFusion.Weight)*setting.RadiusSilk);
        if (v[8])
        {
            ++ready;
            assert(fabs(g_stKsPhaseFusion.Center - v[9]) < 0.001);
            assert(fabs(g_stKsPhaseFusion.LocalJump - v[10]) < 0.001);
            assert(fabs(g_stKsPhaseFusion.Weight - v[11]) < 0.001);
        }
    }
    assert(ready && !ferror(file));
    fclose(file);
    printf("%s: %u frames, %u ready, max error %.9f silk\n", path, rows, ready, maxError);
}
#endif

int main(int argc, char **argv)
{
    for (unsigned bit = 0; bit < 32; ++bit)
        assert(KS_PHASE_ENABLED(1u << bit) == (KS_PHASE_REPORT_V_RAW_1 && bit == 16));
    assert(!KS_PHASE_ENABLED(0xfffeffffu));
    assert(KS_PHASE_ENABLED(0xffffffffu) == !!KS_PHASE_REPORT_V_RAW_1);
#if KS_PHASE_FUSION_ENABLE
    check_param_source();
    check_phase_reset();
    check_fusion();
    for (int i = 1; i < argc; ++i) replay_fusion(argv[i]);
#else
    (void)argc;
    (void)argv;
#endif
    check_shape(6, 6);
    check_shape(4, 2);
    check_shape(1, 1);
    check_shape(255, 255);
    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_UNSUPPORTED, 6, 6);
    assert(g_stKsPhaseTemplate.Count == 0);
    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, 0, 6);
    assert(g_stKsPhaseTemplate.Count == 0);
    KS_PhaseTemplatePrepare(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, 6, 6);
    assert(g_stKsPhaseTemplate.Count > 1);
    check_phase(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, 1, 0);
    check_phase(KS_PHASE_TEMPLATE_STRAIGHT_LAST, 0, 0);
    check_phase(KS_PHASE_TEMPLATE_STRAIGHT_FIRST, 0, 1);
    check_phase(KS_PHASE_TEMPLATE_STRAIGHT_LAST, 1, 1);
    const uint16_t flat[16] = {0};
    assert(!KS_PhaseTemplateMatch(flat, 16, 0.02f, 7.0f, 0.50f, 1, 12000).Valid);
    return 0;
}
