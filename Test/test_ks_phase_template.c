#include "../Common/Kesai_Process/ks_phase_template.h"
#include <assert.h>
#include <math.h>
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
    if (clip_other_edge)
    {
        assert(use_last ? fit.Leading50 < 0.0f : fit.Trailing50 > COUNT - 1);
    }
}

int main(void)
{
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
