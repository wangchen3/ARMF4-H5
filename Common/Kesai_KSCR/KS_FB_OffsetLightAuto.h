/* Portable dual-channel offset / source-light controller.
 * Call from one task only. All times are unsigned 10 ms ticks.
 * Samples are borrowed for the duration of the input call only. */
#ifndef KS_FB_OFFSET_LIGHT_AUTO_H
#define KS_FB_OFFSET_LIGHT_AUTO_H
#include <stdint.h>
#ifndef KS_USE_OFFSET_LIGHT_AUTO
//Yang.zj 2026.12.24.135852 屏蔽新自调(偏移光源自调)
#define KS_USE_OFFSET_LIGHT_AUTO 0
#endif
#if KS_USE_OFFSET_LIGHT_AUTO
#ifdef __cplusplus
extern "C" {
#endif

enum { OLA_IDLE_CMD, OLA_COARSE, OLA_FINE, OLA_CANCEL, OLA_GATE_EDIT };
enum { OLA_NONE, OLA_OFFSET, OLA_LIGHT };
typedef enum {
    OLA_IDLE, OLA_INIT, OLA_SAMPLE, OLA_CHECK, OLA_RECOVER,
    OLA_APPLY = 9, /* preserve debugger state numbers */ OLA_WAIT_APPLY, OLA_WAIT_STABLE, OLA_VERIFY, OLA_DONE, OLA_ERROR,
    OLA_RESTORE, OLA_SKIPPED, OLA_GATE_EDITED
} KS_OLA_State;
typedef enum {
    OLA_OK, OLA_STOPPED, OLA_OLD_BUSY, OLA_LINK_LOST, OLA_MANUAL,
    OLA_BAD_GATE, OLA_SELECTION_CHANGED, OLA_NO_MARK, OLA_NEED_COARSE,
    OLA_BAD_INPUT, OLA_DAC_ERROR, OLA_DAC_TIMEOUT, OLA_FRAME_TIMEOUT,
    OLA_UNSTABLE, OLA_LIMIT, OLA_NO_RESPONSE, OLA_BAD_MODEL, OLA_NOT_CONVERGED
} KS_OLA_Error;

typedef struct {
    uint8_t rgb, bipolar, reverse, device;
    uint8_t gate, gateCount; /* zero-based gate, count 0 = unsupported */
    int16_t width, total, start, secondStart;
    uint8_t offsetMirror; /* Yang.zj 2026.12.21.154911 新款月光宝盒PRO极性处理 */
} KS_OLA_Selection;
typedef struct {
    uint32_t now;
    uint8_t online, legacyBusy;
    uint8_t smallSignalMask; /* bit0=T1, bit1=T2. Only flagged channels run command 2. */
    KS_OLA_Selection selection[2];
    float offset[2], light[2]; /* V */
} KS_OLA_ControlInput;
typedef struct {
    uint8_t owned, action[2]; /* OLA_NONE / OLA_OFFSET / OLA_LIGHT */
    float volts[2];
} KS_OLA_ControlOutput;
typedef struct {
    uint16_t low, high; /* counts of samples on each rail, including zero */
    uint8_t min, max, valid;
} KS_OLA_RoundStats;
typedef struct {
    uint32_t now, sequence;
    KS_OLA_RoundStats stats[2]; /* snapshot before in-place HMI filtering */
    uint8_t baselineFresh; /* both selected channels recomputed on this round */
    uint8_t baseline[2];   /* existing 4000-point baseline, already converted to 0..255 */
} KS_OLA_RoundInput;
typedef struct {
    uint32_t now, sequence;
    const uint16_t *samples[2]; /* unfiltered, already converted to unsigned, gates concatenated */
    uint16_t length; /* valid words per channel, bounded by array capacity */
    uint8_t gate[2];     /* selected zero-based gate for each channel */
    float minimumAmplitude; /* active small-signal threshold from registration */
    float baseline[2], amplitude[2]; /* same-frame registration results in ADC counts */
} KS_OLA_FineInput;
typedef struct {
    uint32_t now;
    uint8_t channel, action, success;
    uint16_t code;
} KS_OLA_DacEvent;

typedef struct {
    KS_OLA_State state;
    KS_OLA_Error error;
    KS_OLA_Selection selection;
    uint8_t mode, active, action, stableCount, steps, enhancing, weakTrials;
    /* Coarse: supplied baseline, dominant extremum, absolute excursion. Fine: normalized background, peak, amplitude. */
    uint16_t base, peak, amplitude, rawMin, rawMax, width;
    float fineBase, fineAmplitude; /* original registration values, before polarity conversion / rounding */
    uint16_t roundBase, roundLow, roundHigh; /* 4000-point baseline and 800-point rail counts */
    uint8_t roundMin, roundMax, roundHeight, smallSignal; /* roundHeight = max - min */
    uint8_t bestValid, restoring, restored;
    uint16_t bestScore;
    int16_t bestMv[2]; /* [offset, light], measured operating points */
    KS_OLA_Error restoreError;
    uint16_t lowCount, highCount; /* physical rail hits */
    uint8_t clipLow, clipHigh;    /* normalized background and mark */
    int16_t initialMv[2], currentMv[2], appliedMv, deltaMv;
    float minimumAmplitude, targetAmplitude; /* threshold and current acceptance level */
    uint32_t sequence, t_request, t_write, t_stable, settleTicks;
} KS_OLA_Debug;

/* Live Expressions: enable=1 previews new frames until the first command.
 * Command 1 = whole turn, 2 = flagged weak marks, 3 = cancel, 4 = gate edit (new confirmation required). Enable=0 always releases control.
 * A completed run stays visible until the next start or a disable/enable cycle. */
extern volatile uint8_t g_byOLA_Enable, g_byOLA_Command;
extern volatile KS_OLA_Debug g_stOLA_Debug[2];
void KS_OLA_Init(void);
/* Query before processing a new turn. Only active coarse adjustment needs this. */
uint8_t KS_OLA_NeedsRoundBaseline(void);
/* 800 display points already have bipolar conversion. Only zoom needs raw 4000. */
KS_OLA_RoundStats KS_OLA_ScanRound(const uint8_t *samples, uint16_t length,
                                   uint8_t bipolar, uint8_t displayInverted);
void KS_OLA_InputRound(const KS_OLA_RoundInput *input);
void KS_OLA_InputFine(const KS_OLA_FineInput *input);
void KS_OLA_Process(const KS_OLA_ControlInput *input, KS_OLA_ControlOutput *output);
void KS_OLA_DacNotify(const KS_OLA_DacEvent *event);
/* F4/H5 glue: callbacks borrow existing business data. No HAL needed for host tests. */
#if defined(USE_HAL_DRIVER) || defined(KS_OLA_ADAPTER_TEST)
#include "calcerr.h"
struct tagVisuCommData;
void KS_OLA_BindClock(const volatile uint32_t *ticks);
void KS_OLA_RequestBaseline(uint8_t *refresh);
void KS_OLA_OnRoundChannel(const StGlobalParam *p, unsigned id, unsigned rgb,
                           uint8_t fresh, const uint8_t *raw, const uint8_t *display);
void KS_OLA_OnRoundReady(const StGlobalParam *p);
void KS_OLA_OnRegistration(const StGlobalParam *p, const StCalcParam_Out *result,
                           const uint16_t *t1, const uint16_t *t2, unsigned gate1, unsigned gate2,
                           int fineFlag, int calculated, float minimumAmplitude);
void KS_OLA_Run(uint8_t online, StGlobalParam *p, uint8_t useV2, volatile uint16_t *period,
                volatile uint16_t *stable, volatile uint32_t *elapsed);
void KS_OLA_OnDac(uint8_t channel, uint8_t action, uint16_t code, int16_t result);
void KS_OLA_OnHmi(uint8_t write, const StGlobalParam *p, struct tagVisuCommData *hmi);
uint8_t KS_OLA_PauseFusion(uint8_t single);
#endif
#ifdef __cplusplus
}
#endif
#else
/* No samples, state, clock or 485 traffic when disabled. Keep the original controller. */
#define KS_OLA_BindClock(...)      ((void)0)
#define KS_OLA_RequestBaseline(...) ((void)0)
#define KS_OLA_OnRoundChannel(...) ((void)0)
#define KS_OLA_OnRoundReady(...)   ((void)0)
#define KS_OLA_OnRegistration(...) ((void)0)
#define KS_OLA_OnDac(...)          ((void)0)
#define KS_OLA_OnHmi(...)          ((void)0)
#define KS_OLA_PauseFusion(single) (single)
#define KS_OLA_Run(online,p,v2,period,stable,elapsed) do { \
    if (online) KS_AutoFocusCtl_MoonPro(1,p,period,stable,elapsed); \
} while (0)
#endif
#endif
