/* 偏移与光源联合自调。主循环串行调用，末尾集中适配 ARM，不持有采样指针。
 * 输入电压 V，辨识和限幅 mV，时间戳单位 10 ms。调试命令见同名头文件。 */
#include "KS_FB_OffsetLightAuto.h"
#if KS_USE_OFFSET_LIGHT_AUTO
#include <string.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

/* 首版调试参数，实际光源允许范围、噪声与等待时间需按设备标定。 */
enum {
    OFFSET_MIN = 1, OFFSET_MAX = 5000, LIGHT_MIN = 0, LIGHT_MAX = 5000,
    ROUND_POINTS = 800, ROUND_FULL = 255, ROUND_MARGIN = 64, ROUND_AMP = 128,
    ROUND_EDGE = 2, DROWN_SPAN = 30, ROUND_MAX_MV = 120, RESTORE_MV = 100,
    ROUND_SEARCH_MV = 350, ROUND_DIM_MAX_MV = 350, ROUND_FAR = 16,
    FULL = 65532, RAIL = 64, MARGIN = 1024, MIN_MARK = 512,
    WEAK_LIMIT = 2500, AIM = 3000,
    RECOVERY_MV = 10, PROBE = 15, MAX_STEP = 120, MIN_RESPONSE = 48,
    ROUND_FRAMES = 2, FINE_FRAMES = 3, ROUND_NOISE = 3, FINE_NOISE = 384,
    WAIT_MIN = 10, OBSERVE = 4, DAC_TIMEOUT = 50, FRAME_TIMEOUT = 1000,
    STABLE_TIMEOUT = 3000, RUN_TIMEOUT = 18000, MAX_STEPS = 30, ROUND_MAX_STEPS = 40,
    MAX_RETRY = 3, MAX_STALL = 5
};
enum { CLIP_B = 1, CLIP_P = 2 };
volatile uint8_t g_byOLA_Enable, g_byOLA_Command;
volatile KS_OLA_Debug g_stOLA_Debug[2];

typedef struct {
    KS_OLA_Debug d;
    uint32_t started, lastFrame, windowStart, waitingSince;
    uint16_t minB, maxB, minP, maxP, beforeB, beforeP, code;
    int16_t left, right, target;
    uint8_t discard, seen, inRange, previousClip, clip, stall, mismatch, badShape;
    uint8_t independent, returning, probing, wholeRail;
} KS_OLA_ChannelContext;
static KS_OLA_ChannelContext s_stChannel[2];

static int limit(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }
static int magnitude(int x) { return x < 0 ? -x : x; }
static float absolute(float x) { return x < 0 ? -x : x; }
static int mv(float v) { return v >= 0 && v <= 5 ? (int)(v*1000.0f + 0.5f) : -1; }

void KS_OLA_Init(void)
{
    g_byOLA_Enable = g_byOLA_Command = 0;
    memset(s_stChannel, 0, sizeof s_stChannel);
    for (int i=0; i<2; ++i) g_stOLA_Debug[i] = s_stChannel[i].d;
}

uint8_t KS_OLA_NeedsRoundBaseline(void)
{
    if (!g_byOLA_Enable) return 0;
    for (int i=0; i<2; ++i) {
        const KS_OLA_Debug *d=&s_stChannel[i].d;
        if (d->active && d->mode==OLA_COARSE) return 1;
    }
    return 0;
}

static void stop(KS_OLA_ChannelContext *c, KS_OLA_Error error)
{
    c->d.active = 0;
    if (c->d.restoring) {
        c->d.restoreError=error;
        c->d.restoring=0;
    } else c->d.error = error;
    c->d.state = error ? OLA_ERROR : OLA_DONE;
    c->d.action = OLA_NONE;
}

/* 仅算法失败时尝试回退。人工接管、切换目标、断链、写异常直接停止。 */
static void fail(KS_OLA_ChannelContext *c, KS_OLA_Error error)
{
    KS_OLA_Debug *d=&c->d;
    if (!d->bestValid || d->restoring || !d->steps || !d->active) {
        stop(c,error);
        return;
    }
    d->error=error;
    d->restoring=1;
    d->state=OLA_RESTORE;
}

/* 不依赖波门极性。正向只检查基线下方，反向只检查基线上方。 */
static int roundMargin(int base, int peak)
{
    return peak < base ? ROUND_FULL-base : base;
}

/* 快速二分只用于整圈和独立基线都贴同一边的情况。部分可见时保留小步限幅。 */
static int pinned(const KS_OLA_Debug *d)
{
    return (d->roundLow==ROUND_POINTS && d->base<ROUND_EDGE) ||
           (d->roundHigh==ROUND_POINTS && d->base>ROUND_FULL-ROUND_EDGE);
}

/* 只比较有效实测点，评分越小越好。相同评分保留先前的值。 */
static void rememberBest(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int score;
    if (d->mode==OLA_COARSE) {
        score=limit(ROUND_MARGIN-roundMargin(d->base,d->peak),0,ROUND_MARGIN)
             +limit(ROUND_AMP-d->amplitude,0,ROUND_AMP);
        if (c->clip) score+=512;
        if (c->wholeRail) score+=512;
    } else {
        score=limit(WEAK_LIMIT+1-d->amplitude,0,WEAK_LIMIT+1);
        if (c->clip) score+=4096;
    }
    if (!d->bestValid || score<d->bestScore) {
        d->bestValid=1;
        d->bestScore=score;
        d->bestMv[0]=d->currentMv[0];
        d->bestMv[1]=d->currentMv[1];
    }
}

static int gateOK(const KS_OLA_Selection *s);

static int acceptFrame(KS_OLA_ChannelContext *c, uint32_t seq, uint32_t now)
{
    KS_OLA_Debug *d = &c->d;
    if ((d->state != OLA_SAMPLE && d->state != OLA_WAIT_STABLE) ||
        (c->seen && (int32_t)(seq - d->sequence) <= 0)) return 0;
    c->seen = 1;
    d->sequence = seq;
    c->lastFrame = now;
    if (c->discard) { c->discard = 0; return 0; }
    return d->state == OLA_SAMPLE || now - d->t_write >= WAIT_MIN;
}

/* 每一个验收帧都检查目标。稳定但偏离目标时也需进入控制器。 */
static void measure(KS_OLA_ChannelContext *c, uint32_t now, int b, int p, int clip)
{
    KS_OLA_Debug *d = &c->d;
    int fine = d->mode == OLA_FINE;
    int noise = fine ? FINE_NOISE : ROUND_NOISE;
    int frames=fine ? FINE_FRAMES : ROUND_FRAMES;
    int amplitude = fine ? p-b : magnitude(p-b);
    int ok = !clip && (fine ? d->fineAmplitude>WEAK_LIMIT
                           : roundMargin(b,p)>=ROUND_MARGIN && amplitude>=ROUND_AMP);
    d->base = b;
    d->peak = p;
    d->amplitude = amplitude;
    d->clipLow = (clip & CLIP_B) != 0;
    d->clipHigh = (clip & CLIP_P) != 0;
    if (!d->mode) return; /* 只观察，不累计验收帧，不进入控制状态。 */
    /* 粗调偏差明显时一圈即可决定下一步。接近目标、验收、回退仍等两圈。 */
    if (!fine && !ok && !d->restoring &&
        (pinned(d) || clip==(CLIP_B|CLIP_P) ||
         ROUND_MARGIN-roundMargin(b,p)>=ROUND_FAR || ROUND_AMP-amplitude>=ROUND_FAR))
        frames=1;
    if (!d->stableCount || c->clip != clip || c->inRange != ok ||
        b > c->minB+noise || b+noise < c->maxB ||
        p > c->minP+noise || p+noise < c->maxP) {
        c->windowStart = now;
        c->minB = c->maxB = b;
        c->minP = c->maxP = p;
        c->clip = clip;
        c->inRange = ok;
        d->stableCount = 0;
    }
    if (b < c->minB) c->minB = b;
    if (b > c->maxB) c->maxB = b;
    if (p < c->minP) c->minP = p;
    if (p > c->maxP) c->maxP = p;
    if (d->stableCount < frames) ++d->stableCount;
    if (d->stableCount == frames && (!fine || now-c->windowStart >= OBSERVE)) {
        d->t_stable = now;
        d->settleTicks = d->steps ? now - d->t_write : 0;
        if (d->restoring) d->state=OLA_RESTORE;
        else {
            rememberBest(c);
            d->state = d->steps ? OLA_VERIFY : OLA_CHECK;
        }
    }
}

/* 显示抽点已完成双极性转换，非 Pro 机型还需撤销显示反色。
 * 横向放大时仅有局部显示数据，改从整圈原始采样读取 0,5,...,3995。 */
KS_OLA_RoundStats KS_OLA_ScanRound(const uint8_t *samples, uint16_t length,
                                   uint8_t bipolar, uint8_t displayInverted)
{
    KS_OLA_RoundStats stats={0};
    if (!samples || (length!=ROUND_POINTS && length!=5*ROUND_POINTS)) return stats;
    unsigned stride=length/ROUND_POINTS;
    unsigned mask=stride==1 ? (displayInverted ? 255u : 0u) : (bipolar ? 128u : 0u);
    stats.min=ROUND_FULL;
    for (unsigned j=0; j<ROUND_POINTS; ++j) {
        uint8_t x=samples[j*stride]^mask;
        if (x<stats.min) stats.min=x;
        if (x>stats.max) stats.max=x;
        if (x<ROUND_EDGE) ++stats.low;
        if (x>ROUND_FULL-ROUND_EDGE) ++stats.high;
    }
    stats.valid=1;
    return stats;
}

void KS_OLA_InputRound(const KS_OLA_RoundInput *in)
{
    if (!g_byOLA_Enable || !in) return;
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_ChannelContext *c = &s_stChannel[ch];
        KS_OLA_Debug *d = &c->d;
        if ((!d->active && d->mode) || (d->mode == OLA_COARSE && !acceptFrame(c,in->sequence,in->now))) continue;
        const KS_OLA_RoundStats *stats=&in->stats[ch];
        if (!stats->valid) { stop(c,OLA_BAD_INPUT); continue; }
        /* 无新基线的圈可用于丢弃混合采样，不能参与粗调决策或稳定计数。 */
        if (d->mode==OLA_COARSE && !in->baselineFresh) continue;
        int low=stats->low, high=stats->high, lo=stats->min, hi=stats->max;
        if (in->baselineFresh) d->roundBase=in->baseline[ch];
        d->roundLow=low; d->roundHigh=high;
        d->roundMin=lo; d->roundMax=hi; d->roundHeight=hi-lo;
        c->wholeRail=(hi-lo<DROWN_SPAN && (low>=ROUND_POINTS*95/100 || high>=ROUND_POINTS*95/100));
        if (d->mode != OLA_COARSE) continue;
        d->rawMin=lo; d->rawMax=hi;
        d->lowCount=low; d->highCount=high;
        /* 正反色标共存时，峰谷总跨度只用于观察，不能当作单个色标的幅值。 */
        int b=d->roundBase;
        int peak=(b-lo > hi-b) ? lo : hi;
        measure(c,in->now,b,peak,(low ? CLIP_B : 0) | (high ? CLIP_P : 0));
    }
}

static int point(const uint16_t *raw, int k, int reverse)
{
    int x = raw[k] & 0xfffcU;
    return reverse ? FULL-x : x;
}

/* 误差链已完成双极性转换、基线校正、滤波和正反极性幅值计算。
 * 模型统一使用向上的色标，只有基线需要按极性翻转。验收使用原浮点幅值。 */
static void fineFrame(KS_OLA_ChannelContext *c, const uint16_t *raw, uint32_t now,
                      float baseline, float amplitude)
{
    KS_OLA_Debug *d=&c->d;
    int n=d->selection.width, edge=n/16, rev=d->selection.reverse;
    int left=0,right=0,lo=FULL,hi=0,low=0,high=0,run=0,maxRun=0;
    d->fineBase=baseline;
    d->fineAmplitude=amplitude;
    if (!(baseline>=0 && baseline<=FULL && amplitude>=-FULL && amplitude<=FULL)) {
        stop(c,OLA_BAD_INPUT);
        return;
    }
    float normalized=rev ? FULL-baseline : baseline;
    int b=(int)(normalized+0.5f);
    int peak=limit((int)(normalized+amplitude+0.5f),b,FULL);
    for (int k=0; k<n; ++k) {
        int x=point(raw,k,rev);
        if (x<lo) lo=x;
        if (x>hi) hi=x;
        if (x<=RAIL) ++low;
        if (x>=FULL-RAIL) { ++high; ++run; } else run=0;
        if (run>maxRun) maxRun=run;
        if (k<edge) left+=x;
        if (k>=n-edge) right+=x;
    }
    d->rawMin=rev ? FULL-hi : lo;
    d->rawMax=rev ? FULL-lo : hi;
    d->lowCount=rev ? high : low;
    d->highCount=rev ? low : high;
    left/=edge; right/=edge;
    d->base=b; d->peak=peak; d->amplitude=peak>b ? peak-b : 0;
    d->width=0;
    d->clipLow=(lo<=RAIL && low>=edge/2);
    d->clipHigh=(maxRun>=2);
    if (amplitude<MIN_MARK) {
        fail(c,c->wholeRail ? OLA_NEED_COARSE : OLA_NO_MARK);
        return;
    }
    /* 人工确认后忽略孤立的短噪声段，近邻缺口合并。多个有效段、跨门
     * 或两端背景不一致时暂停调整，连续三帧都异常才判错。 */
    int half=(peak+b)/2, first=-1, last=-1, segments=0;
    for (int k=0; k<n;) {
        if (point(raw,k,rev)<half) { ++k; continue; }
        int begin=k;
        while (k<n && point(raw,k,rev)>=half) ++k;
        if (k-begin<3) continue;
        if (first<0) first=begin;
        if (last<0 || begin-last>3) ++segments;
        last=k-1;
    }
    if (segments!=1 || first<edge || last>=n-edge ||
        magnitude(left-right) > (peak-b)/4+FINE_NOISE) {
        d->stableCount=0;
        if (++c->badShape>=FINE_FRAMES) fail(c,OLA_BAD_GATE);
        return;
    }
    c->badShape=0;
    d->width=last-first+1;
    int clip = (b<=RAIL || low>=edge/2 ? CLIP_B : 0) |
               (maxRun>=2 || peak>=FULL-RAIL ? CLIP_P : 0);
    measure(c,now,b,peak,clip);
}

void KS_OLA_InputFine(const KS_OLA_FineInput *in)
{
    if (!g_byOLA_Enable || !in) return;
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_ChannelContext *c=&s_stChannel[ch];
        KS_OLA_Selection *s=&c->d.selection;
        if (!c->d.mode) {
            if (!gateOK(s)) continue;
            c->d.error=OLA_OK;
            c->d.sequence=in->sequence;
        } else if (c->d.mode!=OLA_FINE || !acceptFrame(c,in->sequence,in->now)) continue;
        if (!in->samples[ch] || in->length!=s->total || in->gate[ch]!=s->gate) {
            stop(c,OLA_BAD_GATE);
            continue;
        }
        fineFrame(c,in->samples[ch]+s->gate*s->width,in->now,in->baseline[ch],in->amplitude[ch]);
        if (!c->d.mode) c->d.state=OLA_IDLE;
    }
}

/* 仅粗调双端同时饱和时的主动减光可使用大步长，回退始终小步执行。 */
static int saturatedDimming(const KS_OLA_ChannelContext *c, int action, int delta)
{
    return c->clip==(CLIP_B|CLIP_P) && action==OLA_LIGHT && delta<0 && !c->d.restoring;
}

/* 每次只允许一个执行量变化。保留动作前工作点以测量实际响应。 */
static void schedule(KS_OLA_ChannelContext *c, int action, int delta)
{
    KS_OLA_Debug *d=&c->d;
    int v=d->currentMv[action-1];
    int next=action==OLA_OFFSET ? limit(v+delta,OFFSET_MIN,OFFSET_MAX)
                                : limit(v+delta,LIGHT_MIN,LIGHT_MAX);
    if (d->restoring) next=d->bestMv[action-1];
    if (d->restoring || d->mode==OLA_COARSE) {
        int cap=d->restoring ? RESTORE_MV : ROUND_MAX_MV;
        if (action==OLA_OFFSET && !d->restoring && pinned(d)) cap=ROUND_SEARCH_MV;
        else if (saturatedDimming(c,action,next-v)) cap=ROUND_DIM_MAX_MV;
        next=v+limit(next-v,-cap,cap);
    }
    if (next==v) { fail(c,OLA_LIMIT); return; }
    int maxSteps=d->mode==OLA_COARSE ? ROUND_MAX_STEPS : MAX_STEPS;
    if (!d->restoring && d->steps>=maxSteps) { fail(c,OLA_NOT_CONVERGED); return; }
    c->beforeB=d->base; c->beforeP=d->peak;
    c->previousClip=c->clip;
    c->target=next;
    d->deltaMv=next-v;
    d->action=action;
    d->state=OLA_APPLY;
}

/* 一次只恢复一个量，减光优先，增光放在偏移复原后。每次仍等待新帧。 */
static void restore(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int du=d->bestMv[0]-d->currentMv[0], dv=d->bestMv[1]-d->currentMv[1];
    if (dv<0 || (!du && dv)) schedule(c,OLA_LIGHT,dv);
    else if (du) schedule(c,OLA_OFFSET,du);
    else {
        d->restored=1;
        d->restoring=0;
        stop(c,d->error);
    }
}

/* 只补不足的余量。正向保留下侧 64 码，反向保留上侧 64 码。
 * [lower,upper] 是保持所有观测点不贴边且主色标有足够空间的平移范围。 */
static void coarse(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int b=d->base, v=d->currentMv[1], u=d->currentMv[0];
    int lower=ROUND_EDGE-d->roundMin, upper=ROUND_FULL-ROUND_EDGE-d->roundMax;
    if (d->peak<b) {
        if (lower<ROUND_EDGE+ROUND_AMP-b) lower=ROUND_EDGE+ROUND_AMP-b;
        if (upper>ROUND_FULL-ROUND_MARGIN-b) upper=ROUND_FULL-ROUND_MARGIN-b;
    } else {
        if (lower<ROUND_MARGIN-b) lower=ROUND_MARGIN-b;
        if (upper>ROUND_FULL-ROUND_EDGE-ROUND_AMP-b) upper=ROUND_FULL-ROUND_EDGE-ROUND_AMP-b;
    }

    /* 已到偏移限位且峰端仍截断时，减光仍可能恢复完整色标。 */
    int peakBlocked=(u<=OFFSET_MIN && d->clipHigh && d->peak>b) ||
                    (u>=OFFSET_MAX && d->clipLow && d->peak<b);
    if (c->wholeRail || (!peakBlocked && lower<=upper && (lower>0 || upper<0))) {
        int shift=c->wholeRail ? (d->roundLow>d->roundHigh ? ROUND_FULL : -ROUND_FULL)
                               : (lower>0 ? lower : upper);
        /* 小误差小步修正。保留已排除的电压区间，仅跨过可行区时缩小步长。 */
        int gap=magnitude(shift);
        /* 贴边时实际越界深度未知。弱标后续增光还会挤占基线余量。 */
        if (c->clip) gap=ROUND_FULL;
        else if (d->amplitude<ROUND_AMP) gap+=limit(ROUND_AMP-d->amplitude,0,32)/2;
        int stepMv=gap<=2 ? 10 : gap<=8 ? 30 : gap<=20 ? 60 : ROUND_MAX_MV;
        if (shift>0) c->left=u+1;
        else c->right=u-1;
        if (c->left>c->right) { fail(c,OLA_LIMIT); return; }
        int goal=limit(u+(shift>0 ? stepMv : -stepMv),OFFSET_MIN,OFFSET_MAX);
        /* 排除当前电压后取剩余区间中点，实际下发仍由 schedule 限幅。 */
        if (pinned(d) || goal<c->left || goal>c->right) goal=(c->left+c->right)/2;
        schedule(c,OLA_OFFSET,goal-u);
        return;
    }

    /* 无法平移容纳时才减光。幅值不足才增光，够用即停。 */
    int pct;
    if (peakBlocked || lower>upper) pct=(peakBlocked || lower-upper>20) ? -12 : -6;
    else if (d->amplitude<ROUND_AMP) {
        int missing=ROUND_AMP-d->amplitude;
        pct=missing<=8 ? 2 : missing<=32 ? 6 : 12;
    } else { stop(c,OLA_OK); return; }
    int amount=(v*magnitude(pct)+50)/100;
    if (!amount) amount=v ? 1 : RECOVERY_MV;
    schedule(c,OLA_LIGHT,pct>0 ? amount : -amount);
}

static void recover(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int u=d->currentMv[0], b=d->base, rev=d->selection.reverse;
    if (d->mode==OLA_COARSE) { coarse(c); return; }
    d->modelMask=0;
    c->returning=c->independent=c->probing=0;
    int shift=0;
    if (c->clip==CLIP_P && b>2*MARGIN) shift=-RECOVERY_MV;
    if (c->clip==CLIP_B && d->peak<FULL-2*MARGIN) shift=RECOVERY_MV;
    if (rev) shift=-shift;
    if (shift && u+shift>=OFFSET_MIN && u+shift<=OFFSET_MAX) schedule(c,OLA_OFFSET,shift);
    else schedule(c,OLA_LIGHT,-RECOVERY_MV);
}

static void identify(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int up=FULL-d->peak, down=d->base;
    int sign=d->selection.reverse ? -1 : 1;
    int action=d->state==OLA_IDENTIFY_LIGHT ? OLA_LIGHT : OLA_OFFSET;
    int delta;
    if (action==OLA_LIGHT) {
        if (d->currentMv[1]>=LIGHT_MAX) { fail(c,OLA_LIMIT); return; }
        delta=PROBE;
    } else delta=sign*(up>down ? PROBE : -PROBE);
    /* 微弱响应只允许有限次加大试探，方向始终由当前余量决定。 */
    delta*=1+c->stall;
    int v=d->currentMv[action-1];
    if ((delta<0 && v<=(action==OLA_LIGHT ? LIGHT_MIN : OFFSET_MIN)) ||
        (delta>0 && v>=(action==OLA_LIGHT ? LIGHT_MAX : OFFSET_MAX))) delta=-delta;
    c->probing=1;
    schedule(c,action,delta);
}

static void reidentify(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    d->modelMask=0;
    if (++d->retries>=MAX_RETRY) { fail(c,OLA_BAD_MODEL); return; }
    c->independent=1;
    c->mismatch=0;
    d->state=OLA_IDENTIFY_OFFSET;
}

static void buildModel(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int offset=d->action==OLA_OFFSET;
    int db=d->base-c->beforeB, dp=d->peak-c->beforeP;
    float x=(float)db/d->deltaMv, y=(float)dp/d->deltaMv;
    int sign=d->selection.reverse ? -1 : 1;
    int valid=offset ? (x*sign>0 && y*sign>0) : (x<0 && y>0);
    if (magnitude(db)+magnitude(dp)<MIN_RESPONSE) {
        if (c->stall>=MAX_RETRY) fail(c,OLA_NO_RESPONSE);
        else d->state=offset ? OLA_IDENTIFY_OFFSET : OLA_IDENTIFY_LIGHT;
        return;
    }
    if (!valid) {
        reidentify(c);
        return;
    }
    if (!c->probing) {
        float eb=absolute(db-(offset ? d->a : -d->b)*d->deltaMv);
        float ep=absolute(dp-(offset ? d->c : d->d)*d->deltaMv);
        if (eb+ep>FINE_NOISE+(magnitude(db)+magnitude(dp))*0.5f) {
            if (++c->mismatch>=2) { reidentify(c); return; }
        } else c->mismatch=0;
    }
    if (offset) { d->a=x; d->c=y; }
    else { d->b=-x; d->d=y; }
    d->modelMask |= d->action;
    if (c->independent && c->probing) {
        /* 独立重辨识：两次试调各自返回同一参考点。 */
        c->returning=1;
        schedule(c,d->action,-d->deltaMv);
        return;
    }
    d->state=OLA_CHECK;
}

static int step(float v)
{
    if (v>MAX_STEP) return MAX_STEP;
    if (v<-MAX_STEP) return -MAX_STEP;
    return (int)(v+(v<0 ? -0.5f : 0.5f));
}

static void calculate(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    /* 已超过门槛的完整波形在 CHECK 提前结束。3000 仅用于增强量的计算。 */
    float dv=(AIM-d->fineAmplitude)/(d->b+d->d);
    float b=d->base-d->b*dv;
    float p=d->peak+d->d*dv;
    d->planLightMv=dv;
    d->planOffsetMv=0;
    c->probing=c->independent=0;
    if (b>=MARGIN && p<=FULL-MARGIN) {
        int delta=step(dv);
        schedule(c,OLA_LIGHT,delta ? delta : 1);
        return;
    }
    if (!(d->modelMask & OLA_OFFSET)) { d->state=OLA_IDENTIFY_OFFSET; return; }
    float det=d->a*d->d+d->b*d->c;
    float norm=(absolute(d->a)+absolute(d->c))*(d->b+d->d);
    if (absolute(det)<=0.02f*norm) { reidentify(c); return; }
    /* 将目标端点移入安全区，两端都留出量化余量。 */
    int targetB=limit((int)b,2*MARGIN,FULL-2*MARGIN-AIM);
    float eb=(float)(targetB-d->base), ep=(float)(targetB+AIM-d->peak);
    d->planOffsetMv=(d->d*eb+d->b*ep)/det;
    d->planLightMv=(d->a*ep-d->c*eb)/det;
    /* 比较两个中间落点。越界就同比缩小，执行一步后重新实测。 */
    int best=OLA_NONE, delta=0;
    float score=-1;
    for (float scale=1; scale>=1.0f/128; scale*=0.5f) {
        for (int k=0; k<2; ++k) {
            int v=d->currentMv[k];
            float request=k ? d->planLightMv : d->planOffsetMv;
            float other=k ? d->planOffsetMv : d->planLightMv;
            /* 另一轴尚有整步时，忽略半步舍入产生的来回 1 mV。 */
            if (absolute(request)<1.0f && absolute(other)>=1.0f) continue;
            int du=step(request*scale);
            du=limit(v+du,k ? LIGHT_MIN : OFFSET_MIN,k ? LIGHT_MAX : OFFSET_MAX)-v;
            if (!du) continue;
            float b=d->base+(k ? -d->b : d->a)*du;
            float p=d->peak+(k ? d->d : d->c)*du;
            float room=b<FULL-p ? b : FULL-p;
            if (room>=MARGIN && p>b+MIN_MARK && room>score) {
                best=k+1; delta=du; score=room;
            }
        }
        if (best) { schedule(c,best,delta); return; }
    }
    fail(c,OLA_LIMIT);
}

static void verify(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    d->state=OLA_CHECK;
    if (c->inRange) return;
    if (d->mode==OLA_COARSE) {
        /* 可测区内偏移方向明显相反时停止，防止继续把基线推向边界。 */
        int drift=d->base-c->beforeB;
        if (d->action==OLA_OFFSET && magnitude(drift)>ROUND_NOISE && drift*d->deltaMv<0) {
            fail(c,OLA_BAD_MODEL);
            return;
        }
        /* 双端饱和时减光后仍可能量到 0/255，无法用端点判断无响应。
         * 只要有一端脱离饱和就恢复原判据。次数、时限和电压保护始终有效。 */
        if (!c->wholeRail && !saturatedDimming(c,d->action,d->deltaMv) &&
            d->base==c->beforeB && d->peak==c->beforeP) {
            if (++c->stall>=MAX_STALL) fail(c,OLA_NO_RESPONSE);
        } else c->stall=0;
        return;
    }
    int amount=magnitude(d->base-c->beforeB)+magnitude(d->peak-c->beforeP);
    if (amount<MIN_RESPONSE) {
        if (++c->stall>=MAX_STALL) { fail(c,OLA_NO_RESPONSE); return; }
    } else c->stall=0;
    if (c->clip || c->previousClip) return;
    if (c->returning) { c->returning=0; return; }
    d->state=OLA_BUILD_MODEL;
}

static void advance(KS_OLA_ChannelContext *c, uint32_t now, KS_OLA_ControlOutput *out, int ch)
{
    KS_OLA_Debug *d=&c->d;
    if (!d->restoring && d->state!=OLA_WAIT_APPLY && now-c->started>=RUN_TIMEOUT) { fail(c,OLA_NOT_CONVERGED); return; }
    switch (d->state) {
    case OLA_INIT:
        c->waitingSince=c->lastFrame=now;
        d->state=OLA_SAMPLE;
        break;
    case OLA_SAMPLE:
    case OLA_WAIT_STABLE:
        if (now-c->lastFrame>=FRAME_TIMEOUT) fail(c,OLA_FRAME_TIMEOUT);
        else if (now-c->waitingSince>=STABLE_TIMEOUT) fail(c,OLA_UNSTABLE);
        break;
    case OLA_CHECK:
        if (c->inRange) stop(c,OLA_OK);
        else if (d->mode==OLA_COARSE || c->clip) d->state=OLA_RECOVER;
        else if (d->modelMask & OLA_LIGHT) d->state=OLA_CALCULATE;
        else if (!d->modelMask && (d->base<2*MARGIN || d->peak>FULL-2*MARGIN))
            d->state=OLA_IDENTIFY_OFFSET;
        else d->state=OLA_IDENTIFY_LIGHT;
        break;
    case OLA_RECOVER: recover(c); break;
    case OLA_IDENTIFY_LIGHT:
    case OLA_IDENTIFY_OFFSET: identify(c); break;
    case OLA_BUILD_MODEL: buildModel(c); break;
    case OLA_CALCULATE: calculate(c); break;
    case OLA_APPLY:
        out->action[ch]=d->action;
        out->volts[ch]=c->target/1000.0f;
        c->code=(uint16_t)(out->volts[ch]*(65535.0f/5.0f));
        //Yang.zj 2026.12.21.154911 新款月光宝盒PRO极性处理
        if (d->action==OLA_OFFSET && d->selection.offsetMirror)
            c->code=(uint16_t)(65535u-c->code);
        d->t_request=now;
        d->state=OLA_WAIT_APPLY;
        break;
    case OLA_WAIT_APPLY:
        if (now-d->t_request>=DAC_TIMEOUT) stop(c,OLA_DAC_TIMEOUT);
        break;
    case OLA_VERIFY: verify(c); break;
    case OLA_RESTORE: restore(c); break;
    default: stop(c,OLA_BAD_INPUT); break;
    }
}

/* 通知仅代表驱动已调用，模拟输出的响应由后续新帧确认。 */
void KS_OLA_DacNotify(const KS_OLA_DacEvent *e)
{
    if (!e || e->channel>=2) return;
    KS_OLA_ChannelContext *c=&s_stChannel[e->channel];
    KS_OLA_Debug *d=&c->d;
    if (d->state!=OLA_WAIT_APPLY || e->action!=d->action) return;
    if (!e->success || e->code!=c->code) stop(c,OLA_DAC_ERROR);
    else {
        d->currentMv[d->action-1]=d->appliedMv=c->target;
        if (d->mode==OLA_COARSE && d->action==OLA_LIGHT) {
            c->left=OFFSET_MIN;
            c->right=OFFSET_MAX;
        }
        ++d->steps;
        d->t_write=c->waitingSince=c->lastFrame=e->now;
        d->settleTicks=d->t_stable=0;
        c->discard=1;
        d->stableCount=0;
        d->state=OLA_WAIT_STABLE;
    }
    g_stOLA_Debug[e->channel]=*d;
}

static int gateOK(const KS_OLA_Selection *s)
{
    return s->gateCount>=1 && s->gateCount<=2 && s->gate<s->gateCount &&
           s->width>=32 && s->total==s->width*s->gateCount;
}

/* 移门终止整个任务，包括等待写入和回退。新任务必须有新的启动命令。 */
static int gateMoved(const KS_OLA_ControlInput *in)
{
    for (int i=0;i<2;++i) {
        const KS_OLA_Debug *d=&s_stChannel[i].d;
        const KS_OLA_Selection *a=&d->selection, *b=&in->selection[i];
        if (d->mode==OLA_FINE && (a->start!=b->start || a->secondStart!=b->secondStart ||
                                 a->width!=b->width)) return 1;
    }
    return 0;
}

static void releaseGate(void)
{
    for (int i=0;i<2;++i) {
        KS_OLA_ChannelContext *c=&s_stChannel[i];
        KS_OLA_Debug *d=&c->d;
        uint8_t mode=d->mode;
        int16_t u=d->currentMv[0],v=d->currentMv[1];
        memset(c,0,sizeof *c);
        d->state=OLA_GATE_EDITED;
        d->mode=mode;
        d->currentMv[0]=u;
        d->currentMv[1]=v;
        g_stOLA_Debug[i]=*d;
    }
}

void KS_OLA_Process(const KS_OLA_ControlInput *in, KS_OLA_ControlOutput *out)
{
    if (!out) return;
    memset(out,0,sizeof *out);
    if (!in) return;
    uint8_t cmd=g_byOLA_Command, enabled=g_byOLA_Enable;
    if (cmd) g_byOLA_Command=0;
    int busy=s_stChannel[0].d.active || s_stChannel[1].d.active;
    if (enabled && (busy || g_stOLA_Debug[0].active || g_stOLA_Debug[1].active) &&
        (cmd==OLA_GATE_EDIT || (cmd!=OLA_CANCEL && in->online && gateMoved(in)))) {
        releaseGate();
        return;
    }
    int start=enabled && !busy && (cmd==OLA_COARSE || cmd==OLA_FINE);
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_ChannelContext *c=&s_stChannel[ch];
        KS_OLA_Debug *d=&c->d;
        const KS_OLA_Selection *s=&in->selection[ch];
        uint8_t small=(in->smallSignalMask>>ch)&1u;
        if (!enabled) {
            if (d->active) stop(c,OLA_STOPPED);
            if (d->mode) g_stOLA_Debug[ch]=*d;
            memset(c,0,sizeof *c);
            continue;
        }
        if (!start && !d->active) {
            if (!d->mode && in->online) {
                d->selection=*s;
                d->smallSignal=small;
                d->state=OLA_IDLE;
                if (!gateOK(s)) d->error=OLA_BAD_GATE;
                d->currentMv[0]=mv(in->offset[ch]);
                d->currentMv[1]=mv(in->light[ch]);
                g_stOLA_Debug[ch]=*d;
            } else if (g_stOLA_Debug[ch].active) g_stOLA_Debug[ch]=*d;
            continue;
        }
        int u=mv(in->offset[ch]), v=mv(in->light[ch]);
        if (start) {
            memset(c,0,sizeof *c);
            d->selection=*s;
            d->mode=cmd;
            d->smallSignal=small;
            d->active=1;
            d->state=OLA_INIT;
            c->started=in->now;
            c->left=OFFSET_MIN; c->right=OFFSET_MAX;
            d->initialMv[0]=d->currentMv[0]=u;
            d->initialMv[1]=d->currentMv[1]=v;
        }
        if (start && cmd==OLA_FINE && !small) {
            d->active=0;
            d->state=OLA_SKIPPED;
        }
        else if (cmd==OLA_CANCEL) stop(c,OLA_STOPPED);
        else if (d->mode==OLA_FINE && !small) stop(c,OLA_SELECTION_CHANGED);
        else if (!in->online) stop(c,OLA_LINK_LOST);
        else if (in->legacyBusy) stop(c,OLA_OLD_BUSY);
        else if (u<0 || v<LIGHT_MIN || v>LIGHT_MAX || s->rgb>2) stop(c,OLA_BAD_INPUT);
        else if (d->mode==OLA_FINE && !gateOK(s)) stop(c,OLA_BAD_GATE);
        else if (s->rgb!=d->selection.rgb || s->bipolar!=d->selection.bipolar ||
                 s->device!=d->selection.device ||
                 (d->mode==OLA_FINE && memcmp(s,&d->selection,sizeof *s)!=0))
            stop(c,OLA_SELECTION_CHANGED);
        else if ((u!=d->currentMv[0] && !(d->state==OLA_WAIT_APPLY && d->action==OLA_OFFSET && u==c->target)) ||
                 (v!=d->currentMv[1] && !(d->state==OLA_WAIT_APPLY && d->action==OLA_LIGHT && v==c->target)))
            stop(c,OLA_MANUAL);
        else advance(c,in->now,out,ch);
        out->owned |= d->active;
        g_stOLA_Debug[ch]=*d;
    }
}

#if defined(USE_HAL_DRIVER) || defined(KS_OLA_ADAPTER_TEST)
#include "modbus485.h"
#include "KS_FB_DacOutCtl.h"

/* 工程适配层。仅保存常驻时钟地址及数值快照，不持有采样、通讯或误差结构指针。 */
static struct {
    const volatile uint32_t *ticks;
    KS_OLA_RoundInput round;
    uint32_t fineSeq;
    uint8_t t1Ready, rgb, bipolar, owned, enabled, hmiEnabled, syncOutput, waitRelease;
} port;

static uint32_t now(void) { return *port.ticks; }

void KS_OLA_BindClock(const volatile uint32_t *ticks)
{
    KS_OLA_Init();
    memset(&port,0,sizeof port);
    port.ticks=ticks;
}

void KS_OLA_RequestBaseline(uint8_t *refresh)
{
    if (KS_OLA_NeedsRoundBaseline()) *refresh=1;
}

uint8_t KS_OLA_PauseFusion(uint8_t single)
{
    return single || g_stOLA_Debug[0].active || g_stOLA_Debug[1].active;
}

/* 两拍分别在原地显示滤波前取统计量，基线更新后一次提交。 */
void KS_OLA_OnRoundChannel(const StGlobalParam *p, unsigned id, unsigned rgb,
                           uint8_t fresh, const uint8_t *raw, const uint8_t *display)
{
    if (id==1 || !g_byOLA_Enable) port.t1Ready=0;
    if (!g_byOLA_Enable || (id!=1 && id!=2)) return;
    unsigned bipolar=(p->dwFlag_Ctl>>9)&1u, zoom=(p->uiSomeCtlBit_RW>>3)&1u;
    port.round.stats[id-1]=KS_OLA_ScanRound(rgb<3 && raw ? (zoom ? raw : display) : NULL,
            zoom ? 5*ROUND_POINTS : ROUND_POINTS, bipolar, !p->xFlag_SlaveUseCmm_Pro);
    if (id==1) {
        port.rgb=rgb;
        port.bipolar=bipolar;
        port.t1Ready=1;
        port.round.baselineFresh=fresh;
    } else {
        port.t1Ready=port.t1Ready && port.bipolar==bipolar &&
                     port.rgb==GET_CUR_CHANNEL_RGB(p->bySignalSelect,1) &&
                     rgb==GET_CUR_CHANNEL_RGB(p->bySignalSelect,2);
        port.round.baselineFresh=port.round.baselineFresh && fresh;
    }
}

void KS_OLA_OnRoundReady(const StGlobalParam *p)
{
    if (g_byOLA_Enable && port.t1Ready) {
        port.round.now=now();
        ++port.round.sequence;
        port.round.baseline[0]=(uint8_t)p->fBaseLine_T1_OffsetCtl;
        port.round.baseline[1]=(uint8_t)p->fBaseLine_T2_OffsetCtl;
        KS_OLA_InputRound(&port.round);
    }
    port.t1Ready=0;
}

void KS_OLA_OnRegistration(const StGlobalParam *p, const StCalcParam_Out *result,
                           const uint16_t *t1, const uint16_t *t2, unsigned gate1, unsigned gate2,
                           int fineFlag, int calculated)
{
    if (!g_byOLA_Enable || fineFlag!=1 || calculated<=0) return;
    int n=p->iGateWidthFinePt_Act;
    KS_OLA_FineInput frame={
        .now=now(), .sequence=++port.fineSeq, .samples={t1,t2},
        .length=(n>0 && (unsigned)n<=sizeof p->auiFSDataT1/sizeof(uint16_t)) ? n : 0,
        .gate={gate1<2 ? gate1 : 2, gate2<2 ? gate2 : 2}
    };
    for (int ch=0;ch<2;++ch) {
        if (frame.gate[ch]>=2) continue; /* InputFine 拒绝不匹配的门号 */
        const StSignalParsingGroupDetail *detail=&result->astStSignalParsingGroupDetail[frame.gate[ch]];
        frame.baseline[ch]=detail->alrBase[ch];
        frame.amplitude[ch]=detail->alrSignalEffectiveScope[ch];
    }
    KS_OLA_InputFine(&frame);
}

void KS_OLA_OnDac(uint8_t channel, uint8_t action, uint16_t code, int16_t result)
{
    if (!g_byOLA_Enable) return;
    KS_OLA_DacEvent event={now(),channel,action,result==0,code};
    KS_OLA_DacNotify(&event);
}

static uint8_t controlStep(uint8_t online, StGlobalParam *p, uint8_t useV2)
{
    if (!g_byOLA_Enable && !port.enabled && !g_byOLA_Command) return 0;
    port.enabled=g_byOLA_Enable;
    if (!port.enabled || (g_byOLA_Command && !port.owned)) port.t1Ready=0;
    KS_OLA_ControlInput in = {0};
    KS_OLA_ControlOutput out;
    in.now = now();
    in.online = online;
    in.smallSignalMask = KS_SMALL_SIGNAL_MASK(p->dwFlag_Ctl);
    in.legacyBusy = (p->uiSomeCtlBit_RW & ((1u<<4)|(1u<<9))) != 0;
    in.offset[0] = p->rOffset_T1;
    in.offset[1] = p->rOffset_T2;
    in.light[0] = p->rSource_Light_T1;
    in.light[1] = p->rSource_Light_T2;
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_Selection *s = &in.selection[ch];
        s->device = p->xFlag_SlaveUseCmm_Pro;
        s->rgb = GET_CUR_CHANNEL_RGB(p->bySignalSelect, ch+1);
#if KS_NEW_MOONBOX_PRO
        s->offsetMirror = KS_MOONBOX_PRO_MIRROR_R(p, ch+1);
#endif
        s->bipolar = (p->dwFlag_Ctl >> 9) & 1u;
        s->width = p->iGateWidthFnPt;
        s->total = p->iGateWidthFinePt_Act;
        s->start = p->iGateSa;
        s->gateCount = 1;
        if (p->xFlag_Gate_Double) {
            s->secondStart = p->iGateSaEx;
            s->gateCount = 0;
            if ((p->dwFlag_Sts & ((1u<<12)|(1u<<9))) &&
                (p->byMarkArrangeModal==MARK_ARRANGE_VFOR || p->byMarkArrangeModal==MARK_ARRANGE_VREV)) {
                s->gateCount = 2;
                s->gate = p->byMarkArrangeModal==MARK_ARRANGE_VFOR ? 1-ch : ch;
            }
        }
        /* 第二阶段只使用当前套色链算出的门内特征。V2 未接入，门内基线至少需 250 点。 */
        if (useV2 || p->byArcFineSampleType || s->total<=0 ||
            ((p->dwFlag_Ctl & (1u<<1)) && s->width<250) ||
            (unsigned)s->width > sizeof(((StSignalParsingGroupDetail *)0)->auiFSampData_Filtered[0])/sizeof(uint16_t) ||
            (unsigned)s->total>sizeof p->auiFSDataT1 / sizeof p->auiFSDataT1[0]) s->gateCount=0;
        s->reverse = ((p->dwFlag_Ctl >> ((s->gate ? 11 : 2)+ch)) & 1u) ^ !s->device;
    }
    KS_OLA_Process(&in,&out);
    if (out.action[0]==OLA_OFFSET) p->rOffset_T1=out.volts[0];
    if (out.action[0]==OLA_LIGHT)  p->rSource_Light_T1=out.volts[0];
    if (out.action[1]==OLA_OFFSET) p->rOffset_T2=out.volts[1];
    if (out.action[1]==OLA_LIGHT)  p->rSource_Light_T2=out.volts[1];
    return out.owned;
}

/* 首拍仍让旧控制器走未启动分支清理二分状态，断链也能取消任务。 */
void KS_OLA_Run(uint8_t online, StGlobalParam *p, uint8_t useV2, volatile uint16_t *period,
                volatile uint16_t *stable, volatile uint32_t *elapsed)
{
    uint8_t previous=port.owned;
    port.owned=controlStep(online,p,useV2);
    if (previous && !port.owned) {
        port.syncOutput=1;
        port.waitRelease=1;
    }
    if (!online) return;
    if (previous) {
        *period=0;
        *stable=0;
        *elapsed=0;
    }
    if (!previous || !port.owned)
        KS_AutoFocusCtl_MoonPro(1,p,period,stable,elapsed);
}

static uint16_t KsOlaStatus(uint8_t wasEnabled)
{
	const volatile KS_OLA_Debug *t1 = &g_stOLA_Debug[0], *t2 = &g_stOLA_Debug[1];
	uint8_t cmd = g_byOLA_Command;
	if (!g_byOLA_Enable)
		return 0;
	if (t1->active || t2->active)
		return (t1->active ? t1->mode : t2->mode) == OLA_COARSE ? 1 : 2;
	/* 485 在状态机之前执行。接到新启动命令时立即撤销上一轮的结果。 */
	if (cmd == OLA_COARSE || cmd == OLA_FINE)
		return cmd == OLA_COARSE ? 1 : 2;
	/* 重新使能时，状态机要到本轮通讯之后才清除上次的调试快照。 */
	if (!wasEnabled)
		return 0;
	if (t1->state == OLA_GATE_EDITED || t2->state == OLA_GATE_EDITED) return 8;
	if (t1->state == OLA_ERROR || t2->state == OLA_ERROR)
	{
		for (int ch = 0; ch < 2; ++ch)
		{
			const volatile KS_OLA_Debug *d = &g_stOLA_Debug[ch];
			if (d->error == OLA_STOPPED || d->error == OLA_MANUAL ||
			    d->restoreError == OLA_STOPPED || d->restoreError == OLA_MANUAL)
				return 6;
		}
		return 5;
	}
	if (t1->state == OLA_SKIPPED && t2->state == OLA_SKIPPED)
		return 7;
	if ((t1->state == OLA_DONE || t1->state == OLA_SKIPPED) &&
	    (t2->state == OLA_DONE || t2->state == OLA_SKIPPED))
		return t1->mode == OLA_COARSE ? 3 : 4;
	return 0;
}

/* 仅在当前任务期间和交还控制的首拍保护四个电压字。其他 485 字原样处理。 */
void KS_OLA_OnHmi(uint8_t write, const StGlobalParam *p, struct tagVisuCommData *hmi)
{
    Data_RW *rw=&hmi->data_RW;
    const Data_RW *last=&hmi->data_RW_Bak;
    DynaData_WO_485_Ex *wo=&hmi->dynaData_WO_Ex;
    int active=g_stOLA_Debug[0].active || g_stOLA_Debug[1].active;
    int pending=g_byOLA_Command==OLA_COARSE || g_byOLA_Command==OLA_FINE;
    if (!rw->byOLA_Command) port.waitRelease=0;
    if (write && rw->byAxisId && rw->byOLA_Enable<=1) {
        g_byOLA_Enable=(uint8_t)rw->byOLA_Enable;
        uint16_t cmd=rw->byOLA_Command;
        /* 按钮/拖动事件优先。对实际写入且改变门址的帧作兜底，不比较自动跟踪的位置。 */
        if ((active || pending) && (rw->iGateSa!=last->iGateSa ||
                                   (p->xFlag_Gate_Double && rw->iGateSaEx!=last->iGateSaEx)))
            cmd=OLA_GATE_EDIT;
        if (!g_byOLA_Enable) g_byOLA_Command=0;
        else if (cmd==OLA_GATE_EDIT || cmd==OLA_CANCEL) {
            g_byOLA_Command=(uint8_t)cmd;
            port.waitRelease=1;
        } else if (!active && !port.waitRelease && (cmd==OLA_COARSE || cmd==OLA_FINE) &&
                   g_byOLA_Command==OLA_IDLE_CMD) {
            g_byOLA_Command=(uint8_t)cmd;
            port.waitRelease=1;
        }
    }
    if ((active || port.syncOutput || pending || g_byOLA_Command==OLA_COARSE || g_byOLA_Command==OLA_FINE)
        && write && rw->byAxisId) {
        rw->uiOffset_T1=(uint16_t)mv(p->rOffset_T1);
        rw->uiSource_Light_T1=(uint16_t)mv(p->rSource_Light_T1);
        rw->uiOffset_T2=(uint16_t)mv(p->rOffset_T2);
        rw->uiSource_Light_T2=(uint16_t)mv(p->rSource_Light_T2);
    }
    port.syncOutput=0;
    rw->byOLA_Enable=g_byOLA_Enable;
    rw->byOLA_Command=0;
    wo->byOLA_Status=KsOlaStatus(port.hmiEnabled);
    port.hmiEnabled=g_byOLA_Enable;
    for (int i=0;i<2;++i) {
        const volatile KS_OLA_Debug *d=&g_stOLA_Debug[i];
        uint16_t error=0;
        if (wo->byOLA_Status && d->mode && !pending &&
            g_byOLA_Command!=OLA_COARSE && g_byOLA_Command!=OLA_FINE)
            error=d->restoreError ? d->restoreError : d->error;
        if (i) wo->wOLA_Error_T2=error;
        else wo->wOLA_Error_T1=error;
    }
}
#endif /* ARM */
#endif /* KS_USE_OFFSET_LIGHT_AUTO */
