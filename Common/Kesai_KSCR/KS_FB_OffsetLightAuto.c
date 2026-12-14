/* 偏移与光源联合自调。只在主循环调用，不访问硬件，不持有采样指针。
 * 输入电压 V，辨识和限幅 mV，时间戳单位 10 ms。调试命令见同名头文件。 */
#include "KS_FB_OffsetLightAuto.h"
#if KS_USE_OFFSET_LIGHT_AUTO
#include <string.h>
#include <stddef.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

/* 首版调试参数，实际光源允许范围、噪声与等待时间需按设备标定。 */
enum {
    OFFSET_MIN = 1, OFFSET_MAX = 5000, LIGHT_MIN = 0, LIGHT_MAX = 5000,
    ROUND_POINTS = 4000, BASE_MIN = 30, BASE_MAX = 80,
    REVERSE_MIN = 118, REVERSE_MAX = 138,
    FULL = 65532, RAIL = 64, MARGIN = 1024, MIN_MARK = 512,
    TARGET_B = 6554, TARGET_P = 58982, TOL = 2000,
    PROBE = 10, MAX_STEP = 100, MIN_RESPONSE = 48,
    STABLE_FRAMES = 3, ROUND_NOISE = 3, FINE_NOISE = 384,
    WAIT_MIN = 10, OBSERVE = 4, DAC_TIMEOUT = 50, FRAME_TIMEOUT = 1000,
    STABLE_TIMEOUT = 3000, RUN_TIMEOUT = 18000, MAX_STEPS = 48,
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
    uint8_t discard, seen, inRange, previousClip, clip, stall, mismatch;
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

static void stop(KS_OLA_ChannelContext *c, KS_OLA_Error error)
{
    c->d.active = 0;
    c->d.error = error;
    c->d.state = error ? OLA_ERROR : OLA_DONE;
    c->d.action = OLA_NONE;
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
    int ok = fine ? (!clip && magnitude(b-TARGET_B)<=TOL && magnitude(p-TARGET_P)<=TOL)
                  : d->selection.reverse ? b>=REVERSE_MIN && b<=REVERSE_MAX
                                         : b>=BASE_MIN && b<=BASE_MAX;
    d->base = b;
    d->peak = p;
    d->amplitude = p-b;
    d->clipLow = (clip & CLIP_B) != 0;
    d->clipHigh = (clip & CLIP_P) != 0;
    if (!d->mode) return; /* 只观察，不累计验收帧，不进入控制状态。 */
    if (!d->stableCount || c->clip != clip || c->inRange != ok ||
        b > c->minB+noise || b+noise < c->maxB ||
        (fine && (p > c->minP+noise || p+noise < c->maxP))) {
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
    if (d->stableCount < STABLE_FRAMES) ++d->stableCount;
    if (d->stableCount == STABLE_FRAMES && now-c->windowStart >= OBSERVE) {
        d->t_stable = now;
        d->settleTicks = d->steps ? now - d->t_write : 0;
        d->state = d->steps ? OLA_VERIFY : OLA_CHECK;
    }
}

void KS_OLA_InputRound(const KS_OLA_RoundInput *in)
{
    if (!g_byOLA_Enable || !in) return;
    /* 直方图中位数，保留所有零值。窄色标不会把整圈背景向上拉动。 */
    static uint16_t hist[256];
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_ChannelContext *c = &s_stChannel[ch];
        KS_OLA_Debug *d = &c->d;
        if ((!d->active && d->mode) || (d->mode == OLA_COARSE && !acceptFrame(c,in->sequence,in->now))) continue;
        if (!in->samples[ch] || in->length != ROUND_POINTS) { stop(c,OLA_BAD_INPUT); continue; }
        memset(hist,0,sizeof hist);
        unsigned mask = d->selection.bipolar ? 128 : 0;
        for (int j=0; j<ROUND_POINTS; ++j) ++hist[in->samples[ch][j]^mask];
        int low = hist[0]+hist[1], high = hist[254]+hist[255];
        c->wholeRail = (low >= ROUND_POINTS*95/100 || high >= ROUND_POINTS*95/100);
        d->roundLow=low; d->roundHigh=high;
        int b=0,lo=0,hi=255,n=0;
        while (!hist[lo]) ++lo;
        while (!hist[hi]) --hi;
        while ((n+=hist[b]) < ROUND_POINTS/2) ++b;
        d->roundBase=b;
        if (d->mode != OLA_COARSE) continue;
        d->rawMin=lo; d->rawMax=hi;
        d->lowCount=low; d->highCount=high;
        measure(c,in->now,b,hi,b<=1 ? CLIP_B : b>=254 ? CLIP_P : 0);
    }
}

static int point(const uint16_t *raw, int k, unsigned mask, int reverse)
{
    int x = (raw[k] & 0xfffcU) ^ mask;
    return reverse ? FULL-x : x;
}

/* 两侧背景 + 三点中值峰。原始贴边长度另算，不能用平滑后的最大值判饱和。 */
static void fineFrame(KS_OLA_ChannelContext *c, const uint16_t *raw, uint32_t now)
{
    KS_OLA_Debug *d = &c->d;
    int n=d->selection.width, edge=n/16, rev=d->selection.reverse;
    unsigned mask=d->selection.bipolar ? 32768 : 0;
    int left=0,right=0,lo=FULL,hi=0,low=0,high=0,run=0,maxRun=0;
    int a=0,b=0,peak=0,tipIndex=0;
    for (int k=0; k<n; ++k) {
        int x=point(raw,k,mask,rev);
        if (x<lo) lo=x;
        if (x>hi) hi=x;
        if (x<=RAIL) ++low;
        if (x>=FULL-RAIL) { ++high; ++run; } else run=0;
        if (run>maxRun) maxRun=run;
        if (k<edge) left+=x;
        if (k>=n-edge) right+=x;
        int mid = a<x ? limit(b,a,x) : limit(b,x,a);
        if (k>=2 && mid>peak) { peak=mid; tipIndex=k-1; }
        a=b; b=x;
    }
    d->rawMin=rev ? FULL-hi : lo;
    d->rawMax=rev ? FULL-lo : hi;
    d->lowCount=rev ? high : low;
    d->highCount=rev ? low : high;
    left/=edge; right/=edge;
    /* 两边斜率均支持该顶点才保留原始峰值，避免单点噪声及中值削尖。 */
    for (int t=tipIndex-1; t<=tipIndex+1; ++t) {
        if (t<2 || t+2>=n) continue;
        int tip=point(raw,t,mask,rev);
        if (tip<=peak) continue;
        int l=point(raw,t-1,mask,rev), r=point(raw,t+1,mask,rev);
        int dl=l-point(raw,t-2,mask,rev), dr=r-point(raw,t+2,mask,rev);
        if (tip-l<=dl+FINE_NOISE && tip-r<=dr+FINE_NOISE) peak=tip;
    }
    b=(left+right)/2;
    d->base=b; d->peak=peak; d->amplitude=peak>b ? peak-b : 0;
    d->width=0;
    d->clipLow=(lo<=RAIL && low>=edge/2);
    d->clipHigh=(maxRun>=2);
    if (peak-b<MIN_MARK) {
        stop(c,c->wholeRail ? OLA_NEED_COARSE : OLA_NO_MARK);
        return;
    }
    int half=(peak+b)/2,first=-1,last=-1;
    /* 单个尖刺不构成另一枚色标。 */
    int previous=0;
    for (int k=0; k<n; ++k) {
        if (point(raw,k,mask,rev)<half) { previous=0; continue; }
        if (!previous) { previous=1; continue; }
        if (first<0) first=k-1;
        else if (k-last>3) { stop(c,OLA_BAD_GATE); return; }
        last=k;
    }
    if (first<edge || last>=n-edge || last-first<2 ||
        magnitude(left-right) > (peak-b)/4+FINE_NOISE) {
        stop(c,OLA_BAD_GATE);
        return;
    }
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
        if (!in->samples[ch] || in->length!=s->total) { stop(c,OLA_BAD_GATE); continue; }
        fineFrame(c,in->samples[ch]+s->gate*s->width,in->now);
        if (!c->d.mode) c->d.state=OLA_IDLE;
    }
}

/* 每次只允许一个执行量变化。保留动作前工作点以测量实际响应。 */
static void schedule(KS_OLA_ChannelContext *c, int action, int delta)
{
    KS_OLA_Debug *d=&c->d;
    int v=d->currentMv[action-1];
    int next=action==OLA_OFFSET ? limit(v+delta,OFFSET_MIN,OFFSET_MAX)
                                : limit(v+delta,LIGHT_MIN,LIGHT_MAX);
    if (next==v) { stop(c,OLA_LIMIT); return; }
    if (d->steps>=MAX_STEPS) { stop(c,OLA_NOT_CONVERGED); return; }
    c->beforeB=d->base; c->beforeP=d->peak;
    c->previousClip=c->clip;
    c->target=next;
    d->deltaMv=next-v;
    d->action=action;
    d->state=OLA_APPLY;
}

static void recover(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int u=d->currentMv[0], b=d->base, rev=d->selection.reverse;
    if (d->mode==OLA_COARSE) {
        int aim=rev ? (REVERSE_MIN+REVERSE_MAX)/2 : (BASE_MIN+BASE_MAX)/2;
        if (b<aim) c->left=u+1; else c->right=u-1;
        if (c->left>c->right) { stop(c,OLA_LIMIT); return; }
        int next=(c->left+c->right)/2;
        if (!c->clip) next=limit(u+limit((aim-b)*4,-MAX_STEP,MAX_STEP),c->left,c->right);
        schedule(c,OLA_OFFSET,next-u);
        return;
    }
    d->modelMask=0;
    c->returning=c->independent=c->probing=0;
    int shift=0;
    if (c->clip==CLIP_P && b>2*MARGIN) shift=-PROBE;
    if (c->clip==CLIP_B && d->peak<FULL-2*MARGIN) shift=PROBE;
    if (rev) shift=-shift;
    if (shift && u+shift>=OFFSET_MIN && u+shift<=OFFSET_MAX) schedule(c,OLA_OFFSET,shift);
    else schedule(c,OLA_LIGHT,-PROBE);
}

static void identify(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    int up=FULL-d->peak, down=d->base;
    int sign=d->selection.reverse ? -1 : 1;
    int action=d->state==OLA_IDENTIFY_LIGHT ? OLA_LIGHT : OLA_OFFSET;
    int delta;
    if (action==OLA_LIGHT) {
        delta=down>2*MARGIN && up>2*MARGIN && d->amplitude<TARGET_P-TARGET_B ? PROBE : -PROBE;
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
    if (++d->retries>=MAX_RETRY) { stop(c,OLA_BAD_MODEL); return; }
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
        if (c->stall>=MAX_RETRY) stop(c,OLA_NO_RESPONSE);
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
    /* 幅值已合适且一次平移可达标，就不再试调光源。 */
    if (offset && !c->independent && d->modelMask==OLA_OFFSET) {
        float u=((TARGET_B-d->base)/x+(TARGET_P-d->peak)/y)*0.5f;
        if (absolute(u)<=MAX_STEP && absolute(TARGET_B-d->base-x*u)<=TOL &&
            absolute(TARGET_P-d->peak-y*u)<=TOL) {
            int change=(int)(u+(u>0 ? 0.5f : -0.5f));
            if (change) {
                d->planOffsetMv=u; d->planLightMv=0;
                c->probing=0;
                schedule(c,OLA_OFFSET,change);
                return;
            }
        }
    }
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
    float det=d->a*d->d+d->b*d->c;
    float norm=(absolute(d->a)+absolute(d->c))*(d->b+d->d);
    if (absolute(det)<=0.02f*norm) { reidentify(c); return; }
    float eb=(float)(TARGET_B-d->base), ep=(float)(TARGET_P-d->peak);
    d->planOffsetMv=(d->d*eb+d->b*ep)/det;
    d->planLightMv=(d->a*ep-d->c*eb)/det;
    c->probing=c->independent=0;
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
    stop(c,OLA_LIMIT);
}

static void verify(KS_OLA_ChannelContext *c)
{
    KS_OLA_Debug *d=&c->d;
    d->state=OLA_CHECK;
    if (c->inRange) return;
    if (d->mode==OLA_COARSE) {
        if (!c->clip && d->base==c->beforeB) {
            if (++c->stall>=MAX_STALL) stop(c,OLA_NO_RESPONSE);
        } else c->stall=0;
        return;
    }
    int amount=magnitude(d->base-c->beforeB)+magnitude(d->peak-c->beforeP);
    if (amount<MIN_RESPONSE) {
        if (++c->stall>=MAX_STALL) { stop(c,OLA_NO_RESPONSE); return; }
    } else c->stall=0;
    if (c->clip || c->previousClip) return;
    if (c->returning) { c->returning=0; return; }
    d->state=OLA_BUILD_MODEL;
}

static void advance(KS_OLA_ChannelContext *c, uint32_t now, KS_OLA_ControlOutput *out, int ch)
{
    KS_OLA_Debug *d=&c->d;
    if (now-c->started>=RUN_TIMEOUT) { stop(c,OLA_NOT_CONVERGED); return; }
    switch (d->state) {
    case OLA_INIT:
        c->waitingSince=c->lastFrame=now;
        d->state=OLA_SAMPLE;
        break;
    case OLA_SAMPLE:
    case OLA_WAIT_STABLE:
        if (now-c->lastFrame>=FRAME_TIMEOUT) stop(c,OLA_FRAME_TIMEOUT);
        else if (now-c->waitingSince>=STABLE_TIMEOUT) stop(c,OLA_UNSTABLE);
        break;
    case OLA_CHECK:
        if (c->inRange) stop(c,OLA_OK);
        else if (d->mode==OLA_COARSE || c->clip) d->state=OLA_RECOVER;
        else if (d->modelMask==3) d->state=OLA_CALCULATE;
        else if (d->modelMask==OLA_LIGHT || (!d->modelMask &&
                 magnitude((TARGET_P-TARGET_B)-d->amplitude)<=TOL)) d->state=OLA_IDENTIFY_OFFSET;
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
        d->t_request=now;
        d->state=OLA_WAIT_APPLY;
        break;
    case OLA_WAIT_APPLY:
        if (now-d->t_request>=DAC_TIMEOUT) stop(c,OLA_DAC_TIMEOUT);
        break;
    case OLA_VERIFY: verify(c); break;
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

void KS_OLA_Process(const KS_OLA_ControlInput *in, KS_OLA_ControlOutput *out)
{
    if (!out) return;
    memset(out,0,sizeof *out);
    if (!in) return;
    uint8_t cmd=g_byOLA_Command, enabled=g_byOLA_Enable;
    if (cmd) g_byOLA_Command=0;
    int busy=s_stChannel[0].d.active || s_stChannel[1].d.active;
    int start=enabled && !busy && (cmd==OLA_COARSE || cmd==OLA_FINE);
    for (int ch=0; ch<2; ++ch) {
        KS_OLA_ChannelContext *c=&s_stChannel[ch];
        KS_OLA_Debug *d=&c->d;
        const KS_OLA_Selection *s=&in->selection[ch];
        if (!enabled) {
            if (d->active) stop(c,OLA_STOPPED);
            if (d->mode) g_stOLA_Debug[ch]=*d;
            memset(c,0,sizeof *c);
            continue;
        }
        if (!start && !d->active) {
            if (!d->mode && in->online) {
                d->selection=*s;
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
            d->active=1;
            d->state=OLA_INIT;
            c->started=in->now;
            c->left=OFFSET_MIN; c->right=OFFSET_MAX;
            d->initialMv[0]=d->currentMv[0]=u;
            d->initialMv[1]=d->currentMv[1]=v;
        }
        if (cmd==OLA_CANCEL) stop(c,OLA_STOPPED);
        else if (!in->online) stop(c,OLA_LINK_LOST);
        else if (in->legacyBusy) stop(c,OLA_OLD_BUSY);
        else if (u<0 || v<LIGHT_MIN || v>LIGHT_MAX || s->rgb>2) stop(c,OLA_BAD_INPUT);
        else if (d->mode==OLA_FINE && !gateOK(s)) stop(c,OLA_BAD_GATE);
        else if (memcmp(s,&d->selection,d->mode==OLA_FINE ? sizeof *s : offsetof(KS_OLA_Selection,gate))!=0)
            stop(c,OLA_SELECTION_CHANGED);
        else if ((u!=d->currentMv[0] && !(d->state==OLA_WAIT_APPLY && d->action==OLA_OFFSET && u==c->target)) ||
                 (v!=d->currentMv[1] && !(d->state==OLA_WAIT_APPLY && d->action==OLA_LIGHT && v==c->target)))
            stop(c,OLA_MANUAL);
        else advance(c,in->now,out,ch);
        out->owned |= d->active;
        g_stOLA_Debug[ch]=*d;
    }
}
#endif /* KS_USE_OFFSET_LIGHT_AUTO */
