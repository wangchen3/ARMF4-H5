/* Host-only test. Build with KS_FB_OffsetLightAuto.c and the Kesai_KSCR include directory. */
#include "KS_FB_OffsetLightAuto.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static KS_OLA_ControlInput control;
static KS_OLA_ControlOutput out;
static uint16_t fine[2][256];
static KS_OLA_FineInput registration;
static uint8_t coarse[2][4000];
static unsigned seq;
static int actions[2];
#define D(ch) g_stOLA_Debug[ch]

static void setup(void)
{
    KS_OLA_Init();
    memset(&registration,0,sizeof registration);
    registration.minimumAmplitude=1986.0f;
    registration.samples[0]=fine[0];
    registration.samples[1]=fine[1];
    memset(&control,0,sizeof control);
    memset(actions,0,sizeof actions);
    control.online=1;
    control.smallSignalMask=3;
    for (int i=0;i<2;i++) {
        control.offset[i]=2.5f;
        control.light[i]=1.5f;
        control.selection[i].gateCount=2;
        control.selection[i].gate=1-i;
        control.selection[i].width=128;
        control.selection[i].total=256;
        control.selection[i].bipolar=i;
        control.selection[i].reverse=i;
    }
    g_byOLA_Enable=1;
    seq=0;
}
static void process(int notify)
{
    KS_OLA_Process(&control,&out);
    for (int i=0;i<2;i++) {
        if (!out.action[i]) continue;
        ++actions[i];
        if (D(i).mode==OLA_COARSE) {
            int delta=D(i).deltaMv;
            if (D(i).restoring) assert(delta>=-100 && delta<=100);
            assert(delta>=-350 && delta<=350);
            if (delta>120 || delta<-120) {
                assert(!D(i).restoring);
                if (out.action[i]==OLA_LIGHT) {
                    assert(delta<0 && D(i).clipLow && D(i).clipHigh);
                } else {
                    assert(out.action[i]==OLA_OFFSET);
                    if (delta>0) assert(D(i).roundLow==800 && D(i).base<2);
                    else assert(D(i).roundHigh==800 && D(i).base>253);
                }
            }
        }
        assert(out.owned && control.online && !control.legacyBusy);
        assert(out.volts[i]>=0 && out.volts[i]<=5);
        if (out.action[i]==OLA_OFFSET) control.offset[i]=out.volts[i];
        else {
            assert(out.action[i]==OLA_LIGHT);
            control.light[i]=out.volts[i];
        }
        KS_OLA_DacEvent event={control.now,i,out.action[i],notify==1,
            (uint16_t)(out.volts[i]*13107.0f)};
        if (notify) KS_OLA_DacNotify(&event);
    }
}
static void start(int cmd)
{
    g_byOLA_Command=(uint8_t)cmd;
    process(1);
    assert(!g_byOLA_Command);
}
static int clip(int x,int hi) {return x<0?0:x>hi?hi:x;}
static void mark(int ch,int b,int p)
{
    KS_OLA_Selection s=control.selection[ch];
    memset(fine[ch],0,sizeof fine[ch]);
    for (int j=0;j<128;j++) {
        int x=clip(j-32,32);
        if (j>64) x=clip(96-j,32);
        int value=clip(b+(p-b)*x/32,65532)&0xfffc;
        if (s.reverse) value=65532-value;
        fine[ch][128*s.gate+j]=(uint16_t)value;
    }
    /* 模拟套色输出，采样点已转为无符号值。测试可单独覆盖滤波后的幅值。 */
    registration.gate[ch]=s.gate;
    registration.baseline[ch]=fine[ch][128*s.gate];
    registration.amplitude[ch]=(fine[ch][128*s.gate+64]-registration.baseline[ch])*(s.reverse?-1:1);
}
static void frame(int n)
{
    registration.now=control.now;
    registration.sequence=seq;
    registration.length=(uint16_t)n;
    KS_OLA_InputFine(&registration);
}
static void simulate(int b0,int p0,int b1,int p1,int flat)
{
    setup();
    start(OLA_FINE);
    for (int t=0;t<350 && out.owned;t++) {
        control.now+=5; ++seq;
        for (int i=0;i<2;i++) {
            int u=(int)(control.offset[i]*1000+0.5f)-2500;
            int v=(int)(control.light[i]*1000+0.5f)-1500;
            if (i) mark(i,b1-65*u-80*v,p1-69*u+170*v);
            else if (flat) mark(i,10000,10000);
            else mark(i,b0+100*u-200*v,p0+100*u+300*v);
        }
        frame(256);
        for (int j=0;j<8;j++) process(1);
    }
    for (int i=0;i<2;i++) {
        printf("ch%d state=%d error=%d B=%d P=%d writes=%d\n",i,D(i).state,D(i).error,D(i).base,D(i).peak,actions[i]);
        if (!i && flat) {assert(D(i).error==OLA_NO_MARK && D(i).weakTrials==3 && D(i).restored);continue;}
        assert(D(i).state==OLA_DONE && D(i).stableCount==2);
        assert(!D(i).clipLow && !D(i).clipHigh && D(i).fineAmplitude>=D(i).targetAmplitude);
        if (actions[i]) assert(D(i).settleTicks>=10);
    }
}
/* 基线占多数，另外保留一个正峰和一个反峰。T2 为双极性输入。 */
static void roundMarks(int b0,int p0,int q0,int b1,int p1,int q1,int length)
{
    control.now+=5;
    ++seq;
    int stride=length/800;
    for (int ch=0;ch<2;ch++) {
        memset(coarse[ch],255,sizeof coarse[ch]); /* 非抽样点不参与 */
        for (int k=0;k<800;k++) {
            int value=ch ? (k<8?p1:k<16?q1:b1) : (k<8?p0:k<16?q0:b0);
            coarse[ch][k*stride]=(uint8_t)(value^((ch && length==4000)?128:0));
        }
    }
    KS_OLA_RoundInput in={.now=control.now,.sequence=seq,.baselineFresh=1,
                          .baseline={(uint8_t)b0,(uint8_t)b1}};
    for (int ch=0;ch<2;ch++)
        in.stats[ch]=KS_OLA_ScanRound(coarse[ch],(uint16_t)length,control.selection[ch].bipolar,0);
    KS_OLA_InputRound(&in);
    for (int j=0;j<7;j++) process(1);
}
static void roundPair(int b0,int p0,int b1,int p1,int length)
{
    roundMarks(b0,p0,b0,b1,p1,b1,length);
}

/* 刻意使800点中位数与已计算的整圈基线不同，验证实际基线来源和刷新门控。 */
static void suppliedBaselineTest(void)
{
    setup();start(OLA_COARSE);
    memset(coarse[0],100,800);
    memset(coarse[1],155,800);
    coarse[0][0]=64; coarse[0][799]=192;
    coarse[1][0]=191; coarse[1][799]=63;
    KS_OLA_RoundInput in={.now=5,.sequence=1,.baseline={100,155}};
    for (int ch=0;ch<2;ch++)
        in.stats[ch]=KS_OLA_ScanRound(coarse[ch],800,control.selection[ch].bipolar,0);
    memset(coarse,0,sizeof coarse); /* 显示滤波后不能影响已取出的统计量 */
    for(int k=1;k<=5;k++) {
        control.now=in.now=5*k;
        in.sequence=k;
        in.baselineFresh=(k==2 || k==5);
        in.baseline[0]=in.baselineFresh ? 64 : 100;
        in.baseline[1]=in.baselineFresh ? 191 : 155;
        KS_OLA_InputRound(&in);
        for(int j=0;j<7;j++) process(1);
        if (k<5) assert(D(0).stableCount==(k>=2) && D(1).stableCount==(k>=2));
    }
    assert(!out.owned && !actions[0] && !actions[1]);
    assert(D(0).roundBase==64 && D(1).roundBase==191);
    assert(D(0).amplitude==128 && D(1).amplitude==128);
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
}

/* 整圈显示与放大回退必须得到相同的零点、贴边数和极值。 */
static void displayRoundTest(void)
{
    uint8_t display[800], raw[4000];
    for (int bipolar=0;bipolar<=1;bipolar++) for (int inverted=0;inverted<=1;inverted++) {
        memset(raw,255,sizeof raw);
        for (int i=0;i<800;i++) {
            int x=i==0 ? 0 : i==1 ? 1 : i==798 ? 254 : i==799 ? 255 : 80;
            raw[5*i]=(uint8_t)(x^(bipolar ? 128 : 0));
            display[i]=(uint8_t)(inverted ? 255-x : x);
        }
        KS_OLA_RoundStats a=KS_OLA_ScanRound(display,800,bipolar,inverted);
        KS_OLA_RoundStats b=KS_OLA_ScanRound(raw,4000,bipolar,inverted);
        assert(a.valid && a.min==0 && a.max==255 && a.low==2 && a.high==2);
        assert(b.valid && a.min==b.min && a.max==b.max && a.low==b.low && a.high==b.high);
        display[0]=display[1]=display[798]=display[799]=display[2];
        a=KS_OLA_ScanRound(display,800,bipolar,inverted);
        assert(a.min==80 && a.max==80 && !a.low && !a.high);
    }
    assert(!KS_OLA_ScanRound(NULL,800,0,0).valid);
    assert(!KS_OLA_ScanRound(display,799,0,0).valid);
}

static void coarseSpeedTest(void)
{
    setup();
    assert(!KS_OLA_NeedsRoundBaseline());
    start(OLA_COARSE);
    assert(KS_OLA_NeedsRoundBaseline());
    roundPair(0,0,255,255,4000);
    assert(actions[0]==1 && actions[1]==1);
    assert(D(0).deltaMv==350 && D(1).deltaMv==-350);
    roundPair(0,0,255,255,4000); /* 写入后的混合圈无效 */
    assert(actions[0]==1 && actions[1]==1);
    roundPair(20,160,192,52,4000); /* 偏差大一圈，小偏差两圈 */
    assert(actions[0]==2 && D(0).deltaMv==120);
    assert(actions[1]==1 && D(1).stableCount==1);
    roundPair(65,205,192,52,4000);
    assert(actions[1]==2 && D(1).deltaMv==-10);
    roundPair(65,205,190,50,4000);
    assert(D(0).stableCount==1 && !D(1).stableCount);
    roundPair(65,205,190,50,4000);
    assert(D(0).state==OLA_DONE && D(1).stableCount==1 && KS_OLA_NeedsRoundBaseline());
    roundPair(65,205,190,50,4000);
    assert(D(1).state==OLA_DONE && !KS_OLA_NeedsRoundBaseline());

    setup();start(OLA_COARSE);
    roundPair(0,12,255,245,800); /* 仅局部露出也禁止大步搜索 */
    assert(D(0).deltaMv==120 && D(1).deltaMv==-120);
    g_byOLA_Enable=0;
    assert(!KS_OLA_NeedsRoundBaseline());
    process(1);
    assert(!out.owned);

    setup();control.offset[0]=4.8f;control.offset[1]=0.201f;
    start(OLA_COARSE);
    roundPair(0,0,255,255,800); /* 剩余区间不足时二分，不越界 */
    assert(D(0).deltaMv==100 && D(1).deltaMv==-101);
    setup();start(OLA_FINE);
    assert(!KS_OLA_NeedsRoundBaseline());
}

static void saturatedLightTest(void)
{
    /* 两路镜像，初始 5 V。高增益时减光超过五次仍为 0/255，随后端点恢复。 */
    setup();
    control.light[0]=control.light[1]=5.0f;
    start(OLA_COARSE);
    for (int k=0;k<160 && out.owned;k++) {
        int b[2],p[2];
        for (int i=0;i<2;i++) {
            int u=D(i).currentMv[0]-2500, v=D(i).currentMv[1];
            int centre=150+(i ? -u : u)/5;
            int lo=centre-v/10, hi=centre+v/10;
            b[i]=clip(i ? 255-lo : lo,255);
            p[i]=clip(i ? 255-hi : hi,255);
        }
        roundPair(b[0],p[0],b[1],p[1],4000);
        for (int i=0;i<2;i++) {
            if (k==0) assert(D(i).deltaMv==-350 && D(i).action==OLA_LIGHT);
            if (k==10) assert(actions[i]==6 && D(i).clipLow && D(i).clipHigh);
            assert(D(i).error==OLA_OK);
        }
    }
    for (int i=0;i<2;i++) {
        assert(D(i).state==OLA_DONE && D(i).steps<=40 && D(i).stableCount==2);
        assert(!D(i).clipLow && !D(i).clipHigh && D(i).amplitude>=128);
    }

    /* T1 脱离一端后波形不再变化，必须恢复五次无响应保护。T2 独立完成。 */
    setup();control.light[0]=5.0f;start(OLA_COARSE);
    for (int k=0;k<11;k++) roundPair(0,255,175,35,800);
    assert(actions[0]==6 && D(1).state==OLA_DONE && !actions[1]);
    for (int k=0;k<120 && out.owned;k++) {
        roundPair(20,255,175,35,800);
        if (k==1) assert(D(0).deltaMv==-120 && D(0).action==OLA_LIGHT);
        if (D(0).restoring) assert(D(0).error==OLA_NO_RESPONSE && actions[0]>=11);
    }
    assert(D(0).error==OLA_NO_RESPONSE && D(0).restored && !out.owned);
    assert(D(0).currentMv[1]==D(0).bestMv[1]);

    /* 永久双端饱和仍须有界退出，零电压不能再减。 */
    setup();control.light[0]=5.0f;control.light[1]=0;start(OLA_COARSE);
    for (int k=0;k<300 && out.owned;k++) roundPair(0,255,255,0,800);
    assert(!out.owned && D(0).error==OLA_NOT_CONVERGED && D(0).restored);
    assert(D(0).currentMv[1]==5000 && D(1).error==OLA_LIMIT && !actions[1]);

    setup();control.light[0]=4.0f;start(OLA_COARSE);
    roundPair(0,255,180,40,800);
    control.now+=18000;
    process(1);
    assert(D(0).error==OLA_NOT_CONVERGED && D(0).restoring);
}

static void coarseTest(void)
{
    setup();
    control.selection[0].gateCount=0;
    control.smallSignalMask=0;
    start(OLA_COARSE);
    /* 正反极性阈值均为128，允许另一侧越过原25%线。 */
    roundPair(64,192,191,63,4000);
    assert(out.owned && D(0).stableCount==1);
    roundPair(64,192,191,63,4000);
    assert(!out.owned && !actions[0] && !actions[1]);
    assert(D(0).amplitude==128 && D(1).amplitude==128);
    assert(D(1).base==191 && D(1).peak==63 && D(1).roundBase==191);
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);

    /* 无需对中，不因幅值超过128而减光。 */
    setup();start(OLA_COARSE);
    roundPair(80,243,175,2,800);
    roundPair(80,248,175,2,800);
    assert(D(0).stableCount==1 && D(1).state==OLA_DONE);
    roundPair(80,251,175,2,800);
    assert(!out.owned && !actions[0] && !actions[1]);

    /* 混合极性，按基线到主峰的距离判断，不能把两侧的波动相加。 */
    setup();start(OLA_COARSE);
    for(int n=0;n<2;n++) roundMarks(100,190,50,165,220,30,4000);
    assert(D(0).amplitude==90 && D(0).roundHeight==140 && D(0).action==OLA_LIGHT);
    assert(D(0).deltaMv>0 && D(1).state==OLA_DONE && D(1).amplitude==135);
    setup();start(OLA_COARSE);
    for(int n=0;n<2;n++) roundPair(63,203,192,52,800);
    assert(D(0).action==OLA_OFFSET && D(0).deltaMv==10);
    assert(D(1).action==OLA_OFFSET && D(1).deltaMv==-10);
    for(int n=0;n<3;n++) roundPair(65,205,190,50,800);
    assert(!out.owned && actions[0]==1 && actions[1]==1);

    setup();start(OLA_COARSE);
    for(int n=0;n<2;n++) roundPair(80,207,175,48,800);
    assert(D(0).action==OLA_LIGHT && D(1).action==OLA_LIGHT);
    assert(D(0).deltaMv==30 && D(1).deltaMv==30);
    for(int n=0;n<3;n++) roundPair(79,209,176,46,800);
    assert(!out.owned && actions[0]==1 && actions[1]==1);

    setup();start(OLA_COARSE);
    for(int n=0;n<2;n++) roundPair(80,254,175,1,800);
    assert(D(0).action==OLA_OFFSET && D(0).deltaMv<0);
    assert(D(1).action==OLA_OFFSET && D(1).deltaMv>0);
    setup();start(OLA_COARSE);
    for(int n=0;n<2;n++) roundMarks(80,255,0,40,245,40,800);
    assert(D(0).action==OLA_LIGHT && D(0).deltaMv<0);
    assert(D(1).action==OLA_LIGHT && D(1).deltaMv<0);

    /* 贴底、贴顶恢复后同时到达目标，不做全范围大跳。 */
    setup();start(OLA_COARSE);
    for (int k=0;k<140 && out.owned;k++) {
        int b=(int)(control.offset[0]*1000+0.5f)/4-775;
        int r=(int)(control.offset[1]*1000+0.5f)/4-200;
        roundPair(clip(b,255),clip(b+135,255),clip(r,255),clip(r-135,255),4000);
    }
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
    assert(control.light[0]==1.5f && control.light[1]==1.5f);

    /* 光源变动时包含基线漂移。过强减光，过弱增光。 */
    setup();start(OLA_COARSE);
    for(int k=0;k<150 && out.owned;k++) {
        int h0=(int)(control.light[0]*144), h1=(int)(control.light[1]*70);
        int b0=150-h0/2+(int)((control.offset[0]-2.5f)*200);
        int b1=108+h1/2+(int)((control.offset[1]-2.5f)*200);
        roundPair(clip(b0,255),clip(b0+h0,255),clip(b1,255),clip(b1-h1,255),800);
    }
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
    assert(control.light[0]<1.5f && control.light[1]>1.5f);

    /* 无响应时有界回退。偏移方向异常时停止追调。 */
    setup();start(OLA_COARSE);
    for(int k=0;k<2;k++) roundPair(63,203,180,40,800);
    for(int k=0;k<60 && out.owned;k++) roundPair(55,195,180,40,800);
    assert(D(0).error==OLA_BAD_MODEL && D(0).restored && !actions[1]);
    setup();start(OLA_COARSE);
    for(int k=0;k<65 && out.owned;k++) {
        roundPair(90,150,180,40,800);
        assert(D(0).deltaMv>=-120 && D(0).deltaMv<=120);
    }
    assert(D(0).error==OLA_NO_RESPONSE && D(0).restored);
    assert(control.light[0]==1.5f && !actions[1]);
}

/* 一对正反极性通道，共560个工作点。offset增益为每100 mV移动10～40码。
 * 光源按比例拉伸，基线与峰值反向移动。仿真中的中心点可用于判断物理可达性。 */
static void coarseSweep(void)
{
    int done=0,limited=0;
    for(int base=-50;base<=330;base+=20)
    for(int amp=60;amp<=240;amp+=30)
    for(int gain=10;gain<=40;gain+=10) {
        setup();start(OLA_COARSE);
        for(int k=0;k<260 && out.owned;k++) {
            int b[2],p[2];
            for(int i=0;i<2;i++) {
                int u=(int)(control.offset[i]*1000+0.5f)-2500;
                int v=(int)(control.light[i]*1000+0.5f);
                int x=base+(i?-u:u)*gain/100-(v-1500)*amp/3000;
                int y=x+amp*v/1500;
                b[i]=clip(i?255-x:x,255);
                p[i]=clip(i?255-y:y,255);
            }
            roundPair(b[0],p[0],b[1],p[1],800);
        }
        for(int i=0;i<2;i++) {
            /* 端点最大253且幅值至少128，正向中心最高为189。 */
            if (base+amp/2-25*gain>189) {
                assert(D(i).state==OLA_ERROR && D(i).error==OLA_LIMIT && D(i).restored);
                ++limited;
            } else {
                assert(D(i).state==OLA_DONE && D(i).amplitude>=128);
                assert(D(i).roundMin>=2 && D(i).roundMax<=253);
                assert(i ? D(i).base<=191 : D(i).base>=64);
                ++done;
            }
        }
    }
    printf("coarse: %d done, %d unreachable and restored\n",done,limited);
}

static void registrationTest(void)
{
    /* 原始幅值 2600，三点均值后只有 1933/1934，必须继续增光。 */
    setup();start(OLA_FINE);
    for(int i=0;i<2;i++) {
        mark(i,20000,22600);
        registration.amplitude[i]=1933.0f+i;
        registration.baseline[i]+=i ? -100.0f : 100.0f;
    }
    for(int k=0;k<3;k++){ ++seq; control.now+=5; frame(256); for(int j=0;j<7;j++) process(1); }
    for(int i=0;i<2;i++) {
        assert(D(i).fineBase==registration.baseline[i] && D(i).base==20100);
        assert(D(i).fineAmplitude==1933+i && D(i).amplitude==1933+i);
        assert(D(i).action==OLA_LIGHT && D(i).deltaMv>0 && actions[i]==1);
    }
    /* 恰好达到门槛不动，略低于门槛时增强。 */
    setup();start(OLA_FINE);
    mark(0,10000,12600);mark(1,10000,12600);
    registration.amplitude[0]=1985.75f;
    registration.amplitude[1]=1986.0f;
    for(int k=0;k<3;k++){ ++seq; control.now+=5; frame(256); for(int j=0;j<7;j++) process(1); }
    assert(actions[0]==1 && D(1).state==OLA_DONE && !actions[1]);
    setup();start(OLA_FINE);
    mark(0,20000,22600);mark(1,10000,12600);
    registration.gate[0]=0;
    registration.amplitude[1]=-10;
    frame(256);process(1);
    assert(D(0).error==OLA_BAD_GATE && D(1).error==OLA_NO_MARK && !out.owned);
    /* 滤波后即使达标也不能忽略连续原始饱和点。 */
    setup();start(OLA_FINE);
    mark(0,20000,22600);mark(1,10000,12600);
    fine[0][128+63]=fine[0][128+64]=65532;
    fine[1][63]=fine[1][64]=0;
    for(int k=0;k<3;k++){ ++seq;control.now+=5;frame(256);for(int j=0;j<7;j++)process(1); }
    assert(D(0).clipHigh && D(1).clipHigh && actions[0]==1 && actions[1]==1);
}

static void weakTest(void)
{
    setup(); control.smallSignalMask=0;start(OLA_FINE);
    assert(D(0).state==OLA_SKIPPED && D(1).state==OLA_SKIPPED && !out.owned);
    for (int i=0;i<2;i++) {
        setup();control.smallSignalMask=1u<<i;control.selection[1-i].gateCount=0;
        start(OLA_FINE);mark(i,10000,11500);
        for(int k=0;k<3;k++){++seq;control.now+=5;frame(256);for(int j=0;j<6;j++)process(1);}
        assert(actions[i]==1 && !actions[1-i] && D(1-i).state==OLA_SKIPPED);
        control.smallSignalMask=0;process(1);
        assert(D(i).error==OLA_SELECTION_CHANGED && !out.owned);
    }
    simulate(12000,14504,30000,32504,0);
    assert(!actions[0] && !actions[1]);
    /* 小幅值、基线靠下，先移动偏移腾出增光空间。 */
    setup();control.smallSignalMask=1;start(OLA_FINE);
    for(int k=0;k<90 && out.owned;k++) {
        int du=(int)(control.offset[0]*1000+0.5f)-2500;
        int dv=(int)(control.light[0]*1000+0.5f)-1500;
        mark(0,1200+40*du-20*dv,2200+40*du+10*dv);
        ++seq;control.now+=5;frame(256);for(int j=0;j<8;j++)process(1);
    }
    assert(D(0).state==OLA_DONE && D(0).amplitude>=2483 && D(0).enhancing);
    assert(control.offset[0]>2.5f && control.light[0]>1.5f);
    assert(!actions[1]);
    /* 标志移除和人工改参必须优先于失败回退。 */
    setup();control.smallSignalMask=1;start(OLA_FINE);
    mark(0,20000,21800);
    for (int j=0;j<3;j++) {
        ++seq; control.now+=5; frame(256); for (int k=0;k<7;k++) process(1);
    }
    assert(actions[0]==1 && !actions[1]);
    control.light[0]=1.777f;process(1);
    assert(D(0).error==OLA_MANUAL && !out.owned && actions[0]==1);
}
static void firstAction(int notify)
{
    setup(); start(OLA_FINE);
    mark(0,8000,9800);mark(1,8000,9800);
    for (int j=0;j<3;j++) { control.now+=5; ++seq;frame(256);process(notify); }
    for (int j=0;j<5;j++) process(notify);
    assert(actions[0]==1 && actions[1]==1);
}
/* Deterministic weak marks with different light and offset gains. */
static int random15(void)
{
    static uint32_t seed=1;
    seed=seed*214013u+2531011u;
    return (int)((seed>>16)&32767u);
}

static void sweep(void)
{
    for (int i=0;i<2000;i++) {
        int b=8500+random15()%42000;
        int p=b+680+random15()%1820;
        int a=20+random15()%190;
        int c=a+(random15()%21-10);
        int b1=6+random15()%80;
        int d1=6+random15()%80;
        setup();
        start(OLA_FINE);
        for (int t=0;t<320 && out.owned;t++) {
            control.now+=5;
            ++seq;
            for (int ch=0;ch<2;ch++) {
                int u=((int)(control.offset[ch]*1000+0.5f)-2500)*(ch?-1:1);
                int v=(int)(control.light[ch]*1000+0.5f)-1500;
                mark(ch,b+a*u-b1*v,p+c*u+d1*v);
            }
            frame(256);
            for (int j=0;j<8;j++) process(1);
        }
        assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
        for (int ch=0;ch<2;ch++) {
            int weak=((p&~3)-(b&~3))<1986;
            assert((actions[ch]>0)==weak);
            assert(D(ch).fineAmplitude>=(weak ? 2482.5f : 1986.0f));
        }
    }
    puts("2000 dual-channel linear simulations passed");
}
static void gateEditTest(void)
{
    /* 已写入的粗调参数保留，延迟到达的回执不能恢复任务。 */
    setup();start(OLA_COARSE);
    roundPair(0,0,255,255,800);
    float saved=control.offset[0];
    assert(D(0).steps && D(1).steps);
    start(OLA_GATE_EDIT);
    assert(!out.owned && D(0).state==OLA_GATE_EDITED && D(1).state==OLA_GATE_EDITED);
    KS_OLA_DacEvent old={control.now,0,OLA_OFFSET,1,0};
    KS_OLA_DacNotify(&old);
    for (int i=0;i<8;i++) roundPair(0,0,255,255,800);
    assert(actions[0]==1 && actions[1]==1 && control.offset[0]==saved);
    /* 弱标试调前退出，必须有新的确认命令才能启动。 */
    setup();start(OLA_FINE);
    mark(0,20000,21800);mark(1,20000,21800);
    for(int k=0;k<3;++k){++seq;control.now+=5;frame(256);process(1);}
    assert(D(0).state==OLA_APPLY && D(0).deltaMv==50);
    start(OLA_GATE_EDIT);
    for(int k=0;k<6;++k){++seq;control.now+=5;frame(256);process(1);}
    assert(!out.owned && !actions[0] && !actions[1] && D(1).state==OLA_GATE_EDITED);
    start(OLA_FINE);
    assert(out.owned && D(0).state==OLA_SAMPLE && !D(0).enhancing && !D(1).steps);
    control.selection[0].width++;
    process(1);
    assert(!out.owned && D(0).state==OLA_GATE_EDITED && D(1).state==OLA_GATE_EDITED);
    /* 一个异常帧不能终止增强，恢复后独立累计稳定帧。 */
    setup();start(OLA_FINE);
    mark(0,20000,21800);mark(1,20000,21800);
    for(int i=0;i<6;++i) fine[0][128+i]=21800;
    ++seq;control.now+=5;frame(256);process(1);
    assert(D(0).active && !D(0).stableCount);
    mark(0,20000,21800);
    fine[0][128+19]=fine[0][128+20]=21800;
    ++seq;control.now+=5;frame(256);process(1);
    assert(D(0).active && D(0).stableCount==1 && D(0).width>0);
}

static void feedPair(int b0,int a0,int b1,int a1)
{
    mark(0,b0,b0+a0);
    mark(1,b1,b1+a1);
    for (int k=0;k<3;k++) {
        ++seq; control.now+=5; frame(256);
        for (int j=0;j<6;j++) process(1);
    }
}
static void directTest(void)
{
    /* 按传入门槛判断，已达标的一路全程保持。 */
    const int thresholds[]={655,1311,1986};
    for(int k=0;k<3;k++) {
        setup();
        int m=thresholds[k];
        registration.minimumAmplitude=(float)m;
        start(OLA_FINE);
        feedPair(10000,m-8,12000,m+8);
        assert(actions[0]==1 && !actions[1] && D(1).state==OLA_DONE);
        assert(D(0).targetAmplitude==1.25f*m);
        feedPair(10000,m+24,12000,m+8);
        assert(actions[0]==2 && !actions[1]);
        feedPair(10000,m*2,12000,m+8);
        assert(D(0).state==OLA_DONE && !actions[1]);
    }
    /* 确认极弱信号可以继续，反极性靠近物理上界先降低偏移。 */
    setup();start(OLA_FINE);
    feedPair(10000,300,500,1600);
    assert(D(0).deltaMv==20 && D(1).action==OLA_OFFSET && D(1).deltaMv==-50);
    feedPair(10000,800,5000,1600);
    assert(D(0).deltaMv==80 && D(1).action==OLA_LIGHT);
    feedPair(10000,2600,5000,2600);
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
    /* 增光过冲后撤销并减半，反极性已达标通道不受影响。 */
    setup();start(OLA_FINE);
    feedPair(10000,1000,15000,2200);
    assert(D(0).deltaMv==80);
    feedPair(0,4000,15000,2200);
    assert(D(0).action==OLA_LIGHT && D(0).deltaMv==-80);
    feedPair(10000,1000,15000,2200);
    assert(D(0).deltaMv==40);
    feedPair(8000,2600,15000,2200);
    assert(D(0).state==OLA_DONE && !actions[1]);
    setup();start(OLA_FINE);
    feedPair(200,2000,63200,2100);
    assert(!actions[0] && !actions[1] && !out.owned);
    setup();start(OLA_FINE);
    feedPair(63200,1100,63200,1100);
    assert(D(0).deltaMv==-20 && D(1).deltaMv==20);
    setup();start(OLA_FINE);
    registration.minimumAmplitude=0;
    feedPair(10000,1000,15000,2000);
    assert(D(0).error==OLA_BAD_INPUT && !actions[0] && !actions[1]);
}

int main(void)
{
    directTest();
    gateEditTest();
    setvbuf(stdout,NULL,_IONBF,0);
    simulate(6554,58982,6554,58982,0);
    assert(!actions[0] && !actions[1]);
    simulate(8000,38000,13000,45000,0);
    simulate(12000,69000,-2000,53000,0);
    simulate(-3000,70000,9000,72000,0);
    simulate(0,0,10000,40000,1);
    simulate(20000,21800,23000,24600,0);
    assert(actions[0]==1 && actions[1]==1);
    displayRoundTest();
    suppliedBaselineTest();
    coarseSpeedTest();
    saturatedLightTest();
    coarseTest();
    coarseSweep();
    registrationTest();
    weakTest();
    /* 仅观察时不下发。单门同时覆盖反极性与双极性，一枚孤立噪声不应改峰值。 */
    setup();
    for (int i=0;i<2;i++) {
        control.selection[i].gateCount=1;
        control.selection[i].gate=0;
        control.selection[i].total=128;
        mark(i,6554,58982);
    }
    fine[0][20]=65532;
    process(1); frame(128); process(1);
    assert(!out.owned && !actions[0] && !actions[1]);
    assert(D(0).peak==58980 && D(1).peak==58980);
    start(OLA_FINE);
    for (int k=0;k<5;k++) { ++seq;control.now+=5;frame(128);process(1); }
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
    /* 已经完整且幅值达标，无需移动。 */
    simulate(10554,62982,6554,58982,0);
    assert(control.light[0]==1.5f);
    /* 贴边平线、异常门、无响应及初始限位。 */
    setup();start(OLA_FINE);
    memset(coarse[0],0,4000);
    KS_OLA_RoundInput r={.sequence=1};
    for (int ch=0;ch<2;ch++)
        r.stats[ch]=KS_OLA_ScanRound(coarse[ch],4000,control.selection[ch].bipolar,0);
    KS_OLA_InputRound(&r);
    mark(0,0,0);mark(1,10000,40000);
    for (int i=0;i<12;i++) fine[1][i]=2000;
    for (int k=0;k<4;++k) {++seq;control.now+=5;frame(256);process(1);}
    assert(D(0).action==OLA_OFFSET && D(0).deltaMv==100 && D(1).error==OLA_BAD_GATE);
    setup();start(OLA_FINE);
    mark(0,8000,9800);mark(1,8000,9800);
    for (int k=0;k<40 && out.owned;k++) {
        ++seq;control.now+=5;frame(256);
        for (int j=0;j<8;j++) process(1);
    }
    assert(D(0).error==OLA_NO_RESPONSE && D(1).error==OLA_NO_RESPONSE);
    assert(D(0).restored && D(1).restored && control.light[0]==1.5f);
    setup();control.light[0]=0;start(OLA_FINE);
    mark(0,-3000,70000);mark(1,6554,58982);
    for (int k=0;k<6;k++) { ++seq;control.now+=5;frame(256);process(1); }
    assert(D(0).error==OLA_LIMIT && !actions[0]);
    setup();start(OLA_FINE);
    for (int k=0;k<61;k++) {
        mark(0,k%2?5000:7000,58000);
        ++seq;control.now+=50;frame(256);process(1);
    }
    assert(D(0).error==OLA_UNSTABLE && !actions[0]);
    setup(); control.legacyBusy=1; start(OLA_FINE);
    assert(!out.owned && D(0).error==OLA_OLD_BUSY);
    setup();start(OLA_FINE);control.legacyBusy=1;process(1);
    assert(!out.owned && D(1).error==OLA_OLD_BUSY);
    setup();start(OLA_FINE);control.online=0;process(1);
    assert(!out.owned && D(1).error==OLA_LINK_LOST);
    setup();start(OLA_FINE);control.offset[0]+=0.01f;process(1);
    assert(out.owned && D(0).error==OLA_MANUAL && D(1).active);
    control.selection[1].start++;process(1);
    assert(!out.owned && D(1).state==OLA_GATE_EDITED);
    setup();control.selection[0].gateCount=0;start(OLA_FINE);
    assert(D(0).error==OLA_BAD_GATE && D(1).active);
    frame(120);process(1);assert(D(1).error==OLA_BAD_GATE);
    setup();control.now=0xfffffffeu;start(OLA_FINE);control.now+=1001;process(1);
    assert(D(0).error==OLA_FRAME_TIMEOUT);
    setup();start(OLA_FINE);mark(0,6554,58982);mark(1,6554,58982);
    for (int j=0;j<6;j++) {control.now+=5;frame(256);process(1);}
    assert(D(0).stableCount==1 && D(1).stableCount==1);
    start(OLA_COARSE);assert(D(0).mode==OLA_FINE);
    start(OLA_CANCEL);assert(!out.owned && D(0).error==OLA_STOPPED);
    firstAction(0);control.now+=51;process(1);assert(D(1).error==OLA_DAC_TIMEOUT);
    firstAction(-1);assert(D(0).error==OLA_DAC_ERROR);
    firstAction(1);
    float last=control.light[0];g_byOLA_Enable=0;process(1);
    assert(!out.owned && control.light[0]==last && D(0).error==OLA_STOPPED);
    g_byOLA_Enable=1;process(1);assert(!out.owned && actions[0]==1);
    sweep();
    puts("OLA_TEST_OK");
    return 0;
}
