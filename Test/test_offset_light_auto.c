/* Host-only test. Build with KS_FB_OffsetLightAuto.c and the Kesai_KSCR include directory. */
#include "KS_FB_OffsetLightAuto.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static KS_OLA_ControlInput control;
static KS_OLA_ControlOutput out;
static uint16_t fine[2][256];
static uint8_t coarse[2][4000];
static unsigned seq;
static int actions[2];
#define D(ch) g_stOLA_Debug[ch]

static void setup(void)
{
    KS_OLA_Init();
    memset(&control,0,sizeof control);
    memset(actions,0,sizeof actions);
    control.online=1;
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
        assert(out.owned && control.online && !control.legacyBusy);
        assert(out.volts[i]>=0 && out.volts[i]<=5);
        if (out.action[i]==OLA_OFFSET) control.offset[i]=out.volts[i];
        else {
            assert(D(i).mode==OLA_FINE && out.action[i]==OLA_LIGHT);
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
        fine[ch][128*s.gate+j]=(uint16_t)(value^(s.bipolar?32768:0));
    }
}
static void frame(int n)
{
    KS_OLA_FineInput input={control.now,seq,{fine[0],fine[1]},(uint16_t)n};
    KS_OLA_InputFine(&input);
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
        if (!i && flat) {assert(D(i).error==OLA_NO_MARK && !actions[i]);continue;}
        assert(D(i).state==OLA_DONE && D(i).stableCount==3);
        assert(D(i).base>=4554 && D(i).base<=8554);
        assert(D(i).peak>=56982 && D(i).peak<=60982);
        if (actions[i]) assert(D(i).settleTicks>=10);
    }
}
static void coarseTest(void)
{
    setup();
    control.selection[0].gateCount=0;
    start(OLA_COARSE);
    for (int k=0;k<300 && out.owned;k++) {
        control.now+=5;
        for (int i=0;i<2;i++) {
            int v=(int)(control.offset[i]*1000+0.5f);
            int b=clip((v-(i?800:3100))/4,255);
            memset(coarse[i],b^(i?128:0),4000);
        }
        KS_OLA_RoundInput in={control.now,++seq,{coarse[0],coarse[1]},4000};
        KS_OLA_InputRound(&in);
        for (int j=0;j<6;j++) process(1);
    }
    assert(D(0).state==OLA_DONE && D(1).state==OLA_DONE);
    assert(D(0).base>=30 && D(0).base<=80 && D(1).base>=118 && D(1).base<=138);
    assert(control.light[0]==1.5f && control.light[1]==1.5f);
}
static void firstAction(int notify)
{
    setup(); start(OLA_FINE);
    mark(0,8000,38000);mark(1,8000,38000);
    for (int j=0;j<3;j++) { control.now+=5; ++seq;frame(256);process(notify); }
    for (int j=0;j<5;j++) process(notify);
    assert(actions[0]==1 && actions[1]==1);
}
/* Deterministic linear plants, including the half-mV rounding regression. */
static int random15(void)
{
    static uint32_t seed=1;
    seed=seed*214013u+2531011u;
    return (int)((seed>>16)&32767u);
}

static void sweep(void)
{
    for (int i=0;i<2000;i++) {
        int b=1000+random15()%20000;
        int p=b+8000+random15()%32000;
        int a=20+random15()%190;
        int c=a+(random15()%21-10);
        int b1=30+random15()%230;
        int d1=35+random15()%300;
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
    }
    puts("2000 dual-channel linear simulations passed");
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    simulate(6554,58982,6554,58982,0);
    assert(!actions[0] && !actions[1]);
    simulate(8000,38000,13000,45000,0);
    simulate(12000,69000,-2000,53000,0);
    simulate(-3000,70000,9000,72000,0);
    simulate(0,0,10000,40000,1);
    coarseTest();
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
    /* 幅值合适时只平移。 */
    simulate(10554,62982,6554,58982,0);
    assert(control.light[0]==1.5f);
    /* 贴边平线、异常门、无响应及初始限位。 */
    setup();start(OLA_FINE);
    memset(coarse[0],0,4000);
    KS_OLA_RoundInput r={0,1,{coarse[0],coarse[1]},4000};
    KS_OLA_InputRound(&r);
    mark(0,0,0);mark(1,10000,40000);
    for (int i=0;i<12;i++) fine[1][i]=0;
    frame(256);process(1);
    assert(D(0).error==OLA_NEED_COARSE && D(1).error==OLA_BAD_GATE);
    setup();start(OLA_FINE);
    mark(0,8000,38000);mark(1,8000,38000);
    for (int k=0;k<40 && out.owned;k++) {
        ++seq;control.now+=5;frame(256);
        for (int j=0;j<8;j++) process(1);
    }
    assert(D(0).error==OLA_NO_RESPONSE && D(1).error==OLA_NO_RESPONSE);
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
    assert(!out.owned && D(1).error==OLA_SELECTION_CHANGED);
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
