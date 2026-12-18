// J: level output of the LFM (output 1): the gain multiplies amplitudes, not positions
#include <cstdio>
#include <cstdint>
#include <cmath>
#define __not_in_flash_func(f) f
#define LEVEL_STEPS 64
#define LEVEL_POS_SHIFT (15 - __builtin_ctz(LEVEL_STEPS))
#define LEVEL_POS_MAX 0x7fff
#define LEVEL_UNITY_Q16 (0x7fff << 16)
#define VOL_RANGE_DB 69.0f
#define VOL_STEP_LOW_DB 0.5f
#define VOL_STEP_HIGH_DB 0.8f
#define CODER_BASE_SHIFT 7
#define MAX_ATT_CODER_SHIFT 8
enum Level_laws { LAW_VOL, LEVEL_LAWS_NB };
static int32_t levelTab[LEVEL_LAWS_NB][LEVEL_STEPS+1];
#include "ext_level.inc"
// planned firmware: levelPos on a Q16 amplitude
static int32_t levelPosQ16(uint8_t law,int32_t a){
    if(a<=0){return 0;}
    const int32_t* t=levelTab[law];
    if(a>=t[LEVEL_STEPS-1]){return (LEVEL_STEPS-1)<<LEVEL_POS_SHIFT;}
    int32_t lo=0,hi=LEVEL_STEPS-1;
    while(hi-lo>1){ const int32_t m=(lo+hi)>>1; if(t[m]<=a){lo=m;}else{hi=m;} }
    return (lo<<LEVEL_POS_SHIFT)+(int32_t)((((int64_t)(a-t[lo]))<<LEVEL_POS_SHIFT)/(t[hi]-t[lo]));
}
static int32_t clampPos(int32_t p){return p<0?0:(p>LEVEL_POS_MAX?LEVEL_POS_MAX:p);}
struct Lfm{int32_t c[4],a[4];};
// returns out0 (as today) and out1 (planned)
static void setLfm(const Lfm& l,const int32_t in[4],int32_t* o0,int32_t* o1){
    int32_t g=(l.c[0]<<CODER_BASE_SHIFT)+((in[0]*l.a[0])>>MAX_ATT_CODER_SHIFT);
    int32_t iv=((l.c[1]+l.c[2]+l.c[3])<<CODER_BASE_SHIFT)+((in[1]*l.a[1]+in[2]*l.a[2]+in[3]*l.a[3])>>MAX_ATT_CODER_SHIFT);
    if(iv>32767)iv=32767; if(iv<-32768)iv=-32768;
    int32_t v=(iv*g)>>15; if(v>32767)v=32767; if(v<-32768)v=-32768; *o0=v;
    const int64_t p=(int64_t)levelLaw(LAW_VOL,clampPos(iv))*levelLaw(LAW_VOL,clampPos(g));   // amplitudes Q16 x Q16 (unity 0x7fff<<16 each)
    *o1=levelPosQ16(LAW_VOL,(int32_t)(p>>31));                                                // Q16 amplitude of the product (/2^15)
}
static double db(double x){return 20*log10(x);}
static double lawDb(int32_t pos){int32_t a=levelLaw(LAW_VOL,pos);return a>0?db(a/(double)LEVEL_UNITY_Q16):-999;}
// voice wave input: position = coder<<LEVEL_POS_SHIFT + input*att>>8 (shift 0)
static double voiceDb(int32_t coder,int32_t att,int32_t in){return lawDb(clampPos((coder<<LEVEL_POS_SHIFT)+((in*att)>>MAX_ATT_CODER_SHIFT)));}
// 1.5b reference: linear amplitudes, LFM gain 70, LFO 255/120, voice att 30
static int32_t lfmOld(int32_t e,int32_t s){int32_t g=(e*70)>>8;int32_t iv=(255<<7)+((s*120)>>8);if(iv>32767)iv=32767;iv=(iv*g)>>15;return iv;}
int main(){
    fillLevelTab(levelTab[LAW_VOL],VOL_RANGE_DB,VOL_STEP_LOW_DB,VOL_STEP_HIGH_DB);
    const double xs[]={1,0.7,0.5,0.3,0.1,0.03};
    // search: LFO input coder c1 and attenuator a1 of output 1, voice att 256, so that the top / bottom match 1.5b at ADSR 100 %
    const double oT=db(lfmOld(32767,32767)*30/256.0/32767), oB=db(lfmOld(32767,-32767)*30/256.0/32767);
    int bc=0,ba=0; double be=1e9;
    for(int c=0;c<256;c++)for(int a=0;a<=256;a++){
        Lfm l={{0,c,0,0},{256,a,0,0}}; int32_t in[4]={levelPos(LAW_VOL,32767),32767,0,0},o0,o1t,o1b;
        setLfm(l,in,&o0,&o1t); in[1]=-32767; setLfm(l,in,&o0,&o1b);
        double e=fabs(voiceDb(0,255,o1t)-oT)+fabs(voiceDb(0,255,o1b)-oB); if(e<be){be=e;bc=c;ba=a;}
    }
    printf("J simulation: LFM output 1 (level) = levelPos(levelLaw(mix) x levelLaw(gain)), law LAW_VOL\n");
    printf("voice 2 of OLD_TEST: LFM input 0 = ADSR (position, att 256), input 1 = LFO sine (coder c1, att a1), voice wave coder 0\n");
    printf("search for output 1 (voice att 255 = MAX_CODER_VAL: coderAmpAtt of sound3 is a uint8_t): c1 = %d, a1 = %d (error %.2f dB at ADSR 100 %%)\n\n",bc,ba,be);
    printf("ADSR output (amplitude %%): voice level at LFO top / bottom, dB (tremolo depth)\n");
    for(double x: xs){
        int32_t e=(int32_t)lround(x*32767), ep=levelPos(LAW_VOL,e);
        double o1=lfmOld(e,32767)*30/256.0, o2=lfmOld(e,-32767)*30/256.0;
        Lfm k={{0,255,0,0},{256,28,0,0}}; int32_t in[4]={ep,32767,0,0},a0,a1,b0,b1;
        setLfm(k,in,&a0,&a1); in[1]=-32767; setLfm(k,in,&b0,&b1);
        double kT=voiceDb(0,151,a0),kB=voiceDb(0,151,b0);
        Lfm n={{0,bc,0,0},{256,ba,0,0}}; in[1]=32767; setLfm(n,in,&a0,&a1); in[1]=-32767; setLfm(n,in,&b0,&b1);
        double nT=voiceDb(0,255,a1),nB=voiceDb(0,255,b1);
        printf("  %3.0f %% : 1.5b %6.1f / %6.1f (%4.1f) ; 1.5c out0 %6.1f / %6.1f (%4.1f) ; out1 %6.1f / %6.1f (%4.1f)\n",x*100,
            db(o1/32767),db(o2/32767),db(o1/o2),kT,kB,kT-kB,nT,nB,nT-nB);
    }
    // precision of the round trip levelPos(levelLaw) and of the product
    double mx=0; for(int32_t p=1;p<=LEVEL_POS_MAX;p++){int32_t q=levelPosQ16(LAW_VOL,levelLaw(LAW_VOL,p)); int32_t top=(LEVEL_STEPS-1)<<LEVEL_POS_SHIFT; int32_t r=p>top?top:p; if(fabs(q-r)>mx)mx=fabs(q-r);}
    printf("\nround trip levelPosQ16(levelLaw(p)) - p: at most %.0f position(s) (1 step = %d)\n",mx,1<<LEVEL_POS_SHIFT);
    // gain unity: out1 = mix (identity), gain 0: out1 = 0
    int32_t worst=0; for(int32_t m=0;m<=LEVEL_POS_MAX;m+=7){Lfm l={{255,0,0,0},{0,256,0,0}};int32_t in[4]={0,m,0,0},o0,o1;setLfm(l,in,&o0,&o1);int32_t top=(LEVEL_STEPS-1)<<LEVEL_POS_SHIFT; int32_t g=levelLaw(LAW_VOL,255<<7); (void)g; int32_t d=abs(o1-(m>top?top:m)); if(d>worst)worst=d;}
    printf("gain coder 255 (position 32640, %.2f dB): out1 - mix at most %d positions\n",lawDb(255<<7),worst);
}
