#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "frequences.h"
#include "util.h"
#include "const.h"
#include "input_tables_management.h"
#include "sound_level_management.h"
#include "hardware/sync.h"

#define LEVEL_POS_DIV_SHIFT  (32 - 1 - LEVEL_POS_SHIFT)     // levelPosQ16: the numerator << LEVEL_POS_SHIFT must fit in 31 bits

extern Voice voices[MAX_VOICES];
extern int16_t ctl_input_val[TOTAL_INPUTS_ID_REAL];

int32_t  genSynthLevel=LEVEL_UNITY_Q16;                    // general level of the synth, Q16 (law LAW_VOL): computed by setSynthLevel, read once per buffer by fillVoiceBuffer
uint16_t genSynthLevelCoder=GL_CODER_INIT;                // general level coder (GLCODER), 0..LEVEL_STEPS-1
uint16_t genSynthLevelAttCoder=0;                         // attenuator of the general level input (GLCODERATT), 0..MAX_ATT_CODER_VAL

uint8_t stepAmpl=MAX_16B_LINEAR_VALUE/16;     // number of steps per 3 dB
uint16_t amplLevel[MAX_16B_LINEAR_VALUE];     // old law, 3 dB steps: still used by the ADSR sustain (to replace with the ADSR work)

static int32_t levelTab[LEVEL_LAWS_NB][LEVEL_STEPS+1];   // amplitude of every step of every law, Q16 ; one more entry (= the top step) for the interpolation above the top step


// *************************** tables *******************************

void showAmplIncr(){
  printf("  intervalles d'amplitude (gain, loi a 3 dB)\n");
  for(uint8_t i=0;i<MAX_16B_LINEAR_VALUE;i++){
      printf("%d %d\n",i,amplLevel[i]);
  }
  printf("\n");
}

void showLevelLaws(){                                                                   // dB of every step of the level laws (TEST_SYNTH_LEVEL)
  static const char* lawNames[LEVEL_LAWS_NB]={"VOL","FX"};
  for(uint8_t law=0;law<LEVEL_LAWS_NB;law++){
      printf("  law %s: step Q16 dB\n",lawNames[law]);
      for(uint8_t k=0;k<LEVEL_STEPS;k++){
          const int32_t a=levelTab[law][k];
          const float   db=(a>0)?20.0f*log10f((float)a/(float)LEVEL_UNITY_Q16):-999.0f;
          const int     dbx100=(int)lroundf(db*100.0f);                                  // no float printf: it needs a lot of stack
          printf("  %2u %10ld %s%d.%02d\n",k,(long)a,(dbx100<0)?"-":"",abs(dbx100)/100,abs(dbx100)%100);
      }
  }
}

// dB of step k (1..LEVEL_STEPS-1) of a law: cubic (Hermite) curve from -rangeDb at step 1 to 0 dB at the top step,
// whose slope gives a first step of lowDb and a last step of highDb (slopes in dB per step)
static float levelDb(uint8_t k,float rangeDb,float lowDb,float highDb){
    const float n=(float)(LEVEL_STEPS-2);                                               // steps from step 1 to the top step
    const float x=(float)(k-1)/n;                                                       // 0 at step 1, 1 at the top step
    const float x2=x*x, x3=x2*x;
    return -rangeDb*(2.0f*x3-3.0f*x2+1.0f)+lowDb*n*(x3-2.0f*x2+x)+highDb*n*(x3-x2);
}

static void fillLevelTab(int32_t* t,float rangeDb,float lowDb,float highDb){
    t[0]=0;                                                                             // step 0: off
    for(uint8_t k=1;k<LEVEL_STEPS-1;k++){
        t[k]=(int32_t)lroundf((float)LEVEL_UNITY_Q16*powf(10.0f,levelDb(k,rangeDb,lowDb,highDb)/20.0f));
    }
    t[LEVEL_STEPS-1]=t[LEVEL_STEPS]=LEVEL_UNITY_Q16;                                    // top step: unity gain, exactly
}

// amplitude (Q16) of a position 0..LEVEL_POS_MAX: linear interpolation between two steps of the law
int32_t __not_in_flash_func(levelLaw)(uint8_t law,int32_t pos){
    if(pos<=0){return 0;}
    if(pos>LEVEL_POS_MAX){pos=LEVEL_POS_MAX;}
    const int32_t* t=levelTab[law];
    const int32_t  i=pos>>LEVEL_POS_SHIFT;
    const int32_t  f=pos&((1<<LEVEL_POS_SHIFT)-1);
    return t[i]+(int32_t)(((int64_t)(t[i+1]-t[i])*f)>>LEVEL_POS_SHIFT);
}

// inverse of levelLaw: position 0..LEVEL_POS_MAX whose amplitude is a (Q16, 0..LEVEL_UNITY_Q16, the scale of levelLaw)
// used by the level output of the LFM (setLfm, miscControls.cpp): product of 2 amplitudes, kept in Q16 for the low levels
int32_t __not_in_flash_func(levelPosQ16)(uint8_t law,int32_t a){
    if(a<=0){return 0;}
    const int32_t* t=levelTab[law];
    if(a>=t[LEVEL_STEPS-1]){return (LEVEL_STEPS-1)<<LEVEL_POS_SHIFT;}                 // unity gain: the top step
    int32_t lo=0,hi=LEVEL_STEPS-1;                                                      // t[lo] <= a < t[hi]
    while(hi-lo>1){
        const int32_t m=(lo+hi)>>1;
        if(t[m]<=a){lo=m;}else{hi=m;}
    }
    const uint32_t num=(uint32_t)(a-t[lo]), den=(uint32_t)(t[hi]-t[lo]);
    const int      sh=(den>>LEVEL_POS_DIV_SHIFT)?(32-__builtin_clz(den>>LEVEL_POS_DIV_SHIFT)):0;   // both scaled down: num << LEVEL_POS_SHIFT fits in 32 bits
    const int32_t  f=(int32_t)(((num>>sh)<<LEVEL_POS_SHIFT)/(den>>sh));               // position inside the step, 0..511: hardware 32-bit division
    return (lo<<LEVEL_POS_SHIFT)+f;
}

// inverse of levelLaw: position 0..LEVEL_POS_MAX whose amplitude is ampl (0..0x7fff, amplitude scale of the inputs)
// used by the ADSR (rcCurvePos): its curve, made for an amplitude, is sent as the position that gives this amplitude
int32_t __not_in_flash_func(levelPos)(uint8_t law,int32_t ampl){
    if(ampl<=0){return 0;}
    return levelPosQ16(law,(ampl<0x7fff?ampl:0x7fff)<<16);                             // Q16, as the table
}

void fillAmplIncr(){          // fonctionne avec stepAmpl mini 2 !!!

    amplLevel[0]=0;

    uint8_t j=1;
    uint8_t i=1;
    while(i<MAX_16B_LINEAR_VALUE){
        amplLevel[i]=(uint16_t)roundf(32767.0f*powf(2.0f,(float)(i-(MAX_16B_LINEAR_VALUE-1))/stepAmpl));   // top step = 0x7fff, 3 dB steps below
        j++;if(j>=stepAmpl){j=0;}
        i++;     
    }

    assert(amplLevel[MAX_16B_LINEAR_VALUE-1] <= 32767);

    fillLevelTab(levelTab[LAW_VOL],VOL_RANGE_DB,VOL_STEP_LOW_DB,VOL_STEP_HIGH_DB);   // waves, voice gain, general level
    fillLevelTab(levelTab[LAW_FX],FX_RANGE_DB,FX_STEP_LOW_DB,FX_STEP_HIGH_DB);        // echo and reverb sends and returns
  //showAmplIncr();
}
// ***************** glide of the level set by the coder *****************
// A coder step is a sudden jump of the level: even with the 11.6 ms ramp of the renderer it leaves a faint crackle on a pure tone.
// The level given by the coder therefore glides (two one-pole low-passes in cascade, one step per ms, about 50 ms from 10 % to 90 %).
// The modulation (LFO, ADSR) is added after the glide and stays fast.

#define GLIDE_TAU_MS    16                                    // time constant of each pole
#define GLIDE_K         (65536/(GLIDE_TAU_MS+1))              // coefficient per ms, Q16
#define GLIDE_TICK_US   1000                                  // the glide advances by one step every ms, whatever the rate of the caller
#define GLIDE_START_MS  1500                                  // no glide during the start-up: the demo and the presets must sound at once

static int32_t  glideS1[MAX_VOICES][BASIC_WAVES_NB+1];        // Q16, first pole
static int32_t  glideS2[MAX_VOICES][BASIC_WAVES_NB+1];        // Q16, second pole
static int16_t  glideBase[MAX_VOICES][BASIC_WAVES_NB+1];      // smoothed position used by setVoiceAmpl() (the glide works on the positions: even steps in dB)
static bool     glideEnabled=false;
static uint16_t glideTicks=0;
#define GLIDE_HALF_Q16  (1<<15)                               // half a level unit in Q16: rounding, and end of the glide
static int32_t  glideTgt[MAX_VOICES][BASIC_WAVES_NB+1];       // Q16, level given by the coder: computed once, when the coder changes
static uint8_t  glideActive[MAX_VOICES];                      // bit item set: this level is still gliding
static_assert(BASIC_WAVES_NB+1<=8,"glideActive holds one bit per item in a uint8_t");

uint16_t voiceAmplCoder(const Voice* v,uint8_t item){                                   // coder of a wave (item 0..5) or of the voice gain (item 6)
    return (item==BASIC_WAVES_NB)?(uint16_t)v->coderGenAmpl:(uint16_t)v->coderWaveAmpl[item];
}

uint16_t voiceAmplAtt(const Voice* v,uint8_t item){                                     // attenuator of the same
    return (item==BASIC_WAVES_NB)?(uint16_t)v->coderGenAmplAtt:(uint16_t)v->coderWaveAmplAtt[item];
}

static inline int32_t levelOf(const Voice* v,uint8_t item){                             // position given by the coder of a wave or of the voice gain (0..LEVEL_POS_MAX)
    const uint16_t c=voiceAmplCoder(v,item);
    return (int32_t)((c<LEVEL_STEPS)?c:(LEVEL_STEPS-1))<<LEVEL_POS_SHIFT;
}

static inline int32_t baseLevel(const Voice* v,uint8_t item){
    return glideEnabled?(int32_t)glideBase[v-voices][item]:levelOf(v,item);
}

/*/ compute: the target level of a wave (item 0..5) or of the voice gain (item 6), from the stored coders and the stored value of its input
void __not_in_flash_func(setVoiceAmpl)(Voice* v,uint8_t item){                          // fitted for waves & genAmpl gain control !!

    const int32_t amplMax=32767;                                                        // waves and genAmpl are both int16_t (0..0x7fff)
    const uint8_t shift=MAX_ATT_CODER_SHIFT;
    const int32_t valeur=ctl_input_val[v->voice_ctl_input_id[VSPW+item]];               // the amplitude inputs are laid out from VSPW on: VSPW + wave number (6 = gain)

    if(item==BASIC_WAVES_NB){                                                           // gain of the voice
        int32_t v0=(valeur*v->coderGenAmplAtt)>>shift;                                  // multiply, then shift: the old cast to int16_t truncated the product before the shift
        int32_t v1=baseLevel(v,item)+v0;
        if(v1<0){v1=0;}
        if(v1>amplMax){v1=amplMax;}
        v->genAmpl=(int16_t)v1;                                                         // clamped above
    }
    else if(item<BASIC_WAVES_NB)                                                        // waves
    {
        int32_t vat=v->coderWaveAmplAtt[item];
        int32_t v0=(valeur*vat)>>shift;                                                 // signed multiply and arithmetic shift, no overflow while vat <= MAX_ATT_CODER_VAL
        int32_t v1=baseLevel(v,item)+v0;
        if(v1<0){v1=0;}                                                                 // clipping
        if(v1>amplMax){v1=amplMax;}

        //v->waveAmplChge[item]=true;
        v->newBasicWaveAmpl[item]=(int16_t)v1;                                          // 0 -> (0x7fff), already clamped above
    }
}*/

// compute: the target level of a wave (item 0..5) or of the voice gain (item 6), from the stored coders and the stored value of its input
// the input is added to the position of the coder (shift 0), then the law LAW_VOL gives the amplitude, Q16
void __not_in_flash_func(setVoiceAmpl)(Voice* v,uint8_t item){                          // fitted for waves & genAmpl gain control !!

    const int16_t valeur=ctl_input_val[v->voice_ctl_input_id[VSPW+item]];               // the amplitude inputs are laid out from VSPW on: VSPW + wave number (6 = gain)

    if(item==BASIC_WAVES_NB){                                                           // gain of the voice
        const int32_t pos=ctlCombine(baseLevel(v,item),v->coderGenAmplAtt,valeur,0,0,LEVEL_POS_MAX);
        v->genAmpl=levelLaw(LAW_VOL,pos);
    }
    else if(item<BASIC_WAVES_NB){                                                       // waves
        const int32_t pos=ctlCombine(baseLevel(v,item),v->coderWaveAmplAtt[item],valeur,0,0,LEVEL_POS_MAX);
        v->newBasicWaveAmpl[item]=levelLaw(LAW_VOL,pos);
    }
}

// load the coders of a wave (item 0..5) or of the voice gain (item 6), then compute the level (same model as setVoiceFilter)
void __not_in_flash_func(setVoiceAmplCoders)(Voice* v,uint8_t item,uint16_t coder,uint16_t coderAtt){   // fitted for waves & genAmpl gain control coders !!

    const uint32_t irq=save_and_disable_interrupts();                                   // the ADSR/LFO interrupt computes the same level: no interleaving
    if(item==BASIC_WAVES_NB){
        v->coderGenAmpl=(int16_t)coder;
        v->coderGenAmplAtt=(int16_t)coderAtt;
    }
    else if(item<BASIC_WAVES_NB){
        v->coderWaveAmpl[item]=coder;
        v->coderWaveAmplAtt[item]=coderAtt;
    }
    
    if(glideEnabled){                                                                   // new target: computed once here, the glide moves towards it
        glideTgt[v-voices][item]=levelOf(v,item)<<16;
        glideActive[v-voices]|=(uint8_t)(1u<<item);
    }
    setVoiceAmpl(v,item);
    restore_interrupts(irq);
}

/*static void __not_in_flash_func(glideStep)(){                                           // one millisecond of glide
    if(!glideEnabled){
        if(++glideTicks>=GLIDE_START_MS){                                               // end of the start-up: the glide starts from the current coder levels
            for(uint8_t v=0;v<MAX_VOICES;v++){
                for(uint8_t item=0;item<=BASIC_WAVES_NB;item++){
                    const int32_t lev=levelOf(&voices[v],item);
                    glideS1[v][item]=glideS2[v][item]=lev<<16;
                    glideBase[v][item]=(int16_t)lev;
                }
            }
            glideEnabled=true;
        }
        return;
    }
    for(uint8_t v=0;v<MAX_VOICES;v++){
        for(uint8_t item=0;item<=BASIC_WAVES_NB;item++){
            const int32_t tgt=levelOf(&voices[v],item)<<16;
            int32_t s1=glideS1[v][item];
            int32_t s2=glideS2[v][item];
            s1+=(int32_t)(((int64_t)(tgt-s1)*GLIDE_K)>>16);
            s2+=(int32_t)(((int64_t)(s1-s2)*GLIDE_K)>>16);
            glideS1[v][item]=s1;
            glideS2[v][item]=s2;
            const int16_t b=(int16_t)((s2+0x8000)>>16);                                 // rounded to the nearest integer
            if(b!=glideBase[v][item]){
                glideBase[v][item]=b;
                setVoiceAmpl(&voices[v],item);                                          // new target with the new base level
            }
        }
    }
}*/
static void __not_in_flash_func(glideStep)(){                                           // one millisecond of glide: only the levels still moving
    if(!glideEnabled){
        if(++glideTicks>=GLIDE_START_MS){                                               // end of the start-up: the glide starts from the current coder levels
            for(uint8_t v=0;v<MAX_VOICES;v++){
                for(uint8_t item=0;item<=BASIC_WAVES_NB;item++){
                    const int32_t lev=levelOf(&voices[v],item);
                    glideS1[v][item]=glideS2[v][item]=glideTgt[v][item]=lev<<16;
                    glideBase[v][item]=(int16_t)lev;
                }
                glideActive[v]=0;
            }
            glideEnabled=true;
        }
        return;
    }
    for(uint8_t v=0;v<MAX_VOICES;v++){
        uint8_t act=glideActive[v];
        if(act==0){continue;}                                                           // nothing moves on this voice
        for(uint8_t item=0;item<=BASIC_WAVES_NB;item++){
            if((act&(1u<<item))==0){continue;}
            const int32_t tgt=glideTgt[v][item];
            int32_t s1=glideS1[v][item];
            int32_t s2=glideS2[v][item];
            s1+=(int32_t)(((int64_t)(tgt-s1)*GLIDE_K)>>16);
            s2+=(int32_t)(((int64_t)(s1-s2)*GLIDE_K)>>16);
            const int32_t d1=tgt-s1;
            const int32_t d2=tgt-s2;
            if(d1<GLIDE_HALF_Q16 && d1>-GLIDE_HALF_Q16 && d2<GLIDE_HALF_Q16 && d2>-GLIDE_HALF_Q16){    // arrived: both poles round to the target
                s1=s2=tgt;
                act&=(uint8_t)~(1u<<item);
            }
            glideS1[v][item]=s1;
            glideS2[v][item]=s2;
            const int16_t b=(int16_t)((s2+GLIDE_HALF_Q16)>>16);                         // rounded to the nearest integer
            if(b!=glideBase[v][item]){
                glideBase[v][item]=b;
                setVoiceAmpl(&voices[v],item);                                          // new target with the new base level
            }
        }
        glideActive[v]=act;
    }
}

void __not_in_flash_func(ampGlideTick)(){                                               // call it from any interrupt running at 1 kHz or faster
    static uint32_t last=0;
    static bool     started=false;
    const uint32_t  now=time_us_32();
    if(!started){started=true;last=now;return;}
    uint32_t n=(now-last)/GLIDE_TICK_US;                                                // whole milliseconds elapsed since the last step
    if(n==0){return;}
    if(n>8){n=8;last=now;}                                                              // after a long pause: do not catch up
    else{last+=n*GLIDE_TICK_US;}
    while(n--){glideStep();}
}

// ***************** general level of the synth *****************
// coders GLCODER (level, 0..LEVEL_STEPS-1) and GLCODERATT (attenuator of the level input): active in every menu, always at the same place
// genSynthLevel (Q16, law LAW_VOL) multiplies the whole mix (voices, echo and reverb) at the end of fillVoiceBuffer, with a ramp over the buffer
// there is no general level input yet: its value is taken as 0

// compute only: the general level, from the stored coders
void __not_in_flash_func(setSynthLevel)()
{
    const int16_t input=0;                                                              // no general level input yet
    const int32_t c=(genSynthLevelCoder<LEVEL_STEPS)?genSynthLevelCoder:(LEVEL_STEPS-1);
    const int32_t pos=ctlCombine(c<<LEVEL_POS_SHIFT,genSynthLevelAttCoder,input,0,0,LEVEL_POS_MAX);   // the input is added to the position
    genSynthLevel=levelLaw(LAW_VOL,pos);
}

// load the coders of the general level, then compute it
void __not_in_flash_func(setSynthLevelCoders)(uint16_t coder,uint16_t coderAtt)
{
    const uint32_t irq=save_and_disable_interrupts();
    genSynthLevelCoder=coder;
    genSynthLevelAttCoder=coderAtt;
    setSynthLevel();
    restore_interrupts(irq);
}
