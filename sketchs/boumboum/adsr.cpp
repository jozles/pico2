// ADSR envelopes: settings (setAdsrXxx), rc curve and duration tables (fillDur), handler of the 1 kHz interrupt (adsrHandler)
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "pico/stdlib.h"
#include "const.h"
#include "util.h"
#include "adsr.h"
#include "input_tables_management.h"
#include "frequences.h"
#include "sound_level_management.h"
#include "leds.h"
#include "hardware/sync.h"

#define ONE_Q16     65536
#define RC_SAMPLES_NB  2048
#define P16 (1<<16) 
// shift applied to the 16-bit input value before it is added to the coder (the input is then attenuated by coderXxxAtt/256):
// 15 - log2(number of steps of the target scale): 8 sweeps the whole range of the durations (128 steps) with a full-scale input and a full attenuator, 9 sweeps half of it
#define ADSR_ATT_SHIFT  8       // durations: 128 steps, a full-scale input sweeps the whole range (same rule as the echo and the reverb)
#define ADSR_DEC_SHIFT  8
#define ADSR_SUS_SHIFT  8
#define ADSR_REL_SHIFT  8
#define ADSR_LEV_STAGE_SHIFT 15 // sustain level: levelLaw (Q16, unity 0x7fff << 16) >> 15 gives the 0..65534 scale of the stages
#define ADSR_RETRIGGER_FROM_LEVEL 1     // 1: a trigger that comes during a cycle starts the attack from the level reached (no sudden drop, no click) ; 0: always from 0

/* *******  extern  ******** */

extern volatile uint32_t millisCounter;
extern int16_t          ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern int16_t          ctl_output_id_chain[];
extern const uint32_t   yTableQ16[];                    // duration curve, shared with the echo and the reverb (miscControls.cpp)

/* *******  variables  ******** */

uint16_t adsrCoderAtt[MAX_ADSR];
uint16_t adsrCoderDec[MAX_ADSR];
uint16_t adsrCoderSus[MAX_ADSR];
uint16_t adsrCoderRel[MAX_ADSR];
uint16_t adsrCoderLev[MAX_ADSR];
uint16_t adsrCoderAttAtt[MAX_ADSR];
uint16_t adsrCoderDecAtt[MAX_ADSR];
uint16_t adsrCoderSusAtt[MAX_ADSR];
uint16_t adsrCoderRelAtt[MAX_ADSR];
uint16_t adsrCoderLevAtt[MAX_ADSR];
uint32_t adsrLev[MAX_ADSR];                                 // sustain level on the 0..65534 scale of the stages (coder + modulation, law LAW_VOL), computed by setAdsrLev
uint8_t  adsrStatus[MAX_ADSR];
uint32_t adsrDurAtt[MAX_ADSR];
uint32_t adsrDurDec[MAX_ADSR];
uint32_t adsrDurSus[MAX_ADSR];
uint32_t adsrDurRel[MAX_ADSR];
uint32_t adsrCurrEch[MAX_ADSR];
uint8_t  adsrLeds[MAX_ADSR];
bool     adsrLedsMask[MAX_ADSR];
int16_t  adsr_ctl_input_id[MAX_ADSR][ADSR_INPUTS_NB];
int16_t  adsr_ctl_output_id[MAX_ADSR][ADSR_OUTPUTS_NB];
static int16_t  adsrGateLast[MAX_ADSR];                    // gate of the previous tick, linked or not (ADSR_GATE is sent only when it changes)

int32_t  adsrScopeBufReal[MAX_ADSR*ADSR_SCOPE_BUFFER_LEN];  // real values
uint16_t adsrScopeBufPtr[MAX_ADSR];
bool     adsrScopeDisp[MAX_ADSR];

uint32_t    adsrTime=0;
uint32_t    adsrTimingInterval=1000/ADSR_SAMPLE_RATE;


void adsrInit()                     // (the input and output ids are set in init_objects_inputs/outputs)
{
    printf("%u adsr init\n",MAX_ADSR);
    for(uint8_t a=0;a<MAX_ADSR;a++){

        setAdsrDurCoders(a,ADSR_ATT,6,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(a,ADSR_DEC,28,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(a,ADSR_SUS,12,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(a,ADSR_REL,96,FULL_ATTENUATION_VALUE);
        setAdsrLevCoders(a,ADSR_MAX_LEVEL_CODERS,FULL_ATTENUATION_VALUE);
        adsrLeds[a]=WSLEDOFF|ADSR_WS_COL;
        adsrLedsMask[a]=true;
        adsrStatus[a]=ADSR_OFF;
        adsrCurrEch[a]=0;
        adsrGateLast[a]=0;                  // off: gate low, as the inputs at start-up
        adsrScopeBufPtr[a]=0;

    }
    setWsLeds(adsrLeds,ADSR_FIRST_LED,ADSR_WS_2SHOW,adsrLedsMask);
}

uint32_t stepTableQ16[DUR_ECH_NB];      // reading step of the rc curve for every duration (Q16)
// rc curve, 0 to ~65532 (internal scale ; converted to the int16 scale only once, after the switch of adsrHandler)
uint16_t rcCurve[RC_SAMPLES_NB];        
const uint32_t stepMinQ16 = 32768;                    // 0.5 in Q16
const uint32_t stepMaxQ16 = (RC_SAMPLES_NB << 16);    // RC_SAMPLES_NB in Q16

void fillDur(void)
{
    // stepTableQ16: the DUR_ECH_NB linear values turned into a roughly logarithmic curve, easier to set with a coder
    // yTableQ16 comes from an Excel sheet
    for (uint32_t d = 0; d < DUR_ECH_NB; d++) {
        uint32_t y = yTableQ16[d];
        if (y == 0) y = 1;

        // step in Q16 = (RC_SAMPLES_NB / y) in Q0
        // so stepQ16 = (RC_SAMPLES_NB << 16) / y
        stepTableQ16[d] = ((uint32_t)RC_SAMPLES_NB << 16) / y;
        //printf("%u %u\n",d,stepTableQ16[d]);
    }  


// rcCurve: approximation of the voltage of an RC capacitor
    
// general formula of the table
//  1) kQ16 sets the curvature
//  k = 1-(1-rate)^(1/RC_SAMPLES_NB)
//  kQ16 = round(k*65536)
//  ex: rate = 0.9 ; RC_SAMPLES_NB = 2048
//  k = 1-0.1^(1/2048) = 0.0011237
//  kQ16 = 73.64, i.e. 74
//  ex: rate = 0.91 ; RC_SAMPLES_NB = 2048
//  k = 1-0.09^(1/2048) = 0.001175
//  kQ16 = 77
//  ex: rate = 0.93 ; RC_SAMPLES_NB = 2048
//  k = 1-0.07^(1/2048) = 0.001297
//  kQ16 = 85
//  2) ONE_Q16_XX: the part of the curve that is covered
//  ONE_Q16=65536 ; ONE_Q16_xx = ONE_Q16 / rate
//  ex: rate = 0.9 ; ONE_Q16_09 = 65536 / 0.9 = 72817
//  ex: rate = 0.91 ; ONE_Q16_091 = 65536 / 0.91 = 72017 adjusted to 72440
//  ex: rate = 0.93 ; ONE_Q16_093 = 65536 / 0.93 = 70469 adjusted to 70858
//  the final value can be adjusted so that the last step comes as close as possible to 65536 (see the Excel sheet)
 
    #define ONE_Q16_90  72440 // 65536 / 0.905 ; 65536 * 1/0.90   
    #define ONE_Q16_93  70858
    #define ONE_Q16_RC ONE_Q16_93
    #define KQ16_90 77   // 2048 samples: 77 is the kQ16 of a rate of 0.91 (see 1) above)
    #define KQ16_93 85
    #define KQ16 KQ16_93

    uint32_t yQ16 = 0;    

    for (int i = 0; i < RC_SAMPLES_NB; i++)
    {
        uint32_t diff = ONE_Q16_RC - yQ16;
        uint32_t dy   = (uint32_t)(((uint64_t)diff * KQ16) >> 16);
        yQ16 += dy;
        if (yQ16 > ONE_Q16_RC) yQ16 = ONE_Q16_RC;

        uint32_t v = (uint32_t)(((uint64_t)yQ16 * 65535) >> 16);
        if(v > 65535){system_error("overflow rcCurve", v);}
        rcCurve[i] = (uint16_t)v;
        //printf("%i %u\n",i,rcCurve[i]);
    }
}


// compute: the duration of a stage (step of the reading of the rc curve), from the stored coders and the stored value of its input
void __not_in_flash_func(setAdsrDur)(uint8_t adsr,uint8_t adsrStage)
{
    uint32_t* vv;
    int32_t   coder,att;
    int16_t   id;
    uint8_t   shift;

    switch(adsrStage){
        case ADSR_ATT:vv=&adsrDurAtt[adsr];id=adsr_ctl_input_id[adsr][ATTK];coder=adsrCoderAtt[adsr];att=adsrCoderAttAtt[adsr];shift=ADSR_ATT_SHIFT;break;
        case ADSR_DEC:vv=&adsrDurDec[adsr];id=adsr_ctl_input_id[adsr][DECA];coder=adsrCoderDec[adsr];att=adsrCoderDecAtt[adsr];shift=ADSR_DEC_SHIFT;break;
        case ADSR_SUS:vv=&adsrDurSus[adsr];id=adsr_ctl_input_id[adsr][SUST];coder=adsrCoderSus[adsr];att=adsrCoderSusAtt[adsr];shift=ADSR_SUS_SHIFT;break;
        case ADSR_REL:vv=&adsrDurRel[adsr];id=adsr_ctl_input_id[adsr][RELE];coder=adsrCoderRel[adsr];att=adsrCoderRelAtt[adsr];shift=ADSR_REL_SHIFT;break;
        default:return;
    }
    *vv=stepTableQ16[ctlCombine(coder,att,ctl_input_val[id],shift,0,DUR_ECH_NB-1)];
}

// load the coders of a stage, then compute its duration (same model as setVoiceFilter)
void __not_in_flash_func(setAdsrDurCoders)(uint8_t adsr,uint8_t adsrStage,uint16_t coder,uint16_t coderAtt)
{
    const uint32_t irq=save_and_disable_interrupts();                       // the interrupt that updates the inputs computes the same value: no interleaving
    switch(adsrStage){
        case ADSR_ATT:adsrCoderAtt[adsr]=coder;adsrCoderAttAtt[adsr]=coderAtt;break;
        case ADSR_DEC:adsrCoderDec[adsr]=coder;adsrCoderDecAtt[adsr]=coderAtt;break;
        case ADSR_SUS:adsrCoderSus[adsr]=coder;adsrCoderSusAtt[adsr]=coderAtt;break;
        case ADSR_REL:adsrCoderRel[adsr]=coder;adsrCoderRelAtt[adsr]=coderAtt;break;
        default:restore_interrupts(irq);return;
    }
    setAdsrDur(adsr,adsrStage);
    restore_interrupts(irq);
}

// compute: the sustain level, from the stored coders and the stored value of the level input:
// position (coder << LEVEL_POS_SHIFT + attenuated input, as the other level inputs), then the law LAW_VOL, on the 0..65534 scale of the stages
void __not_in_flash_func(setAdsrLev)(uint8_t adsr)
{
    const int32_t coder=(adsrCoderLev[adsr]>ADSR_MAX_LEVEL_CODERS)?ADSR_MAX_LEVEL_CODERS:adsrCoderLev[adsr];
    const int32_t pos=ctlCombine(coder<<LEVEL_POS_SHIFT,adsrCoderLevAtt[adsr],ctl_input_val[adsr_ctl_input_id[adsr][LEVE]],0,0,LEVEL_POS_MAX);
    adsrLev[adsr]=(uint32_t)levelLaw(LAW_VOL,pos)>>ADSR_LEV_STAGE_SHIFT;
}

void __not_in_flash_func(setAdsrLevCoders)(uint8_t adsr,uint16_t coder,uint16_t coderAtt)
{
    const uint32_t irq=save_and_disable_interrupts();
    adsrCoderLev[adsr]=coder;
    adsrCoderLevAtt[adsr]=coderAtt;
    setAdsrLev(adsr);
    restore_interrupts(irq);
}

uint16_t adsrNext(uint32_t* currEchQ16,uint32_t stepQ16)    // next index in rcCurve, for the duration of the stage
{
    // step forward
    uint32_t next = *currEchQ16 + stepQ16;

    // clamp at the end of the curve
    uint32_t maxQ16 = ((RC_SAMPLES_NB-1) << 16);
    if (next >= maxQ16){next = maxQ16;}

    *currEchQ16 = next;

    // Q16 -> integer index
    return (uint16_t)(next >> 16);
}

static uint16_t adsrLastOut[MAX_ADSR];  // last output of every envelope, on the internal 0..65535 scale
static uint32_t adsrAttStart[MAX_ADSR]; // level from which the current attack starts

#ifdef TEST_IRQ_PROF
// slowest pass of one envelope in adsrHandler since the last console line (testIrqProfPrint, tests.cpp)
volatile uint32_t adsrProfMax=0;        // us
volatile uint32_t adsrProfLevelUs=0;    // time of the update_inputs of ADSR_SHAPE in that pass, us
volatile uint8_t  adsrProfAdsr=0, adsrProfStage=0, adsrProfFlags=0;
#endif

void __not_in_flash_func(adsrHandler)()
{
    if((millisCounter-adsrTime)>=adsrTimingInterval){
        adsrTime=millisCounter;
//uint32_t ints = save_and_disable_interrupts();gpio_put(TST_PIN,1);
        for(uint8_t a=0;a<MAX_ADSR;a++)
        {
#ifdef TEST_IRQ_PROF
            const uint32_t tA0=time_us_32();
            const uint8_t  stage0=adsrStatus[a];
            uint8_t        pflags=0;
            uint32_t       tLev=0;
#endif
            int16_t   bol=0;
            uint16_t  ov_=0;            // analog level output value
            uint32_t  ov0;
            uint32_t  o32;
            uint8_t*  as=&adsrStatus[a];
            uint16_t* ap=&adsrScopeBufPtr[a];
            if (__builtin_expect(*as != ADSR_OFF, 0)) {

                bol=0x7fff;
                const uint32_t lev=adsrLev[a];          // the stages work on the 0..65535 scale (halved once, at the end of the stages): setAdsrLev gives the level on this scale
                uint32_t* ce=&adsrCurrEch[a];            
                uint32_t  cx=*ce>>16;   // previous currEch
                bool ledChge=false;

                switch(*as){
                    case ADSR_ATT:
                        if(*ce==0){adsrAttStart[a]=ADSR_RETRIGGER_FROM_LEVEL?adsrLastOut[a]:0;adsrLeds[a]=WSLEDON|ADSR_WS_COL;ledChge=true;}   // first tick of an attack (every trigger sets *ce to 0)
                        cx=adsrNext(ce,adsrDurAtt[a]);
                        o32=adsrAttStart[a]+(((uint32_t)P16-adsrAttStart[a])*rcCurve[cx])/(uint32_t)P16;
                        ov_=(uint16_t)o32;

                        if (cx == RC_SAMPLES_NB-1) { *ce = 0; *as = ADSR_DEC;}
                        break;

                    case ADSR_DEC:
                        // values 1-x
                        cx=adsrNext(ce,adsrDurDec[a]);
                        ov0=rcCurve[cx];
                        o32=(uint32_t)P16-(((uint32_t)P16-lev)*ov0)/(uint32_t)P16;
                        ov_=(uint16_t)((o32>65535u)?65535u:o32);            // with a level near the top the result can reach 65536: it must not wrap to 0

                        if (cx == RC_SAMPLES_NB-1) {*ce = 0; *as = ADSR_SUS;}                        
                        break;

                    case ADSR_SUS:
                        cx=adsrNext(ce,adsrDurSus[a]);  // timing management                    
                        ov_=(uint16_t)lev;

                        if (cx == RC_SAMPLES_NB-1) { *ce = 0; *as = ADSR_REL;}
                        break;

                    case ADSR_REL:            
                        // values 1-x
                        cx=adsrNext(ce,adsrDurRel[a]);
                        ov0=rcCurve[cx];
                        ov_=(uint16_t)(lev-(lev*ov0)/(uint32_t)P16);

                        if (cx == RC_SAMPLES_NB-1) { *ce = 0; *as = ADSR_OFF;ov_=0;adsrLeds[a]=WSLEDOFF|ADSR_WS_COL;ledChge=true;} 
                        break;

                    default:break;
                }
                if(ledChge && a<ADSR_WS_2SHOW){setWsLeds(adsrLeds+a,ADSR_FIRST_LED+a,1,adsrLedsMask);}     // only the ADSR that have a LED
#ifdef TEST_IRQ_PROF
                if(ledChge){pflags|=ADSR_PROF_LED;}
#endif
                adsrLastOut[a]=ov_;     // kept for the next trigger
                ov_ >>= 1;      // single conversion from the internal ~0-65536 scale to the int16 scale used by update_inputs, done once for all four stages
                ov_ = (uint16_t)levelPos(LAW_VOL, ov_);    // rcCurvePos: the level inputs add positions (law LAW_VOL), so the amplitude curve is sent as the position that gives it
                
                // update connected level inputs
                int16_t in_lev_id=ctl_output_id_chain[adsr_ctl_output_id[a][ADSR_SHAPE]];
                if (__builtin_expect(in_lev_id != NO_LINK, 0)){
                    ov_ &= 0x7fff; // 15-bit mask (not a clip ; harmless: levelPos never goes beyond LEVEL_POS_MAX)
#ifdef TEST_IRQ_PROF
                    const uint32_t tL0=time_us_32();
                    update_inputs(in_lev_id,ov_);
                    tLev=time_us_32()-tL0;
                    pflags|=ADSR_PROF_LEVEL;
#else
                    update_inputs(in_lev_id,ov_);
#endif
                }

                adsrScopeBufReal[a*ADSR_SCOPE_BUFFER_LEN + *ap]=ov_;

                (*ap)++;  // until ADSR_OFF
            }
            else if(__builtin_expect(*ap!=0 && *ap<(ADSR_SCOPE_BUFFER_LEN-1),0)){       // clear of the end of the curve
                volatile int32_t* ab=&adsrScopeBufReal[a*ADSR_SCOPE_BUFFER_LEN];   // volatile: the loop must not become a call to memset, which is in flash (up to 190 us in the interrupt)
                for(uint16_t x=*ap;x<ADSR_SCOPE_BUFFER_LEN;x++){ab[x]=0;}
#ifdef TEST_IRQ_PROF
                pflags|=ADSR_PROF_SCOPE;
#endif
                *ap=0;adsrScopeDisp[a]=true;   
            }
        
            if(__builtin_expect(*ap>=ADSR_SCOPE_BUFFER_LEN,0)){*ap=0;adsrScopeDisp[a]=true;}
        
            // update connected bool inputs: only when the gate changes (an input linked meanwhile gets it at the next change)
            int16_t in_bool_id=ctl_output_id_chain[adsr_ctl_output_id[a][ADSR_GATE]];
            const bool gateChange=(bol != adsrGateLast[a]);
            adsrGateLast[a]=bol;            // kept even when nothing is linked: a new link gets the gate at the next change, not at once
            if (__builtin_expect(in_bool_id != NO_LINK && gateChange, 0)){
                update_inputs(in_bool_id,bol);
#ifdef TEST_IRQ_PROF
                pflags|=ADSR_PROF_GATE;
#endif
            }
#ifdef TEST_IRQ_PROF
            const uint32_t dA=time_us_32()-tA0;
            if(dA>adsrProfMax){adsrProfMax=dA;adsrProfAdsr=a;adsrProfStage=stage0;adsrProfFlags=pflags;adsrProfLevelUs=tLev;}
#endif
        }
//gpio_put(TST_PIN,0);restore_interrupts(ints);        
    }
}
