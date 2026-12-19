// ADSR envelopes: settings (setAdsrXxx), shapes of the stages (setAdsrShapeCoders), duration table (fillDur), handler of the 1 kHz interrupt (adsrHandler)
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

/* =====================================================================================================
   ADSR envelopes: how they work (see also ctl_values.h § 2.c, § 3.d, § 3.e, § 6.c and menu_doc.h, adsrl)
   -----------------------------------------------------------------------------------------------------
   1. Objects: MAX_ADSR envelopes. Inputs (adsr_ctl_input_id): start (A_START), stop (A_STOP), the 4
      durations and the sustain level, each with a coder and an attenuator. Outputs (adsr_ctl_output_id):
      ADSR_SHAPE (the envelope, as a level position 0..LEVEL_POS_MAX) and ADSR_GATE (0 or 0x7fff, high
      while the envelope runs, sent only when it changes).

   2. Stages: ADSR_OFF -> ADSR_ATT -> ADSR_DEC -> ADSR_SUS -> ADSR_REL -> ADSR_OFF (AdsrStates, adsr.h).
      - every stage reads its curve with an index in Q16 over 0..RC_SAMPLES_NB-1, moved forward at each
        tick by stepTableQ16[duration] (fillDur, from yTableQ16: 2 ms to 13.1 s) ;
      - attack: from the start level (0, or the level reached with ADSR_M_FROM_LEVEL) to the top ;
      - decay: from the top to the sustain level ; sustain: held for its duration, or while the gate is
        high in gate mode ; release: from adsrRelStart (the sustain level, or the level reached when the
        gate falls or a stop comes) to 0.

   3. Modes (AdsrModes, one bit each in adsrMode, toggled by the switches of coders 1 to 4 of the menu):
      R auto-retrig (a new cycle at the end of the release), M masking (starts ignored during a cycle),
      G gate (release when the start input falls ; with both edges as trigger there is no gate end:
      trig), L attack from the level reached (otherwise from 0). Start-up: ADSR_MODE_INIT (L only).
      Stop input (adsrStop): release at once from the level reached, no auto-retrig at its end.

   4. Shapes of the attack, the decay and the release (AdsrShapes, setAdsrShapeCoders):
      0 rc with creux, 1 half sine with creux, 2 steps ; creux coder 0..ADSR_CREUX_CODER_MAX, centre
      ADSR_CREUX_SIDE = straight line, 1/ADSR_CREUX_UNIT per detent ; the decay and the release read the
      shape as a mirror (1 - shape). The shapes are computed on the amplitude, then levelPos (LAW_VOL)
      turns the result into the position sent on ADSR_SHAPE.
      Tables: adsrShapeFlash[shape][creux][ADSR_SHAPE_TAB_LEN+1] (adsr_shape_tables.cpp, generated on PC
      by adsr_shape_gen.cpp: run it again when a formula or one of its constants changes), kept in flash ;
      a shape or creux coder only changes the pointer adsrShapeTab[adsr][stage] ; adsrShapeVal reads the
      flash directly from the interrupt, with a linear interpolation between two points.

   5. Scales: the stages work on 0..65535 (P16), the sustain level comes from setAdsrLev (law LAW_VOL,
      >> ADSR_LEV_STAGE_SHIFT) ; the result is halved once, then levelPos gives the position.

   6. Timing: adsrHandler runs in the 1 kHz interrupt (util.cpp), every adsrTimingInterval ms
      (ADSR_SAMPLE_RATE) ; it is in RAM (__not_in_flash_func) and must call nothing that is in flash,
      except the reading of the shape tables. adsrStart and adsrStop are called by update_inputs in the
      same interrupt. The LED of an ADSR is coded here when its stage changes (setWsLeds).

   7. Menu (menus.cpp, ADSRL____): coders 1-4 durations, 5-8 their attenuators, 9/10 shape/creux of the
      decay, 11/12 of the release, 15/16 of the attack, 17 sustain level ; 4 ADSR per page.
   ===================================================================================================== */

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
#define ADSR_MODE_INIT  (1<<ADSR_M_FROM_LEVEL)  // start-up mode: trig, no auto-retrig, no masking, attack from the level reached (the former behaviour)
#define ADSR_TAB_MUL_Q16 (((ADSR_SHAPE_TAB_LEN<<16)+(RC_SAMPLES_NB-1)/2)/(RC_SAMPLES_NB-1))   // reading index (Q16, 0..RC_SAMPLES_NB-1) -> table position (Q16, 0..ADSR_SHAPE_TAB_LEN)
#define ADSR_SHAPE_INIT ADSR_SH_RC
#define ADSR_CREUX_INIT (ADSR_CREUX_SIDE+ADSR_CREUX_UNIT)   // creux +1: the rc of v1.5d

/* *******  extern  ******** */

extern volatile uint32_t millisCounter;
extern int16_t          ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern int16_t          ctl_output_id_chain[];
extern const uint32_t   yTableQ16[];                    // duration curve, shared with the echo and the reverb (miscControls.cpp)
extern const uint16_t   adsrShapeFlash[ADSR_SHAPES_NB][ADSR_CREUX_CODER_MAX+1][ADSR_SHAPE_TAB_LEN+1];   // tables of the shapes (adsr_shape_tables.cpp, generated on PC)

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
uint8_t  adsrMode[MAX_ADSR];                                // modes, one bit per AdsrModes (adsr.h), toggled by adsrModeSwitch
static bool     adsrGateOn[MAX_ADSR];                      // start input high (between the edge "on" and the edge "off" of adsrStart)
static bool     adsrStopped[MAX_ADSR];                     // stop input: no auto-retrig at the end of the release (cleared by the next start)
static bool     adsrNoGateEnd[MAX_ADSR];                   // the start input triggers on both edges: no gate end, the gate mode works as trig
static int16_t  adsrGateLast[MAX_ADSR];                    // gate of the previous tick, linked or not (ADSR_GATE is sent only when it changes)
uint16_t adsrCoderShape[ADSR_SHAPE_STAGES][MAX_ADSR];      // shape coder of the attack, the decay and the release (AdsrShapes) ; [stage][adsr]: one array per menu coder
uint16_t adsrCoderCreux[ADSR_SHAPE_STAGES][MAX_ADSR];      // creux coder, 0..ADSR_CREUX_CODER_MAX, straight line at ADSR_CREUX_SIDE
static const uint16_t* adsrShapeTab[MAX_ADSR][ADSR_SHAPE_STAGES];  // rising shape of a stage, 0..65535: a table of adsrShapeFlash, set by setAdsrShapeCoders, read by adsrShapeVal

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
        adsrMode[a]=ADSR_MODE_INIT;
        adsrGateOn[a]=false;
        adsrNoGateEnd[a]=false;
        adsrStopped[a]=false;
        adsrScopeBufPtr[a]=0;
        for(uint8_t ss=0;ss<ADSR_SHAPE_STAGES;ss++){setAdsrShapeCoders(a,ss,ADSR_SHAPE_INIT,ADSR_CREUX_INIT);}

    }
    setWsLeds(adsrLeds,ADSR_FIRST_LED,ADSR_WS_2SHOW,adsrLedsMask);
}

uint32_t stepTableQ16[DUR_ECH_NB];      // reading step of the curve of a stage for every duration (Q16)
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

}


// the table of the shape and the creux (adsr_shape_tables.cpp, computed on PC, in flash) becomes the table of the stage:
// one pointer, written at once (adsrHandler reads it in the 1 kHz interrupt)
void setAdsrShapeCoders(uint8_t a,uint8_t ss,uint16_t shape,uint16_t creux)
{
    if(a>=MAX_ADSR || ss>=ADSR_SHAPE_STAGES){return;}
    if(shape>=ADSR_SHAPES_NB){shape=ADSR_SHAPES_NB-1;}
    if(creux>ADSR_CREUX_CODER_MAX){creux=ADSR_CREUX_CODER_MAX;}
    adsrCoderShape[ss][a]=shape;
    adsrCoderCreux[ss][a]=creux;
    adsrShapeTab[a][ss]=adsrShapeFlash[shape][creux];
}

// value of the rising shape of a stage at the reading index ce (Q16, 0..RC_SAMPLES_NB-1), 0..65535 ; linear interpolation in the table
// the table is in flash: 2 neighbouring values, most often in the same line of the flash cache (at worst about 1 us when they are not in the cache)
static inline uint32_t __not_in_flash_func(adsrShapeVal)(uint8_t a,uint8_t ss,uint32_t ce)
{
    const uint32_t p=(uint32_t)(((uint64_t)ce*ADSR_TAB_MUL_Q16)>>16);   // table position, Q16
    uint32_t i=p>>16;
    const uint16_t* t=adsrShapeTab[a][ss];
    if(i>=ADSR_SHAPE_TAB_LEN){return t[ADSR_SHAPE_TAB_LEN];}
    const uint32_t f=p&0xffff;
    const uint32_t y0=t[i],y1=t[i+1];
    return (y1>=y0)?y0+(((y1-y0)*f)>>16):y0-(((y0-y1)*f)>>16);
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

uint16_t adsrNext(uint32_t* currEchQ16,uint32_t stepQ16)    // next reading index of the stage (0..RC_SAMPLES_NB-1), for its duration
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
static uint32_t adsrRelStart[MAX_ADSR]; // level from which the current release starts: the sustain level, or the level reached when the gate falls

#define ADSR_MODE_ON(a,m) ((adsrMode[a]>>(m))&1)

// edges of the start input, called by update_inputs (A_START) in the 1 kHz interrupt: on = the edge that starts (ctl_input_trig), off = the opposite one
// noGateEnd: the input triggers on both edges (INP_U_D_TRIG): no edge ends a gate, the gate mode then works as trig
void __not_in_flash_func(adsrStart)(uint8_t a,bool on,bool off,bool noGateEnd)
{
    adsrNoGateEnd[a]=noGateEnd;
    if(on){
        adsrGateOn[a]=true;
        if(ADSR_MODE_ON(a,ADSR_M_MASK) && adsrStatus[a]!=ADSR_OFF){return;}     // masked: the cycle goes on
        adsrStopped[a]=false;
        adsrStatus[a]=ADSR_ATT;
        adsrCurrEch[a]=0;                                                       // first tick of an attack: adsrHandler sets the start level
    }
    else if(off){
        adsrGateOn[a]=false;
        if(ADSR_MODE_ON(a,ADSR_M_GATE) && (adsrStatus[a]==ADSR_ATT || adsrStatus[a]==ADSR_DEC || adsrStatus[a]==ADSR_SUS)){
            adsrRelStart[a]=adsrLastOut[a];                                     // gate mode: release at once, from the level reached
            adsrStatus[a]=ADSR_REL;
            adsrCurrEch[a]=0;
        }
    }
}

// edge of the stop input, called by update_inputs (A_STOP) in the 1 kHz interrupt: release at once from the level reached,
// and no auto-retrig at the end of this release ; a release already running goes on
void __not_in_flash_func(adsrStop)(uint8_t a)
{
    if(adsrStatus[a]==ADSR_OFF){return;}
    adsrStopped[a]=true;
    if(adsrStatus[a]!=ADSR_REL){
        adsrRelStart[a]=adsrLastOut[a];
        adsrStatus[a]=ADSR_REL;
        adsrCurrEch[a]=0;
    }
}

// switch of the ADSR menu (menus.cpp): toggles one mode ; a byte written at once, read by adsrHandler
void adsrModeSwitch(uint8_t a,uint8_t mode)
{
    if(a<MAX_ADSR && mode<ADSR_MODES_NB){adsrMode[a]^=(uint8_t)(1u<<mode);}
}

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
                        if(*ce==0){adsrAttStart[a]=ADSR_MODE_ON(a,ADSR_M_FROM_LEVEL)?adsrLastOut[a]:0;adsrLeds[a]=WSLEDON|ADSR_WS_COL;ledChge=true;}   // first tick of an attack (every trigger sets *ce to 0)
                        cx=adsrNext(ce,adsrDurAtt[a]);
                        ov0=adsrShapeVal(a,ADSR_SS_ATT,*ce);
                        o32=adsrAttStart[a]+(((uint32_t)P16-adsrAttStart[a])*ov0)/(uint32_t)P16;
                        ov_=(uint16_t)o32;

                        if (cx == RC_SAMPLES_NB-1) { *ce = 0; *as = ADSR_DEC;}
                        break;

                    case ADSR_DEC:
                        // values 1-x
                        cx=adsrNext(ce,adsrDurDec[a]);
                        ov0=adsrShapeVal(a,ADSR_SS_DEC,*ce);
                        o32=(uint32_t)P16-(((uint32_t)P16-lev)*ov0)/(uint32_t)P16;
                        ov_=(uint16_t)((o32>65535u)?65535u:o32);            // with a level near the top the result can reach 65536: it must not wrap to 0

                        if (cx == RC_SAMPLES_NB-1) {*ce = 0; *as = ADSR_SUS;}                        
                        break;

                    case ADSR_SUS:
                        ov_=(uint16_t)lev;
                        if(ADSR_MODE_ON(a,ADSR_M_GATE) && !ADSR_MODE_ON(a,ADSR_M_RETRIG) && !adsrNoGateEnd[a]){     // gate: held while the start input is high (adsrStart releases it)
                            if(!adsrGateOn[a]){*ce=0;adsrRelStart[a]=lev;*as=ADSR_REL;}       // the gate fell before (or the mode changed): release
                            break;
                        }
                        cx=adsrNext(ce,adsrDurSus[a]);  // trig, or gate with auto-retrig: sustain duration
                        if (cx == RC_SAMPLES_NB-1) { *ce = 0; adsrRelStart[a]=lev; *as = ADSR_REL;}
                        break;

                    case ADSR_REL:            
                        // values 1-x
                        cx=adsrNext(ce,adsrDurRel[a]);
                        ov0=adsrShapeVal(a,ADSR_SS_REL,*ce);
                        ov_=(uint16_t)(adsrRelStart[a]-(adsrRelStart[a]*ov0)/(uint32_t)P16);

                        if (cx == RC_SAMPLES_NB-1) {
                            *ce = 0; ov_=0;
                            if(ADSR_MODE_ON(a,ADSR_M_RETRIG) && !adsrStopped[a] && (!ADSR_MODE_ON(a,ADSR_M_GATE) || adsrGateOn[a])){*as = ADSR_ATT;}   // auto-retrig (in gate mode: while the gate is high ; not after a stop)
                            else{*as = ADSR_OFF;adsrLeds[a]=WSLEDOFF|ADSR_WS_COL;ledChge=true;}
                        }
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
