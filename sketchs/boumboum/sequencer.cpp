#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "pico/stdlib.h"
#include "const.h"
#include "sequencer.h"
#include "util.h"
#include "miscControls.h"
#include "input_tables_management.h"
#include "frequences.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "leds.h"
#include "tests.h"
//#include "hardware/dma.h"

// ---- coders (raw values, as the menu gives them) ----
uint16_t    seqCoderGLev[MAX_SEQ];                               // level coder, 0..MAX_CODER_VAL
uint16_t    seqCoderGLevAtt[MAX_SEQ];                            // attenuator of the level input, 0..MAX_ATT_CODER_VAL
uint16_t    seqCoderStepLev[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];   // step coders, 0..MAX_CODER_VAL ; [seq][step][channel]: the channels of a step are contiguous, the menu points at them
uint16_t    seqCoderMode[MAX_SEQ];                               // mode coder (sets seqMode)
uint16_t    seqCoderStepsNb[MAX_SEQ];                            // number of steps coder (sets seqStepsNb)

// ---- values computed from the coders ----
uint8_t     seqMode[MAX_SEQ];                                    // mode: one of Seq_modes (const.h)
uint8_t     seqStatus[MAX_SEQ];                                  // status word: SEQ_S_xxx bits (const.h)
uint8_t     seqChanCtl[MAX_SEQ][SEQ_CHANNEL_NB];                 // 0 channel arrêté pas de gate ; 1 suit le compteur (switch du coder de segment du menu canal)
uint8_t     seqStepCtl[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];    // 0 masque la sortie de la gate ; 1 gate sort ; [seq][step][channel]
uint8_t     seqStepsNb[MAX_SEQ];                                 // length of a course, in clocks, 1..SEQ_STEP_NB
uint8_t     seqFirstStep[MAX_SEQ];                               // window of the counter: first step (0 until there are coders for it)
uint8_t     seqLastStep[MAX_SEQ];                                // window of the counter: last step, >= seqFirstStep (seqStepsNb-1 until there are coders for it)

int32_t     seqGain[MAX_SEQ];                                    // general gain: (level coder << CODER_BASE_SHIFT) + attenuated level input ; not clamped here, only the final output will be

// ---- counter ----
uint8_t     seqStep[MAX_SEQ];                                    // step played, seqFirstStep..seqLastStep (meaningless while seqCount is SEQ_CNT_IDLE)
uint8_t     seqCount[MAX_SEQ];                                   // clocks counted in the course, 0..seqStepsNb-1 ; SEQ_CNT_IDLE before the first step
int16_t     seqOutVal[MAX_SEQ][SEQ_OUTPUTS_NB];                  // last value sent on every output: an output is sent only when it changes
volatile bool seqLedsDirty[MAX_SEQ];                            // the step played or the window changed: seqPoll (main loop) draws the LEDs again
uint8_t     seqRunShown[MAX_SEQ];                                // run bit at the last seqPoll: a change is reported to the menu (triangle of the line)
uint32_t    seqRndLeft[MAX_SEQ];                                 // RND modes: steps of the window not played yet in the current draw (bit p for step p)
static uint32_t seqRndState=1;                                   // state of the xorshift generator of the RND modes (never 0)

int16_t     seq_ctl_input_id[MAX_SEQ][SEQ_INPUTS_NB];
int16_t     seq_ctl_output_id[MAX_SEQ][SEQ_OUTPUTS_NB];


/* *******  extern  ******** */

extern int16_t          ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern int16_t          ctl_output_id_chain[MAX_OUTPUTS_REAL];


// compute only: the general gain of a sequencer, from the stored coders and the stored value of the level input (called by update_inputs, case SEQ_LEV)
void __not_in_flash_func(setSeqGain)(uint8_t seq)
{
    seqGain[seq]=((int32_t)seqCoderGLev[seq]<<CODER_BASE_SHIFT)
                +(((int32_t)ctl_input_val[seq_ctl_input_id[seq][SEQ_LV]]*(int32_t)seqCoderGLevAtt[seq])>>MAX_ATT_CODER_SHIFT);
}

// load the coders of a sequencer, then compute its values (same model as setVoiceFilter)
// the coders are stored as they are (the menu compares them with its own values) ; the computed values are clamped
// mode, length and window: read by seqUpdate at the next clock
void __not_in_flash_func(setSeqCoders)(uint8_t seq,uint16_t levCoder,uint16_t levAttCoder,uint16_t modeCoder,uint16_t stepsNbCoder)
{
    if(seq>=MAX_SEQ){return;}
    const uint32_t irq=save_and_disable_interrupts();                       // the interrupt that updates the inputs computes the same gain: no interleaving
    seqCoderGLev[seq]=levCoder;
    seqCoderGLevAtt[seq]=levAttCoder;
    seqCoderMode[seq]=modeCoder;
    seqCoderStepsNb[seq]=stepsNbCoder;
    seqMode[seq]=(modeCoder<SEQ_MODES_NB)?(uint8_t)modeCoder:(uint8_t)(SEQ_MODES_NB-1);
    seqStepsNb[seq]=(stepsNbCoder<1)?1:((stepsNbCoder>SEQ_STEP_NB)?(uint8_t)SEQ_STEP_NB:(uint8_t)stepsNbCoder);   // coder 0 gives 1 step
    seqFirstStep[seq]=0;                                                    // window: until there are coders for it, the whole length from step 0
    seqLastStep[seq]=seqStepsNb[seq]-1;
    seqLedsDirty[seq]=true;                                                 // the window may have changed
    setSeqGain(seq);
    restore_interrupts(irq);
}

// storage only: the level of a step is computed when the step is played
void __not_in_flash_func(setSeqStepCoder)(uint8_t seq,uint8_t chan,uint8_t step,uint16_t coder)
{
    if(seq>=MAX_SEQ || chan>=SEQ_CHANNEL_NB || step>=SEQ_STEP_NB){return;}
    seqCoderStepLev[seq][step][chan]=coder;                                 // a single 16-bit store: no masking of the interrupts needed
}

// every sequencer stopped, every channel on, every coder at 0 except the number of steps (SEQ_STEP_NB) and the mode (SEQM_UP_FR)
// to call after objects_table_init (setSeqGain reads the id of the level input, the outputs need their ids)
void seqInit()
{
    printf("%u sequencers init\n",MAX_SEQ);
    seqRndState=time_us_32()|1;                                             // the draws change at every start-up ; 0 would stop the generator
    for(uint8_t s=0;s<MAX_SEQ;s++){
        seqStatus[s]=SEQ_S_HALTED|SEQ_S_UP;
        for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){seqChanCtl[s][c]=1;}
        for(uint8_t p=0;p<SEQ_STEP_NB;p++){
            for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
                seqCoderStepLev[s][p][c]=0;
                seqStepCtl[s][p][c]=0;
            }
        }
        for(uint8_t o=0;o<SEQ_OUTPUTS_NB;o++){seqOutVal[s][o]=0;}          // the inputs start at 0 too (init_objects_inputs)
        setSeqCoders(s,0,0,SEQM_UP_FR,SEQ_STEP_NB);
        seqRestart(s);                                                      // after setSeqCoders: needs the mode and the window
        seqRunShown[s]=seqStatus[s] & SEQ_S_RUN_BIT;
        seqRndLeft[s]=0;
        seqLedsDirty[s]=true;                                               // first drawing of the LEDs at the first seqPoll
    }
}


// ---- counter and outputs ----
//
// course: seqStepsNb clocks ; the counter moves inside the window seqFirstStep..seqLastStep:
//      UP and DOWN modes: at an edge of the window it goes on from the other edge
//      round-trip modes (UD, DU): it turns back at the edges, without playing an edge step twice ; a window of one step: it stays on it
//      RND modes: draw without replacement: every step of the window is played once, in a random order, before a step can come back ;
//          a new draw never starts with the step just played (no step heard twice in a row) ; a window of one step: it stays on it
//      start of a course: seqFirstStep going up (UP, UD), seqLastStep going down (DOWN, DU), a new draw (RND)
// before the first step the count is SEQ_CNT_IDLE: the first clock plays the start step of the course
// end of a course (seqStepsNb clocks): continuous modes start a new course ; one-way modes stop (run bit cleared) and go back to SEQ_CNT_IDLE,
//      so that the next start plays a whole course ; a manual stop is a pause: the next start goes on from the step where it stopped
// outputs (sent through update_inputs, only when they change):
//      value of a channel: level of the step x general gain (gain 255 = 1), set only on an active step (gate on, channel on): it holds between active steps
//      gate of a channel: 0x7fff from the active clock edge of an active step to the opposite edge of the clock ; 0 when stopped
//      reset: 0x7fff during the whole first step of a course (even stopped on it), 0 on the other steps and before the first step
//      counter: step played << (15 - SEQ_STEP_SHIFT): SEQ_STEP_NB steps over the whole positive range, 0 before the first step
//      status: 0x7fff while the sequencer runs, 0 when it is stopped

static inline void seqOut(uint8_t seq,uint8_t out,int16_t v)              // sends an output if it changed
{
    if(seqOutVal[seq][out]!=v){
        seqOutVal[seq][out]=v;
        const int16_t id=ctl_output_id_chain[seq_ctl_output_id[seq][out]];
        if(id!=NO_LINK){update_inputs(id,v);}
    }
}

static inline void seqGatesOff(uint8_t seq)
{
    for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){seqOut(seq,SEQ_OUT_GATE(c),0);}
}

static inline bool seqStartsDown(uint8_t mode)                            // the course of this mode starts from the last step, going down
{
    return mode==SEQM_DOWN_FR || mode==SEQM_DOWN_OW || mode==SEQM_DU_OW;
}

// count and direction back to the start of a course (no output sent)
static inline void seqCourseStart(uint8_t seq)
{
    seqCount[seq]=SEQ_CNT_IDLE;
    seqStatus[seq]=(uint8_t)((seqStatus[seq] & (uint8_t)~SEQ_S_DIR_BIT) | (seqStartsDown(seqMode[seq])?SEQ_S_DOWN:SEQ_S_UP));
}

// outputs of the counter (reset, counter) after a change of the count
static inline void seqCounterOuts(uint8_t seq)
{
    const bool idle=(seqCount[seq]==SEQ_CNT_IDLE);
    seqOut(seq,SEQ_OUT_MISC(SEQ_COUNTER_RESET),(!idle && seqCount[seq]==0)?0x7fff:0);
    seqOut(seq,SEQ_OUT_MISC(SEQ_COUNTER),idle?0:(int16_t)(seqStep[seq]<<(15-SEQ_STEP_SHIFT)));
    seqLedsDirty[seq]=true;                                                 // LEDs drawn again by the main loop (seqPoll): setWsLeds is not for the interrupts
}

// back to the start of the course of the mode: the next clock plays its first step
// called by seqInit and by the reset switch ; the run bit is kept (a running sequencer starts a new course at the next clock)
void seqRestart(uint8_t seq)
{
    if(seq>=MAX_SEQ){return;}
    const uint32_t irq=save_and_disable_interrupts();                       // the clock interrupt changes the same counter and status word
    seqCourseStart(seq);
    seqGatesOff(seq);
    seqCounterOuts(seq);
    restore_interrupts(irq);
}

// start / stop: toggles the run bit (start/stop switch of the menu, start/stop input) ; stopped: the gates go to 0
void __not_in_flash_func(seqStartStop)(uint8_t seq)
{
    if(seq>=MAX_SEQ){return;}
    const uint32_t irq=save_and_disable_interrupts();                       // called by the menu and by the interrupt
    seqStatus[seq]^=SEQ_S_RUN_BIT;
    const bool running=((seqStatus[seq] & SEQ_S_RUN_BIT)==SEQ_S_RUNNING);
    if(!running){seqGatesOff(seq);}
    seqOut(seq,SEQ_OUT_MISC(SEQ_COUNTER_STATUS),running?0x7fff:0);
    restore_interrupts(irq);
}

// channel on / off (switch of the segment coder of the channel menu) ; off: its gate goes to 0
void seqChanOnOff(uint8_t seq,uint8_t chan)
{
    if(seq>=MAX_SEQ || chan>=SEQ_CHANNEL_NB){return;}
    const uint32_t irq=save_and_disable_interrupts();
    seqChanCtl[seq][chan]=!seqChanCtl[seq][chan];
    if(!seqChanCtl[seq][chan]){seqOut(seq,SEQ_OUT_GATE(chan),0);}
    restore_interrupts(irq);
}

// opposite edge of the clock: the gates go back to 0 (called by update_inputs, case SEQ_CK_)
void __not_in_flash_func(seqClockOff)(uint8_t seq)
{
    if(seq>=MAX_SEQ){return;}
    seqGatesOff(seq);
}

// xorshift generator: a few shifts and exclusive ors on a 32-bit word give a sequence of numbers that look random
static inline uint32_t seqRnd()
{
    uint32_t x=seqRndState;
    x^=x<<13;
    x^=x>>17;
    x^=x<<5;
    seqRndState=x;
    return x;
}

// RND modes: next step, drawn among the steps of the window not played yet in the current draw
// when they have all been played, a new draw starts, without the step just played for its first step
static uint8_t seqRndPick(uint8_t seq)
{
    const uint8_t first=seqFirstStep[seq];
    const uint8_t last=seqLastStep[seq];
    if(first>=last){return first;}                                          // a window of one step: it stays on it
    const uint32_t window=(0xFFFFFFFFu>>(31u-last)) & (0xFFFFFFFFu<<first);  // bits first..last ; last < SEQ_STEP_NB <= 32: no shift by 32
    uint32_t left=seqRndLeft[seq] & window;                                 // the window may have changed since the last draw
    uint32_t cand=left;
    if(left==0){                                                            // new draw: every step of the window
        left=window;
        cand=left & ~(1u<<seqStep[seq]);                                    // but not the step just played for the first one
        if(cand==0){cand=left;}                                             // never empty: no division by 0 below
    }
    uint32_t k=seqRnd()%(uint32_t)__builtin_popcount(cand);                // rank of the step drawn among the candidates
    uint8_t p=first;
    for(;p<=last;p++){
        if(cand & (1u<<p)){
            if(k==0){break;}
            k--;
        }
    }
    seqRndLeft[seq]=left & ~(1u<<p);
    return p;
}

// next step inside the window, according to the mode (the count has already moved on)
static inline void seqMove(uint8_t seq)
{
    const uint8_t first=seqFirstStep[seq];
    const uint8_t last=seqLastStep[seq];
    uint8_t* step=&seqStep[seq];
    uint8_t* st=&seqStatus[seq];

    switch(seqMode[seq]){
        case SEQM_RND_FR:
        case SEQM_RND_OW:   *step=seqRndPick(seq);return;                   // drawn: seqRndPick keeps to the window
        default:            break;
    }
    if(*step<first || *step>last){*step=seqStartsDown(seqMode[seq])?last:first;return;}   // the window moved away from the step
    switch(seqMode[seq]){
        case SEQM_UP_FR:
        case SEQM_UP_OW:    *step=(*step>=last)?first:(uint8_t)(*step+1);break;
        case SEQM_DOWN_FR:
        case SEQM_DOWN_OW:  *step=(*step<=first)?last:(uint8_t)(*step-1);break;
        case SEQM_UD_FR:
        case SEQM_UD_OW:
        case SEQM_DU_OW:    if(first==last){break;}                         // a window of one step: it stays on it
                            if((*st & SEQ_S_DIR_BIT)==SEQ_S_UP){
                                if(*step>=last){*st^=SEQ_S_DIR_BIT;(*step)--;}  // top edge: turn back and move at once (no repeated step)
                                else{(*step)++;}
                            }
                            else{
                                if(*step<=first){*st^=SEQ_S_DIR_BIT;(*step)++;} // bottom edge: turn back and move at once
                                else{(*step)--;}
                            }
                            break;
        default:            break;
    }
}

// active edge of the clock of a running sequencer: next step, then its outputs (called by update_inputs, case SEQ_CK_)
void __not_in_flash_func(seqUpdate)(uint8_t seq)
{
    if(seq>=MAX_SEQ){return;}
#ifdef TEST_SEQ
    testSeqUpd(seq);
#endif
    const uint8_t mode=seqMode[seq];
    const bool oneWay=(mode==SEQM_UP_OW || mode==SEQM_DOWN_OW || mode==SEQM_UD_OW || mode==SEQM_DU_OW || mode==SEQM_RND_OW);

    seqGatesOff(seq);                                                       // a gate still up (clock in both-edges mode) falls first: the next step triggers again

    if(seqCount[seq]!=SEQ_CNT_IDLE && seqCount[seq]+1>=seqStepsNb[seq]){   // end of the course
        seqCourseStart(seq);
        if(oneWay){                                                         // one-way: stop, ready for a whole new course
            seqStatus[seq]&=(uint8_t)~SEQ_S_RUN_BIT;
            seqOut(seq,SEQ_OUT_MISC(SEQ_COUNTER_STATUS),0);
            seqCounterOuts(seq);
            return;
        }
    }

    if(seqCount[seq]==SEQ_CNT_IDLE){                                        // first step of a course
        seqCount[seq]=0;
        if(mode==SEQM_RND_FR || mode==SEQM_RND_OW){
            seqRndLeft[seq]=0;                                              // a new draw for every course
            seqStep[seq]=seqRndPick(seq);
        }
        else{seqStep[seq]=seqStartsDown(mode)?seqLastStep[seq]:seqFirstStep[seq];}
    }
    else{
        seqCount[seq]++;
        seqMove(seq);
    }
    seqCounterOuts(seq);

    const uint8_t step=seqStep[seq];
    const int32_t unity=(int32_t)MAX_CODER_VAL<<CODER_BASE_SHIFT;          // gain of a level coder at its maximum: 1
    int32_t gain=seqGain[seq];
    if(gain<0){gain=0;}
    if(gain>2*unity){gain=2*unity;}                                         // keeps the product below 2^31
    for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
        if(seqChanCtl[seq][c] && seqStepCtl[seq][step][c]){                 // active step: new value, gate up
            int32_t v=(((int32_t)seqCoderStepLev[seq][step][c]<<CODER_BASE_SHIFT)*gain)/unity;
            if(v>0x7fff){v=0x7fff;}
            seqOut(seq,SEQ_OUT_VALUE(c),(int16_t)v);
            seqOut(seq,SEQ_OUT_GATE(c),0x7fff);
        }
    }
}

// ---- LEDs and display, from the main loop ----

// called at every turn of the main loops of the menus: the interrupt only notes the changes, the drawing is done here
//      LEDs of the steps (SEQ_WS_2SHOW from SEQ_FIRST_LED + seq * SEQ_WS_2SHOW): the step played strong, the other steps of the window weak,
//      the steps outside the window off ; before the first step of a course, no step is strong
//      returns the sequencers whose run bit changed since the previous call (bit s for sequencer s): the menu draws their line again
uint8_t seqPoll()
{
#ifdef TEST_SEQ
    testSeqPrint();
#endif
#ifdef TEST_IRQ_PROF
    testIrqProfPrint();
#endif
    uint8_t runChanged=0;
    for(uint8_t s=0;s<MAX_SEQ;s++){
        const uint8_t run=seqStatus[s] & SEQ_S_RUN_BIT;
        if(run!=seqRunShown[s]){seqRunShown[s]=run;runChanged|=(uint8_t)(1<<s);}

        if(seqLedsDirty[s]){
            seqLedsDirty[s]=false;                                          // cleared before reading: a change during the drawing sets it again
            const uint8_t first=seqFirstStep[s];
            const uint8_t last=seqLastStep[s];
            const int16_t played=(seqCount[s]==SEQ_CNT_IDLE)?-1:(int16_t)seqStep[s];
            uint8_t leds[SEQ_WS_2SHOW];
            bool modifs[SEQ_WS_2SHOW];
            for(uint8_t p=0;p<SEQ_WS_2SHOW;p++){
                if(p<first || p>last){leds[p]=WS_COL_OFF;}
                else{leds[p]=(uint8_t)(((p==played)?SEQ_LED_STRONG:SEQ_LED_WEAK)<<5)|SEQ_LED_COL;}
                modifs[p]=true;
            }
            setWsLeds(leds,SEQ_FIRST_LED+s*SEQ_WS_2SHOW,SEQ_WS_2SHOW,modifs);
        }
    }
    return runChanged;
}
