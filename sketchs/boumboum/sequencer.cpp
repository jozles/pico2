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
#include "hardware/dma.h"

// ---- coders (raw values, as the menu gives them) ----
uint16_t    seqCoderGLev[MAX_SEQ];                               // level coder, 0..MAX_CODER_VAL
uint16_t    seqCoderGLevAtt[MAX_SEQ];                            // attenuator of the level input, 0..MAX_ATT_CODER_VAL
uint16_t    seqCoderStepLev[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];   // step coders, 0..MAX_CODER_VAL ; [seq][step][channel]: the channels of a step are contiguous, the menu points at them
uint16_t    seqCoderMode[MAX_SEQ];                               // mode coder (saisie seqMode)
uint16_t    seqCoderStepsNb[MAX_SEQ];                            // steps number coder (saisie seqStepsNb)

// ---- values computed from the coders ----
uint8_t     seqMode[MAX_SEQ];                                    // mode: one of Seq_modes (const.h)
uint8_t     seqCtl[MAX_SEQ];                                     // 0 compteur arrêté pas de gate
uint8_t     seqChanCtl[MAX_SEQ][SEQ_CHANNEL_NB];                 // 0 channel arrêté pas de gate ; 1 suit le compteur
uint8_t     seqStepCtl[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];    // 0 masque la sortie de la gate ; 1 gate sort ; [seq][step][channel]
uint8_t     seqStepsNb[MAX_SEQ];                                 // number of steps of the counter, 1..SEQ_STEP_NB

int32_t     seqGain[MAX_SEQ];                                    // general gain: (level coder << CODER_BASE_SHIFT) + attenuated level input ; not clamped here, only the final output will be

int16_t     seq_ctl_input_id[MAX_SEQ][SEQ_INPUTS_NB];
int16_t     seq_ctl_output_id[MAX_SEQ][SEQ_OUTPUTS_NB];


/* *******  extern  ******** */

extern int16_t          ctl_input_val[TOTAL_INPUTS_ID_REAL];


// compute only: the general gain of a sequencer, from the stored coders and the stored value of the level input (called by update_inputs, case SEQ_LEV)
void __not_in_flash_func(setSeqGain)(uint8_t seq)
{
    seqGain[seq]=((int32_t)seqCoderGLev[seq]<<CODER_BASE_SHIFT)
                +(((int32_t)ctl_input_val[seq_ctl_input_id[seq][SEQ_LV]]*(int32_t)seqCoderGLevAtt[seq])>>MAX_ATT_CODER_SHIFT);
}

// load the coders of a sequencer, then compute its values (same model as setVoiceFilter)
// the coders are stored as they are (the menu compares them with its own values) ; the computed values are clamped
// mode and number of steps: storage only for now (the counter does not exist yet)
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
    setSeqGain(seq);
    restore_interrupts(irq);
}

// storage only: the level of a step is computed when the step is played
void __not_in_flash_func(setSeqStepCoder)(uint8_t seq,uint8_t chan,uint8_t step,uint16_t coder)
{
    if(seq>=MAX_SEQ || chan>=SEQ_CHANNEL_NB || step>=SEQ_STEP_NB){return;}
    seqCoderStepLev[seq][step][chan]=coder;                                 // a single 16-bit store: no masking of the interrupts needed
}

// every sequencer stopped, every coder at 0 except the number of steps (SEQ_STEP_NB) and the mode (SEQM_UP_FR)
// to call after objects_table_init (setSeqGain reads the id of the level input)
void seqInit()
{
    printf("%u sequencers init\n",MAX_SEQ);
    for(uint8_t s=0;s<MAX_SEQ;s++){
        seqCtl[s]=0;
        for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){seqChanCtl[s][c]=0;}
        for(uint8_t p=0;p<SEQ_STEP_NB;p++){
            for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
                seqCoderStepLev[s][p][c]=0;
                seqStepCtl[s][p][c]=0;
            }
        }
        setSeqCoders(s,0,0,SEQM_UP_FR,SEQ_STEP_NB);
    }
}
