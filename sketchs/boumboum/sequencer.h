#ifndef _SEQUENCER_H_
#define _SEQUENCER_H_

#include <stdint.h>

void seqInit();                                                                                                 // every sequencer stopped, coders at their start-up values
void setSeqCoders(uint8_t seq,uint16_t levCoder,uint16_t levAttCoder,uint16_t modeCoder,uint16_t stepsNbCoder);  // load the coders of a sequencer, then compute its values
void setSeqGain(uint8_t seq);                                                                                   // compute only: general gain, from the stored coders and the stored level input
void setSeqStepCoder(uint8_t seq,uint8_t chan,uint8_t step,uint16_t coder);                                     // storage only: level coder of a step

#endif // _SEQUENCER_H_
