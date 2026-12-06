#ifndef _SEQUENCER_H_
#define _SEQUENCER_H_

#include <stdint.h>

void seqInit();                                                                                                 // every sequencer stopped, coders at their start-up values
void setSeqCoders(uint8_t seq,uint16_t levCoder,uint16_t levAttCoder,uint16_t modeCoder,uint16_t stepsNbCoder);  // load the coders of a sequencer, then compute its values
void setSeqGain(uint8_t seq);                                                                                   // compute only: general gain, from the stored coders and the stored level input
void setSeqStepCoder(uint8_t seq,uint8_t chan,uint8_t step,uint16_t coder);                                     // storage only: level coder of a step
void seqRestart(uint8_t seq);                                                                                   // back to the start of the course: the next clock plays its first step
void seqStartStop(uint8_t seq);                                                                                 // toggles the run bit ; stopped: gates to 0
void seqChanOnOff(uint8_t seq,uint8_t chan);                                                                    // channel on / off ; off: its gate to 0
void seqUpdate(uint8_t seq);                                                                                    // active edge of the clock: next step, then its outputs
void seqClockOff(uint8_t seq);                                                                                  // opposite edge of the clock: gates to 0
uint8_t seqPoll();                                                                                              // main loop: LEDs of the steps ; returns the sequencers whose run bit changed (bit s)

#endif // _SEQUENCER_H_
