#ifndef _TESTS_H_
#define _TESTS_H_ 

#include <stdint.h>




void testSetup();
void testVoice();
void testVoiceInit(uint8_t v,uint8_t w);

void test_ws();

void cablage();

void test_reverb();
void test_synth_level();

void testSeqCk(uint8_t seq,bool up,bool down);      // TEST_SEQ: clock input of a sequencer (interrupt)
void testSeqUpd(uint8_t seq);                       // TEST_SEQ: seqUpdate called (interrupt)
void testSeqPrint();                                // TEST_SEQ: one line in the console every second (main loop)
void testIrqProfPrint();                            // TEST_IRQ_PROF: one line in the console every IRQ_PROF_PRINT_MS (main loop)

#endif // _TESTS_H_
