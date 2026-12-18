#ifndef _SND_LEV_H_
#define _SND_LEV_H_


void fillAmplIncr();
int32_t levelLaw(uint8_t law, int32_t pos);                                          // amplitude, Q16, of a position 0..LEVEL_POS_MAX on a law (LAW_VOL, LAW_FX)
int32_t levelPos(uint8_t law, int32_t ampl);                                         // inverse of levelLaw: position of an amplitude 0..0x7fff
int32_t levelPosQ16(uint8_t law, int32_t a);                                          // inverse of levelLaw: position of an amplitude Q16 (0..LEVEL_UNITY_Q16)
void showLevelLaws();                                                                 // prints the dB of every step of the level laws
void setVoiceAmplCoders(Voice* v, uint8_t item, uint16_t coder, uint16_t coderAtt);   // load the coders of a wave (item 0..5) or of the voice gain (item 6), then compute the level
void setVoiceAmpl(Voice* v, uint8_t item);                                            // compute only, from the stored coders and the stored value of the input
uint16_t voiceAmplCoder(const Voice* v, uint8_t item);                                // coder of a wave or of the voice gain
uint16_t voiceAmplAtt(const Voice* v, uint8_t item); 
void ampGlideTick();                                                                  // glide of the coder levels: call it from an interrupt running at 1 kHz or faster

void setSynthLevelCoders(uint16_t coder, uint16_t coderAtt);                          // load the coders of the general level of the synth, then compute it
void setSynthLevel();                                                                 // compute only, from the stored coders



#endif  // _SND_LEV_H_
