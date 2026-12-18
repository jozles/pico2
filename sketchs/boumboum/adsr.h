#ifndef _ADSR_H_
#define _ADSR_H_

#include <stdint.h>

void adsrInit();
void adsrHandler();
void setAdsrDurCoders(uint8_t adsr,uint8_t adsrStage,uint16_t coder,uint16_t coderAtt);   // load the coders of a stage, then compute its duration
void setAdsrDur(uint8_t adsr,uint8_t adsrStage);                                          // compute only, from the stored coders and the stored value of the input
void setAdsrLevCoders(uint8_t adsr,uint16_t coder,uint16_t coderAtt);                     // load the coders of the level, then compute it
void setAdsrLev(uint8_t adsr);                                                            // compute only
void fillDur(void);

enum AdsrStates {
    ADSR_OFF,
    ADSR_ATT,
    ADSR_DEC,
    ADSR_SUS,
    ADSR_REL,
    ADSR_MAX_STATES
};

#endif // _ADSR_H_
