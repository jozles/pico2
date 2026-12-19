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
void adsrStart(uint8_t adsr,bool on,bool off,bool noGateEnd);                            // edges of the start input (update_inputs, A_START): on starts, off is the end of the gate ; noGateEnd: no edge can end a gate (both edges start)
void adsrStop(uint8_t adsr);                                                              // edge of the stop input (update_inputs, A_STOP): release at once, no auto-retrig at its end
void adsrModeSwitch(uint8_t adsr,uint8_t mode);                                          // switch of the ADSR menu: toggles one mode (AdsrModes)
void setAdsrShapeCoders(uint8_t adsr,uint8_t shapeStage,uint16_t shape,uint16_t creux);  // shape and creux of a stage (AdsrShapeStages): stored, then the stage points to its table in flash (adsr_shape_tables.cpp)

enum AdsrStates {
    ADSR_OFF,
    ADSR_ATT,
    ADSR_DEC,
    ADSR_SUS,
    ADSR_REL,
    ADSR_MAX_STATES
};

enum AdsrModes {            // modes of an ADSR, one bit each (adsrMode), in the order of the switches of coders 1 to 4 of the ADSR menu
    ADSR_M_RETRIG,          // auto-retrig: a new cycle at the end of the release
    ADSR_M_MASK,            // the starts that come during a cycle are ignored
    ADSR_M_GATE,            // gate: the sustain is held while the start input is high, the release starts when it falls
    ADSR_M_FROM_LEVEL,      // a start during a cycle: the attack starts from the level reached (no sudden drop, no click) ; off: from 0
    ADSR_MODES_NB
};

enum AdsrShapes {          // shapes of the attack, the decay and the release (coder of shape) ; computed on the amplitude, sent as positions (levelPos)
    ADSR_SH_RC,             // rc with creux: (1-exp(-a x))/(1-exp(-a)), a = creux*ADSR_RC_A1 ; +1: the rc of v1.5d, 0: straight line, -k: point symmetry of +k
    ADSR_SH_HSIN,           // half sine 180 deg slow-fast-slow, with the arc creux (point symmetry about the centre)
    ADSR_SH_STEPS,          // steps: the creux coder sets the number of steps
    ADSR_SHAPES_NB
};

enum AdsrShapeStages {     // stages that have a shape ; the decay and the release read it as a mirror (1 - shape)
    ADSR_SS_ATT,
    ADSR_SS_DEC,
    ADSR_SS_REL,
    ADSR_SHAPE_STAGES
};

#endif // _ADSR_H_
