#ifndef _FREQUENCES_H_
#define _FREQUENCES_H_ 

#include <stdint.h>
#include "const.h"

/* générateur de fréquences discrètes à partir de valeurs linéaires

  Le dac fournit des valeurs v comprises entre 0 et 2^n  (n=nombre de bits du dac)
  
  On décide du nombre d'octaves couvert OCTNB
  Il y aura (2^n)%OCTNB incréments par octave.
  La fréquence à chaque incrément est calculée par la formule :
    freq = 2^v soit 2^(int(v/OCTNB))+2^((v%OCTNB)/(n%OCTNB)) 
  on a donc 2 tables : les fréquences d'octaves et les ratios d'incréments 
  ainsi le calcul est minimisé 
  Quand on dispose d'une grande mémoire et que l'on est très pressé on peut faire une table avec les 2^n valeurs 


  Les données des différentes voix sont dans le tableau Voice voices[VOICES_NB]
  qui contient les paramètres et les valeurs courantes de chaque voix

*/


#define OCTNB 11
#define LFO_OCTNB 13  // octaves of the octave table octFreq: the voices use the first OCTNB, the lfos (calcFreq / VOICE_FREQ_DIVIDER) all of them
static_assert(LFO_OCTNB >= OCTNB, "the octave table must cover the voices");
#define INCRNB 768    // steps per octave: 64 per semitone (exact semitones, 1 octave = 768 << 3 = 6144 units on the signals)
#define FREQ0 16.351597831287414  // C0 of the tempered scale (A4 = 440 Hz): every note falls on a multiple of 64, A4 = code 3648

// lfos: Q16.16 phase, 11 bits of table index + 16 fractional bits
#define LFO_PHASE_SHIFT 16
#define LFO_PHASE_MASK  ((BASIC_WAVE_TABLE_LEN << LFO_PHASE_SHIFT) - 1)
static_assert(MAX_STEP_FRA == (1u << LFO_PHASE_SHIFT), "lfosPhaseStep is built with MAX_STEP_FRA: it must match LFO_PHASE_SHIFT");

// voices: table index in the top 11 bits of a 32-bit word, so the overflow of the word acts as the mask
#define PHASE_SHIFT (32 - BASIC_WAVE_TABLE_POW)

//#define FILTER_STEPS_PER_OCT 32
#define FILTER_MAX_OCT       10
//#define FILTER_TABLE_LEN     (FILTER_MAX_OCT*FILTER_STEPS_PER_OCT + 1)

//pour ctlCombine
#define FREQ_CODE_MAX (OCTNB*INCRNB-1)                // 8447: calcFreq() reads octFreq[oct+1], oct <= 10
#define FILTER_CODE_MAX  (FILTER_MAX_OCT*INCRNB)      // 7680
static_assert(FILTER_CODE_MAX == 7680, "filter_g_table.h has one entry per cutoff code 0..7680: regenerate it if INCRNB or FILTER_MAX_OCT change");
static_assert(VCES_MAX_FREQ_CODERS == FREQ_CODE_MAX, "voice frequency coder maximum and FREQ_CODE_MAX must match");
#define LFO_FREQ_CODE_MAX (LFO_OCTNB*INCRNB-1)        // 9983: lfo frequency codes
static_assert(LFOS_MAX_FREQ_CODERS == LFO_FREQ_CODE_MAX, "lfo frequency coder maximum and LFO_FREQ_CODE_MAX must match");

#define FILTER_MAX_STAGES 4          // allocated size of the state array; the render loop currently always uses 4 stages

struct VoiceFilter {
    int32_t z[FILTER_MAX_STAGES];    // per-stage state, updated sample by sample (one value per stage, as phase is for the oscillator)
};


struct Voice {
                
    volatile uint32_t phaseStep;               // table steps per sample, 11.21 fixed point, written and read as one word
    uint32_t          phase;                   // current phase, same format: the table index is phase >> PHASE_SHIFT 
    uint32_t          noiseSeed;               // xorshift32 state
    int32_t           pinkState;               // state of the low-pass that makes the pink noise of this voice

    volatile int32_t    genAmpl;               // voice gain, Q16 (law LAW_VOL, LEVEL_UNITY_Q16 = unity), computed by setVoiceAmpl
    volatile int16_t    coderGenAmpl;          // genAmpl coder value
    volatile int16_t    coderGenAmplAtt;       // genAmpl input attenuator value    
    
    volatile int32_t    basicWaveAmpl[BASIC_WAVES_NB];     // wave amplitude reached by fillVoiceBuffer_mono, Q16
    volatile int32_t    newBasicWaveAmpl[BASIC_WAVES_NB];  // target of the wave amplitude, Q16 (law LAW_VOL), computed by setVoiceAmpl
    volatile uint16_t   coderWaveAmpl[BASIC_WAVES_NB];     // wave ampl coder value
    volatile uint16_t   coderWaveAmplAtt[BASIC_WAVES_NB];  // wave ampl input attenuator value
    
    volatile float      frequency;             // current frequency
    volatile int16_t    coderFreq;             // frequency coder value
    volatile int16_t    coderFreqAtt;          // frequency input attenuator value (0-MAX_ATT_CODER_VAL)

    volatile float      filterFrequency;       // current cutoff frequency
    volatile int16_t    coderFilterFreq;       // filterFrequency coder value
    volatile int16_t    coderFilterFreqAtt;    // cutoff input attenuator value (0->MAX_ATT_CODER_VAL)
    volatile int16_t    coderFilterLevAtt;     // filter input level attenuator, (0->MAX_ATT_CODER_VAL ; MAX_ATT_CODER_VAL = unity gain).
    volatile int16_t    coderFilterRes;        // manual resonance setting (0->MAX_ATT_CODER_VAL)
    volatile int16_t    coderFilterResAtt;     // resonance input attenuator value (0->MAX_ATT_CODER_VAL)

    // --- filtre : fonctionnement réel, lu/écrit par fillVoiceBuffer_mono ---
    VoiceFilter filter;                        // per-stage state (z[]), persists across buffers
    
    volatile int16_t    filterCode;            // final cutoff code 0..FILTER_CODE_MAX (coder + modulation), read once per sub-block by fillVoiceBuffer_mono
    volatile uint8_t    filterRes;             // final resonance command 0..FILTER_RES_MAX
    volatile int16_t    filterCodeTarget;      // cutoff asked by the coders and the modulation ; filterCode glides towards it

    volatile uint8_t    cycleR;                // duty cycle value (somme coderCycleR et ctl_input_val)
    volatile uint8_t    coderCycleR;           // duty cycle coder value -64/+64 coder value
    int16_t             coderCycleRAtt;        // duty cycle input attenuator value (0-MAX_ATT_CODER_VAL)

    volatile int16_t    coderReverb;           // reverb send level coder
    volatile int16_t    coderEcho;             // echo send level coder
    volatile int16_t    coderReverbAtt;        // reverb send input attenuator
    volatile int16_t    coderEchoAtt;          // echo send input attenuator
    volatile int16_t    echoLevel;             // echo send level 0..0x7fff, computed by setVoiceEcho
    volatile int16_t    revbLevel;             // reverb send level 0..0x7fff, computed by setVoiceRevb    

    int32_t     sqrTh;
    
    int16_t     voice_ctl_input_id[VOICES_INPUTS_NB];

};


void sound_tables_init();
void voicesInit(Voice* v,float freq,uint8_t cga);
void voicesInit(Voice* v,uint16_t coderF,uint8_t cga);
void dumpVoices(Voice* v,uint8_t n);
void fillVoiceBuffer(int32_t* sampleBuffer,Voice* v,uint8_t bufNum);
void fillVoices();
void envLogDump();                                          // debug: prints the envelope log when an envelope has just ended
// setVoiceXxxCoders(Voice*, coders...) loads the coders then computes the internal values (same model as setVoiceFilter)
// setVoiceXxx(Voice*)                  computes only, from the stored coders and the stored value of the input
void setVoiceFreqCoders(Voice* v, uint16_t coderFreq, uint16_t coderFreqAtt);
void setVoiceFrequency(Voice* v);
void setVoiceCycleRCoders(Voice* v, uint8_t coderCycleR, int16_t coderCycleRAtt);
void setVoiceCycleR(Voice* v);
void setVoiceSteps(float freq,Voice* v);
float calcFreq(uint16_t val);
uint16_t calcCoderFreq(float freq);
uint16_t calcLfoCoderFreq(float freq);                     // lfo frequency in Hz -> lfo coder value (0..LFO_FREQ_CODE_MAX)

void filtersInit(uint8_t v);
float calcFilterFreq(int32_t code);
void setVoiceFilter(Voice* v, int16_t coderFilterF, int16_t coderFilterFAtt, int16_t coderFilterLevAtt, int16_t coderFilterRes,int16_t coderFilterResAtt);
void setVoiceFilterFrequency(Voice* v);
void setVoiceFilterRes(Voice* v);
void filterGlideTick();                                     // every ms (interrupt): glide of the filter cutoff
void filterGlideReport();                                   // main loop: prints the time constant when the scan changes it

void setLfosSteps(float freq,uint8_t l);
void setLfosFrCoders(uint8_t lfo, uint16_t coderFreq, uint16_t coderAtt);                   // load the coders of the frequency, then compute it
void setLfosFrequency(uint8_t lfo);                                                         // compute only, from the stored coders and the stored value of the input
void setLfosCycleRCoders(uint8_t lfo, uint16_t coderCycleR, uint16_t coderCycleRAtt);       // load the coders of the cycle ratio, then compute it
void setLfosCycleR(uint8_t lfo);                                                            // compute only
//void setLfosCycleR(uint8_t lfo, uint16_t coderCycleR, uint16_t coderCycleRAtt);             // same as setLfosCycleRCoders: kept for tests.cpp
void lfosHandler();
void lfosInit();

int32_t ctlCombine(int32_t coder,int32_t att,int16_t input,uint8_t inShift,int32_t lo,int32_t hi);

// soft clip (quadratic knee): below th the signal goes through ; above, out = th + d - d^2 / (4 w) = fs - (2 w - d)^2 / (4 w),
// with d = |x| - th and w = fs - th: it reaches fs at d = 2 w with a zero slope ; beyond, out = fs
struct SoftClip {
    int32_t  th;                // threshold
    int32_t  fs;                // full scale
    uint32_t w2;                // 2 w: distance from the threshold at which the output reaches fs
    uint32_t k;                 // 2^(sh + 32) / (4 w): e^2 / (4 w) = ((e^2 >> sh) * k) >> 32, with e = 2 w - d
    uint8_t  sh;                // largest shift with 2^sh < 4 w: the most precise k that fits in 32 bits
};

#endif  //_FREQUENCES_H_