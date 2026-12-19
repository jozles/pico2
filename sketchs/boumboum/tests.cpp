#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <unistd.h>
#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/timer.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "bb_i2s.h"
#include "const.h"
#include "tests.h"
#include "std_utils.h"
#include "coder.h"
#include "frequences.h"
#include "leds.h"
//#include "st7789.h"
#include "menus.h"
#include "screen.h"
#include "input_tables_management.h"
#include "sound_level_management.h"
#include "miscControls.h"
#include "adsr.h"
#include "sequencer.h"

extern struct Voice voices[];

extern int16_t  objects_first_input_id[OBJECT_TYPES_NB];
extern int16_t  objects_first_output_id[OBJECT_TYPES_NB];

extern int16_t  ctl_input_srce[TOTAL_INPUTS_ID_REAL];
extern char     ctl_input_name[TOTAL_INPUTS_ID_REAL][IN_OUT_NAME_LEN]; 
extern char     ctl_output_name[MAX_OUTPUTS_REAL][IN_OUT_NAME_LEN];

extern float    lfosFrequency[MAX_LFO];                   
extern uint16_t lfosCodersFreq[MAX_LFO];

extern uint16_t adsrCoderLev[MAX_ADSR];

extern uint16_t lfmCoder[LFM_INPUTS_NB][MAX_LFM];
extern uint16_t lfmCoderAtt[LFM_INPUTS_NB][MAX_LFM];

extern int16_t  lfm_ctl_input_id[LFM_INPUTS_NB][MAX_LFM];
extern int16_t  lfm_ctl_output_id[LFM_OUTPUTS_NB][MAX_LFM];

extern const char objects_names[][OBJECTS_NAME_LEN];

extern volatile bool* coderTouchB;
extern bool oldCTB[CODER_NB];

extern uint16_t  seqCoderGLev[MAX_SEQ];
extern uint16_t  seqCoderGLevAtt[MAX_SEQ];                            // attenuator of the level input, 0..MAX_ATT_CODER_VAL
extern uint16_t  seqCoderStepLev[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];
extern uint8_t   seqStepCtl[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];
extern uint16_t  seqCoderStepsNb[MAX_SEQ];
extern uint8_t   seqStatus[MAX_SEQ];
extern uint16_t  seqCoderMode[MAX_SEQ];                               // mode coder (sets seqMode)

extern uint16_t  echoCoderDur[MAX_ECHO];
extern uint16_t  echoCoderInj[MAX_ECHO];
extern uint16_t  echoCoderRet[MAX_ECHO];
extern uint16_t  echoCoderDurAtt[MAX_ECHO];
extern uint16_t  echoCoderInjAtt[MAX_ECHO];
extern uint16_t  echoCoderRetAtt[MAX_ECHO];


// ================= test Setup =====================

void obj_connect(int16_t inp_id,int16_t out_id)
{
    if(inp_id<=0 || inp_id>=TOTAL_INPUTS_ID_REAL || out_id<0 || out_id>=MAX_OUTPUTS_REAL){
        printf("obj_connect out of range: inp=%i out=%i\n",inp_id,out_id);
        return;
    }

    // make sure input is properly disconnected
    disconnect_input(inp_id,ctl_input_srce[inp_id]);

    // connect input on output via id chain
    connect_input(inp_id,out_id);

    char libi[IN_OUT_NAME_LEN+1];memset(libi,0x00,IN_OUT_NAME_LEN+1);
    memcpy(libi,&ctl_input_name[inp_id][0],IN_OUT_NAME_LEN);
    char libo[IN_OUT_NAME_LEN+1];memset(libo,0x00,IN_OUT_NAME_LEN+1);
    memcpy(libo,&ctl_output_name[ctl_input_srce[inp_id]],IN_OUT_NAME_LEN);    
    printf("%u:%s - %u:%s\n",inp_id,libi,out_id,libo); 
}

void sub_lfo(uint8_t object_type,uint8_t object_nb,uint8_t obj_inp_nb,uint8_t vInpNb,int8_t lfo,uint16_t coder,uint8_t lOutNb)
{
    uint8_t launcher;
    if(lfo>=0){
        launcher=LFO______;
        setLfosFrCoders(lfo,coder,0);
        setLfosFrequency(lfo);
        setLfosCycleRCoders(lfo,MAXCODER_RC/2,0);
    }
    else {
        launcher=TBUTTON__;
        lfo=-lfo-1;    // numéro du touchb
        lOutNb=0;
    }
    
    // CX (voice)vInpNb (lfo out touche)lOutNb
    printf("(%i-%i-%i) %s:%u inp:%u lfo:%u outNb:%u f:%f",
        objects_first_input_id[VOICE____],objects_first_output_id[launcher],objects_first_output_id[ADSR_____],objects_names[object_type],object_nb,vInpNb,lfo,lOutNb,lfosFrequency[lfo]);
    obj_connect(objects_first_input_id[object_type]+object_nb*obj_inp_nb+vInpNb,objects_first_output_id[launcher]+lfo*LFO_OUTPUTS_NB+lOutNb);
}

void voiceConfig(uint8_t voice,uint8_t wave,uint16_t coderFreq,uint8_t attenFreqLevel,uint8_t freqLfo,uint16_t freqLfoCoder,
    uint8_t manualAmpLevel,uint8_t attenAmpLevel,uint8_t adsr,int8_t adsrLfo,uint16_t adsrLfoFreqCoder,int8_t cr,uint8_t crAtt)       // adsrLfo >=0 lfo ; <0 touch
{
    setVoiceCycleRCoders(&voices[voice],cr+RC_TABLES_NB-1,crAtt);
    setVoiceAmplCoders(&voices[voice],wave,manualAmpLevel,attenAmpLevel);        // manual level, input level attenuator
    setVoiceFreqCoders(&voices[voice],coderFreq,attenFreqLevel);

    if(freqLfo!=0){sub_lfo(VOICE____,voice,VOICES_INPUTS_NB,VFRQ,freqLfo,freqLfoCoder,WTRI);}    // modulation freq de la voix

    // CX (voice)SIP (adsr)
    printf("Amp ctl adsr:%u ",adsr);
    obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VSPW+wave,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);

    sub_lfo(ADSR_____,adsr,ADSR_INPUTS_NB,STAR,adsrLfo,adsrLfoFreqCoder,WTRI);                 // adsr launcher lfo/touchB
    
    printf("voice:%u coderFreq:%i frAtt:%i wave:%u Ampl:%u amplAtt:%i\n\n",
        voice,voices[voice].coderFreq,voices[voice].coderFreqAtt,wave,voices[voice].coderWaveAmpl[wave],voices[voice].coderWaveAmplAtt[wave]);    
}

void vsetup(uint8_t v,uint16_t coderFreq,uint16_t coderFreqAtt,int8_t cr,int16_t crAtt,uint8_t wave,uint16_t coderAmp,uint16_t coderAmpAtt,uint8_t wave2,uint16_t coderAmp2,uint16_t coderAmpAtt2,int16_t filterFr,int16_t filterFrAtt,int16_t filterLevAtt,int16_t filterRes,int16_t filterResAtt,uint8_t cga,uint16_t cgaa,uint8_t echo,uint8_t echoAtt,uint8_t revb,uint8_t revbAtt)
{
    setVoiceFreqCoders(&voices[v],coderFreq,coderFreqAtt);
    setVoiceCycleRCoders(&voices[v],cr+RC_TABLES_NB-1,crAtt);
    setVoiceFilter(&voices[v],filterFr,filterFrAtt,filterLevAtt,filterRes,filterResAtt);
    setVoiceAmplCoders(&voices[v],wave,coderAmp,coderAmpAtt);                   // manual level, input level attenuator
    if(wave2>0){
        setVoiceAmplCoders(&voices[v],wave2,coderAmp2,coderAmpAtt2);            // manual level, input level attenuator
    }
    setVoiceAmplCoders(&voices[v],BASIC_WAVES_NB,cga,cgaa);                     // voice gain (these two parameters were ignored)
    setVoiceEchoCoders(&voices[v],echo,echoAtt);
    setVoiceRevbCoders(&voices[v],revb,revbAtt);

    //dumpVoices(voices,v);
}

void vsetup(uint8_t v,uint16_t coderFreq,uint16_t coderFreqAtt,uint8_t coderAmp,uint8_t  coderAmpAtt,int8_t cr,int16_t crAtt,uint8_t wave){
    vsetup(v,coderFreq,coderFreqAtt,cr,crAtt,wave,coderAmp, coderAmpAtt,0,0,0,coderFreq+INCRNB,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);   
}

void vsetup(uint8_t v,uint16_t coderFreq,uint16_t coderFreqAtt,int8_t cr,int16_t crAtt){
    vsetup(v,coderFreq,coderFreqAtt,cr,crAtt,0,0,0,0,0,0,coderFreq+INCRNB,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);
}    

void lfoSetup(uint8_t lfo,float freq,uint8_t fAtt,uint8_t rc,uint8_t rcAtt)
{
        setLfosFrCoders(lfo,calcLfoCoderFreq(freq),fAtt); // freq: lfo frequency in Hz
        setLfosFrequency(lfo);
        setLfosCycleRCoders(lfo,rc,rcAtt);
}

void asetup(uint8_t adsr,uint8_t att,uint8_t dec, uint8_t sus,uint8_t rel, uint8_t lev){
        setAdsrDurCoders(adsr,ADSR_ATT,att,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(adsr,ADSR_DEC,dec,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(adsr,ADSR_SUS,sus,FULL_ATTENUATION_VALUE);
        setAdsrDurCoders(adsr,ADSR_REL,rel,FULL_ATTENUATION_VALUE);
        adsrCoderLev[adsr]=lev;setAdsrLev(adsr);
}

void asetup(uint8_t adsr,uint8_t att,uint8_t dec, uint8_t sus,uint8_t rel)
{
    asetup(adsr,att,dec,sus,rel,ADSR_MAX_LEVEL_CODERS);
}

// ================= steps of the tests =====================
// every test goes step by step: a step starts when tbget(tb) becomes true ; before waiting for it, the previous touch must be over (tbget(tb) false)
// at the end of a test, tbget(tb) runs it again ; without it for TEST_END_WAIT_MS, the test ends

uint8_t tb=7;
extern volatile uint32_t millisCounter;

#define TEST_END_WAIT_MS 60000                                  // 1 min

// waits for the next step, the audio keeps running: true when touch button t has been set, false when timeoutMs has gone by without it (0 = no limit)
static bool testStepTb(uint8_t t,uint32_t timeoutMs)
{
    while (coderTouchB[t]) { fillVoices(); }                                // end of the previous touch
    const uint32_t t0 = millisCounter;
    while (!coderTouchB[t]) {
        fillVoices();
        if (timeoutMs != 0 && (millisCounter - t0) >= timeoutMs) return false;
    }
    return true;
}

static bool testStep(uint32_t timeoutMs)                                    // the same with touch button tb
{
    return testStepTb(tb,timeoutMs);
}

#ifdef OLD_TEST

// Ids of lfm inputs/outputs are read from the tables built at init,
// so the layout (input-major or lfm-major) is never assumed here.
static inline int16_t lfmInId(uint8_t lfm,uint8_t inp){return lfm_ctl_input_id[inp][lfm];}
static inline int16_t lfmOutId(uint8_t lfm){return lfm_ctl_output_id[LMUXO][lfm];}
static inline int16_t lfmLevOutId(uint8_t lfm){return lfm_ctl_output_id[LMUXL][lfm];}    // level output: the gain multiplies amplitudes

void sound3(uint8_t voice,uint8_t vwave,uint16_t coderFreq,uint8_t coderAttF,uint8_t coderAmp,uint8_t coderAmpAtt,
        uint8_t coderCr,uint8_t crAtt,
        int8_t adsr,int8_t sourceAdsr,
        int8_t lfm,int8_t lfm1,uint8_t voiceAmpLfoLfmInput,uint8_t voiceFreqLfoLfmInput,uint8_t voiceFreqAdsrLfmInput,
        int8_t voiceAmpLfo,uint16_t ampLfoFreq,
        int8_t voiceFreqLfo,uint16_t freqLfoFreq
    )
{
    const uint16_t ampLfoLfmCoder=141;      // LFM input of the tremolo LFO: base (level position ampLfoLfmCoder << CODER_BASE_SHIFT)
    const uint16_t ampLfoLfmAtt=8;          // and attenuator (tremolo of about 5.4 dB): the 1.5b levels within 0.3 dB (simulations/lfm_out_lev_sim.cpp)

    // config voice
    vsetup(voice,coderFreq,coderAttF,coderAmp,coderAmpAtt,coderCr,crAtt,vwave);

    // connect source to adsr (sourceAdsr<0 : lfo number -1-sourceAdsr ; otherwise touch button number)
    uint8_t sourceType=TBUTTON__;
    uint8_t sourceTypeNb=1;
    int8_t sourceNum=sourceAdsr;
    uint8_t waveF=0;
    if(sourceAdsr<0){
        sourceNum=-1-sourceAdsr;
        sourceType=LFO______;
        sourceTypeNb=LFO_OUTPUTS_NB;
        waveF=WSIN;
    }
    obj_connect(objects_first_input_id[ADSR_____]+adsr*ADSR_INPUTS_NB+STAR,
                objects_first_output_id[sourceType]+sourceNum*sourceTypeNb+waveF);

    // config lfo amp
    if(voiceAmpLfo>=0){
        setLfosFrCoders(voiceAmpLfo,ampLfoFreq,0);
        setLfosFrequency(voiceAmpLfo);
    }

    if(lfm>=0){
        // connect the level output of lfm0 to voice:wave amp input (ADSR x tremolo on the amplitudes, as a VCA)
        obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VSPW+vwave,lfmLevOutId(lfm));
        // connect adsr to lfm0:0 genAmp input
        uint8_t adsrLfmInput=0;
        setLfmCoders(lfm,adsrLfmInput,lfmCoder[adsrLfmInput][lfm],MAX_ATT_CODER_VAL);    // plan 54: 70 -> MAX_ATT_CODER_VAL (256): the ADSR position goes through whole
        obj_connect(lfmInId(lfm,adsrLfmInput),objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
        if(voiceAmpLfo>=0){
            // connect lfo amp to lfm0:1
            obj_connect(lfmInId(lfm,voiceAmpLfoLfmInput),objects_first_output_id[LFO______]+voiceAmpLfo*LFO_OUTPUTS_NB+LSIN);
            // config lfo modulation
            setLfmCoders(lfm,voiceAmpLfoLfmInput,ampLfoLfmCoder,ampLfoLfmAtt);  // level output: the tremolo keeps its depth in dB along the envelope
        }

        if(lfm1>=0){
            // connect lfm1 to voice freq
            obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VFRQ,lfmOutId(lfm1));
            // lfm1 in0 base wide open ; no input
            setLfmCoders(lfm1,0,MAX_CODER_VAL,0);
            if(voiceAmpLfo>=0){
                // connect lfo to lfm1:voiceFreqLfoLfmInput (same lfo as amp)
                obj_connect(lfmInId(lfm1,voiceFreqLfoLfmInput),objects_first_output_id[LFO______]+voiceAmpLfo*LFO_OUTPUTS_NB+LSIN);
                // lfm1 lfo input att wide open
                setLfmCoders(lfm1,voiceFreqLfoLfmInput,0,MAX_ATT_CODER_VAL/2-1);
            }
            // connect adsr to lfm1:voiceFreqAdsrLfmInput
            obj_connect(lfmInId(lfm1,voiceFreqAdsrLfmInput),objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
            // lfm1 adsr input att wide open
            setLfmCoders(lfm1,voiceFreqAdsrLfmInput,0,MAX_ATT_CODER_VAL/2-1);
        }
    }
    else{
        if(voiceFreqLfo>=0){
            setLfosFrCoders(voiceFreqLfo,freqLfoFreq,0);
            setLfosFrequency(voiceFreqLfo);
            obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VFRQ,
                        objects_first_output_id[LFO______]+voiceFreqLfo*LFO_OUTPUTS_NB+LTRI);
        }

        // CX (voice)SIP (adsr)
        printf("Amp ctl adsr:%u ",adsr);
        obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VSPW+vwave,
                    objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);

        printf("voice:%u coderFreq:%i frAtt:%i wave:%u Ampl:%u amplAtt:%i\n\n",
            voice,voices[voice].coderFreq,voices[voice].coderFreqAtt,vwave,voices[voice].coderWaveAmpl[vwave],voices[voice].coderWaveAmplAtt[vwave]);
    }
}

void setSeqStep(uint8_t seq,uint8_t chan,uint8_t p,uint8_t lev){
    seqCoderStepLev[seq][p][chan]=lev;seqStepCtl[seq][p][chan]=1;
}


void oldTest()
{
    // 1096 110Hz // 1808 350Hz // 1936 440Hz // 2355 880Hz    @420/octave demi_ton 35

    #define VOICE0 0x80
    #define VOICE1 0x40
    #define VOICE2 0x20
    #define VOICE3 0x10
    uint8_t action=VOICE0|VOICE1|VOICE2|VOICE3;

    uint16_t coderLfo5Hz=calcLfoCoderFreq(5);             //3392;         // 5Hz 
    uint16_t coderLfo5_5Hz=calcLfoCoderFreq(5.5f);        //3392;         // 5Hz 
    uint16_t coderLfo6sec=calcLfoCoderFreq(1/6.0f);       //1384;         // 1384 6sec // 1790 3sec
    uint16_t coderLfo3_5sec=calcLfoCoderFreq(1/3.5f);     //1200;
    uint16_t coderLfo7sec=calcLfoCoderFreq(1/7.0f);  
    uint16_t coderLfo8sec=calcLfoCoderFreq(1/8.0f);    
    uint16_t coderLfo1_5sec=calcLfoCoderFreq(1/1.5f); 

    printf("\n========== test-setup 0x%02X ==========\n",action);    

    if((action&VOICE0) != 0){  
        
        // config voice 0    
        uint8_t  voice=0;
        uint8_t  vwave=WTRI;
        uint16_t coderFreq=calcCoderFreq(63); 
        uint16_t coderFil=calcCoderFreq(220.0f);           
        uint8_t  coderAttF=125;
        uint8_t  coderAmp=5;
        uint8_t  coderAttAmp=179;                   // plan 54: 48 -> 179 (the ADSR sends a position, rcCurvePos): same peak, -14.5 dB
        int8_t   cr=10;
        uint8_t  crAtt=64;
        uint8_t  freqLfo=0;
        uint16_t freqLfoCoder=coderLfo5Hz;          // 3392;         // 5Hz  
        uint8_t  adsr=0;
        int8_t   adsrLfo=2;    
        uint32_t adsrLfoCoder=coderLfo7sec;         // 1384 6sec // 1790 3sec
        uint8_t  crLfo=4;
        uint16_t crLfoCoder=1820;
        uint8_t  lfm=0;
        uint8_t  lfmInp0=0;
        uint8_t  lfmInp1=1;
        uint8_t  lfmInp2=2;
        uint8_t  filtLfo=7; 

        voiceConfig(voice,vwave,coderFreq,coderAttF,freqLfo,freqLfoCoder,coderAmp,coderAttAmp,adsr,adsrLfo,adsrLfoCoder,cr,crAtt);
        
        asetup(adsr,6,28,12,96);

        voices[voice].coderCycleRAtt=200;                           // input atten
        sub_lfo(VOICE____,0,VOICES_INPUTS_NB,VCR_,4,coderLfo3_5sec,WTRI);     // period 3.5 s

        setVoiceFilter(&voices[0],coderFil,100,255,0,255);
        //setLfosFreq(filtLfo,1790);
        //setLfosCycleRCoders(filtLfo,0,0);

        //obj_connect(objects_first_input_id[VOICE____]+1*VOICES_INPUTS_NB+VFIL,objects_first_output_id[LFO______]+filtLfo*MAX_OUTPUTS_PER_OBJ+LTRI);        
        
        printf("\n");
    }

    // config voice 1
    if((action&VOICE1) != 0){

#define SEQ_MODULATION        
        
        uint8_t  v=1;
        uint8_t  filtLfo=6;
        uint8_t  adsr=1;
        uint8_t  adsrLfo=3;
#ifdef SEQ_MODULATION
        float    freq=100;
        uint8_t  vibLfo=1;                       // vibrato lfo, mixed with the sequencer
        uint8_t  vibLfoAtt=5;                    // vibrato depth (the former frequency attenuator)
        uint8_t  freqLfm=3;
        uint8_t  freqLfo=0;
        uint8_t  v_f_att=MAX_ATT_CODER_VAL-1;    // 4 crans 1/2 ton ; 5 ; MAX_ATT_CODER_VAL-1;
        uint8_t  filtLfm=2;
        uint8_t  filtLfoAtt=100;                 // depth of the filter sweep (as with the filter attenuator)        
        setVoiceFilter(&voices[1],calcCoderFreq(freq),v_f_att,150,0,255);

        // filter lfm
        setLfmCoders(filtLfm,0,MAX_CODER_VAL,0);              // general gain: 1
        setLfmCoders(filtLfm,1,0,MAX_ATT_CODER_VAL);          // input 1: sequencer value, whole
        setLfmCoders(filtLfm,2,0,filtLfoAtt);                 // input 2: filter lfo
        setLfmCoders(filtLfm,3,0,0);                          // input 3: unused
        obj_connect(lfmInId(filtLfm,2),objects_first_output_id[LFO______]+filtLfo*LFO_OUTPUTS_NB+LTRI);    // lfo 6 -> lfm input 2
        obj_connect(objects_first_input_id[VOICE____]+v*VOICES_INPUTS_NB+VFIL,lfmOutId(filtLfm));         // lfm -> filter cutoff        
        
        // frequency lfm
        setLfmCoders(freqLfm,0,MAX_CODER_VAL,0);              // general gain: 1
        setLfmCoders(freqLfm,1,0,MAX_ATT_CODER_VAL);          // input 1: sequencer value, whole
        setLfmCoders(freqLfm,2,0,vibLfoAtt);                  // input 2: vibrato lfo
        setLfmCoders(freqLfm,3,0,0);                          // input 3: unused
        setLfosFrCoders(vibLfo,coderLfo5Hz,0);
        setLfosFrequency(vibLfo);
        setLfosCycleRCoders(vibLfo,MAXCODER_RC/2,0);          // symmetric triangle, as sub_lfo does
        obj_connect(lfmInId(freqLfm,2),objects_first_output_id[LFO______]+vibLfo*LFO_OUTPUTS_NB+LTRI);   // lfo 1 -> lfm 3 input 2        
#else
        float    freq=400;
        uint8_t  freqLfo=1;
        uint8_t v_f_att=5;    // 4 crans 1/2 ton ; 5 ; MAX_ATT_CODER_VAL-1;
        setVoiceFilter(&voices[1],calcCoderFreq(freq),100,150,0,255); 
        obj_connect(objects_first_input_id[VOICE____]+1*VOICES_INPUTS_NB+VFIL,objects_first_output_id[LFO______]+filtLfo*LFO_OUTPUTS_NB+LTRI);
#endif        
        voiceConfig(v,WSIN,calcCoderFreq(freq),v_f_att,freqLfo,coderLfo5Hz,0,138,adsr,adsrLfo,coderLfo8sec,1,0); // plan 54: level attenuator 5 -> 138 (rcCurvePos): same peak, -34.2 dB
        //voiceConfig(v,WSIN,calcCoderFreq(350.0f),7,1,3392,0,30,adsr,3,calcLfoCoderFreq(0.12),1,0);   //calcLfoCoderFreq(5.5)

        asetup(adsr,96,60,11,90);
     
        setLfosFrCoders(filtLfo,coderLfo6sec,0);    //1384
        setLfosFrequency(filtLfo);
        setLfosCycleRCoders(filtLfo,0,0);     //MAXCODER_RC/2,0);

        setVoiceAmplCoders(&voices[v],5,32,0);                     // plan 54: coder 30 -> 32, same level as before (-36.8 dB)

        // séquenceur
#ifdef SEQ_MODULATION
        uint8_t seq=1;
        uint8_t seqChan=0;
        seqCoderGLev[seq]=MAX_CODER_VAL;
        seqCoderStepsNb[seq]=SEQ_STEP_NB;
        setSeqCoders(seq,seqCoderGLev[seq],seqCoderGLevAtt[seq],seqCoderMode[seq],seqCoderStepsNb[seq]);
        uint8_t sSLev[SEQ_STEP_NB]={96,96+16,96+28,96+48,96+64,96+76,96+96,96+0,96+0,96+0,96+0,48+28,48+16,48+0,96+0,48+16,96+0,48+28,0+0,0+16,0+28,0+48,96+0,96+0,96+0,96+0,96+0,96+0,96+0,96+0,96+0};
        uint8_t sSGate[SEQ_STEP_NB]={1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1};
        for(uint8_t l=0;l<SEQ_STEP_NB;l++){setSeqStep(seq,seqChan,l,sSLev[l]);}
        for(uint8_t g=0;g<SEQ_STEP_NB;g++){seqStepCtl[seq][g][seqChan]=sSGate[g];}
        obj_connect(lfmInId(filtLfm,1),objects_first_output_id[SEQUENCER]+SEQ_OUT_VALUE(0)*MAX_SEQ+seq);   // sequencer value -> lfm input 1        
        obj_connect(lfmInId(freqLfm,1),objects_first_output_id[SEQUENCER]+SEQ_OUT_VALUE(0)*MAX_SEQ+seq);   // sequencer value -> lfm 3 input 1
        obj_connect(objects_first_input_id[VOICE____]+v*VOICES_INPUTS_NB+VFRQ,lfmOutId(freqLfm));          // lfm 3 -> frequency
        obj_connect(objects_first_input_id[SEQUENCER]+seq*SEQ_INPUTS_NB+SEQ_CK,objects_first_output_id[LFO______]+adsrLfo*LFO_OUTPUTS_NB+LTRI);            // lfo -> clock        
        seqStatus[seq]|=SEQ_S_RUN_BIT;  // start seq
#endif
    }

    //  config voice2 (touch button 0)
    if((action&VOICE2) != 0){ 
        //      tb0->adsr->mux0inp0->sinpower2
        //      lfo5->mux1inp1 coder[1][1]=32563
        //      mux1->mux0inp1
        uint8_t adsr=2;
        sound3(2,WSIN,calcCoderFreq(880.0f),70,0,MAX_CODER_VAL,1,0,adsr,0,0,1,1,1,2,5,coderLfo5_5Hz,5,coderLfo5_5Hz);    // level output of LFM 0: input attenuator wide open (uint8_t: MAX_CODER_VAL), the level is set in the LFM (peak -29.9 dB)
        asetup(adsr,127,32,16,127);
    }

    if(action==0){
        uint8_t     voice=0;
        uint8_t     vwave=WSIN;
        int8_t      cr=0;
        uint8_t     crAtt=0;
        uint16_t    coderF=calcCoderFreq(440.0f);
        uint8_t     coderAttF=70;
        uint8_t     coderA=10;
        uint8_t     coderAttA=0;
        uint8_t     lfo=0;
        uint8_t     lwave=WSIN;

        setLfosFrCoders(lfo,coderLfo3_5sec,0); // 1819 0.375hz ; 2239 0.75hz ; 2659 1.5hz ; 3079 3hz ; 3499 6hz
        setLfosFrequency(lfo);
        setLfosCycleRCoders(lfo,0,0);

        vsetup(voice,coderF,coderAttF,coderA,coderAttA,cr,crAtt,vwave);

        setVoiceFilter(&voices[voice],coderF,100,255,0,255);
        //obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VFIL,objects_first_output_id[LFO______]+lfo*MAX_OUTPUTS_PER_OBJ+lwave);

        //obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VFRQ,objects_first_output_id[LFO______]+lfo*MAX_OUTPUTS_PER_OBJ+lwave);        
    }

    if((action&VOICE3)!=0){
        printf("test VOICE3\n");

        // voice : fréquence, cr, (niveau 0)
        uint8_t voice=3;
        vsetup(voice,calcCoderFreq(1100.0f),MAX_ATT_CODER_VAL,0,120);       // 220 Hz, frequency input whole (256), sine level 0, sine input attenuator 120

        // lfo : fréquence
        uint8_t lfo=7;
        setLfosFrCoders(lfo,calcLfoCoderFreq(3.0f),0); // 1819 0.375hz ; 2239 0.75hz ; 2659 1.5hz ; 3079 3hz ; 3499 6hz
        //setLfosFrequency(lfo);        

        // adsr
        uint8_t adsr=4;
        asetup(adsr,0,40,0,76,35);        // sustain 35 (-32.8 dB, law LAW_VOL): the old 20 of the 3 dB law (-33.1 dB)

        // séquenceur
        uint8_t seq=0;
        uint8_t seqChan=0;
        seqCoderGLev[seq]=12;
        seqCoderStepsNb[seq]=SEQ_STEP_NB;
        setSeqCoders(seq,seqCoderGLev[seq],seqCoderGLevAtt[seq],seqCoderMode[seq],seqCoderStepsNb[seq]);
        uint8_t sSLev[SEQ_STEP_NB]={0,0,78,30,78,0,30,0,0,0,0,0,0,0,0,0,0,0,0,0,202,0,0,0,0,0,0,0,0,0,0,0};
        uint8_t sSGate[SEQ_STEP_NB]={0,0,1,1,1,0,1,0,0,0,0,0,1,1,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0};
        for(uint8_t l=0;l<SEQ_STEP_NB;l++){setSeqStep(seq,seqChan,l,sSLev[l]);}
        for(uint8_t g=0;g<SEQ_STEP_NB;g++){seqStepCtl[seq][g][seqChan]=sSGate[g];}
        seqStatus[seq]|=SEQ_S_RUN_BIT;  // start seq
        
        // écho        
        uint8_t echo=0;
        uint16_t echoCoderDur=80;
        uint16_t echoCoderInj=46;
        uint16_t echoCoderRet=60;
        setEchoCoder(echo, echoCoderDur, echoCoderDurAtt[echo],  echoCoderInj, echoCoderInjAtt[echo], echoCoderRet, echoCoderRetAtt[echo]);
        setVoiceEchoCoders(&voices[voice], 61,voices[voice].coderEchoAtt);

        // pas de réverb
        setRevbCoder(0,0,0,0,0,0,0);

        // cablage
        obj_connect(objects_first_input_id[SEQUENCER]+seq*SEQ_INPUTS_NB+SEQ_CK,objects_first_output_id[LFO______]+lfo*LFO_OUTPUTS_NB+LTRI);            // lfo -> clock        
        obj_connect(objects_first_input_id[ADSR_____]+adsr*ADSR_INPUTS_NB+STAR,objects_first_output_id[SEQUENCER]+SEQ_OUT_GATE(0)*MAX_SEQ+seq);        // gate of channel 0 -> adsr        
        obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VFRQ,objects_first_output_id[SEQUENCER]+SEQ_OUT_VALUE(0)*MAX_SEQ+seq);    // value of channel 0 -> frequency        
        obj_connect(objects_first_input_id[VOICE____]+voice*VOICES_INPUTS_NB+VSPW,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE); // adsr -> sine level

        // niveau de sinus de la voix & niveau de l'entrée (adsr piloté par séquencer)
        setVoiceAmplCoders(&voices[voice],WSIN,0,125);              // plan 54: level attenuator 3 -> 125 (rcCurvePos): same peak, -38.6 dB
    }        
    printf("========================================\n");

//pwm_timer_1khz_enable(false);while(1){}
//disp_lfm(255,"testSetup");
}
#endif      // OLD_TEST

#ifdef TEST_REVERB
// ================= reverb test =====================
// voice REVB_TEST_VOICE plays short notes (an ADSR on its wave level) into the reverb ; a series of settings is tried,
// each one announced on the console, followed by its measures: time of the reverb, peak, decay time, envelope
// the audio keeps running: the test calls fillVoices() all the time, the 1 kHz interrupt runs the ADSR

extern uint8_t           adsrStatus[MAX_ADSR];
extern uint32_t          adsrCurrEch[MAX_ADSR];
extern const uint32_t    yTableQ16[];
extern volatile uint32_t i2sUnderruns;
extern uint16_t          revbTestLog[REVB_TEST_LOG_LEN];
extern volatile uint16_t revbTestN;
extern volatile uint32_t revbTestTimeSum, revbTestTimeMax, revbTestCalls, revbTestClip;

volatile bool testDryMute = false;                              // true: fillVoiceBuffer_mono keeps the sends but does not add the voice to the mix (reverb alone)

#define REVB_TEST_VOICE  0
#define REVB_TEST_ADSR   0
#define REVB_TEST_WAVE   WSIN
#define REVB_TEST_FREQ   220.0f                                 // Hz
#define REVB_TEST_ATT    90                                     // attenuator of the wave input that receives the ADSR (saturation was heard above 98)

struct RevbScenario {
    const char* name;
    uint8_t     wave;                                           // WSIN or WSAW
    uint8_t     dur;                                            // duration step 0..127
    uint8_t     shi;                                            // brightness 0..63
    uint8_t     ret;                                            // return 0..63
    uint16_t    noteMs;                                         // length of the note
    bool        dryMute;                                        // reverb alone
};

static const RevbScenario revbScenarios[] = {
    { "short decay",                       WSIN,   0, 63, 63, 150, false },
    { "decay step 64",                     WSIN,  64, 63, 63, 150, false },
    { "decay step 96",                     WSIN,  96, 63, 63, 150, false },
    { "decay step 96, sawtooth",           WSAW,  96, 63, 63, 150, false },
    { "longest decay",                     WSIN, 127, 63, 63, 150, false },
    { "longest decay, sawtooth",           WSAW, 127, 63, 63, 150, false },
    { "decay 96, brightness 32",           WSIN,  96, 32, 63, 150, false },
    { "decay 96, brightness 0",            WSIN,  96,  0, 63, 150, false },
    { "long note, longest decay",          WSIN, 127, 63, 63, 500, false },
    { "long note, longest decay, return 0",WSIN, 127, 63,  0, 500, false },
    { "reverb alone, decay 96",            WSIN,  96, 40, 63, 150, true  },
    { "reverb alone, decay 96, sawtooth",  WSAW,  96, 40, 63, 150, true  },
};

static uint8_t revbTestWave = REVB_TEST_WAVE;                   // wave that receives the ADSR

static void testRevbWave(uint8_t wave)                          // moves the ADSR to another wave of the test voice
{
    if (wave == revbTestWave) return;
    setVoiceAmplCoders(&voices[REVB_TEST_VOICE], revbTestWave, 0, 0);          // the old wave: level 0, attenuator 0 (its input stays connected, it is muted)
    setVoiceAmplCoders(&voices[REVB_TEST_VOICE], wave, 0, REVB_TEST_ATT);
    obj_connect(objects_first_input_id[VOICE____] + REVB_TEST_VOICE * VOICES_INPUTS_NB + VSPW + wave,
                objects_first_output_id[ADSR_____] + REVB_TEST_ADSR * ADSR_OUTPUTS_NB + ADSR_SHAPE);
    revbTestWave = wave;
}

static void testWaitMs(uint32_t ms)                             // waits while the audio keeps running
{
    const uint32_t t0 = millisCounter;
    while (millisCounter - t0 < ms) { fillVoices(); }
}

static uint8_t testDurStep(uint32_t ms)                         // smallest ADSR duration step that lasts at least ms (one ADSR tick = 1000/ADSR_SAMPLE_RATE ms)
{
    for (uint8_t n = 0; n < DUR_ECH_NB; n++) {
        if (yTableQ16[n] * (1000 / ADSR_SAMPLE_RATE) >= ms) return n;
    }
    return DUR_ECH_NB - 1;
}

static int testDb10(uint32_t peak)                              // peak of revbTestLog (32767 = full scale) in tenths of dBFS
{
    if (peak == 0) return -999;
    return (int)(200.0f * log10f((float)peak / 32767.0f));
}

static void test_reverb_one(uint8_t k, const RevbScenario& sc)
{
    const float rt  = REVB_RT60_MIN + (REVB_RT60_MAX - REVB_RT60_MIN) * (float)yTableQ16[sc.dur] / (float)yTableQ16[DUR_ECH_NB - 1];
    const uint32_t tailMs = (uint32_t)(rt * 1300.0f) + 500;     // long enough for the -60 dB point

    printf("\n== reverb test %u/%u: %s (%s, decay step %u = %d ms, brightness %u, return %u, note %u ms%s)\n",
           k + 1, (unsigned)(sizeof(revbScenarios) / sizeof(revbScenarios[0])), sc.name, (sc.wave == WSAW) ? "sawtooth" : "sine",
           sc.dur, (int)(rt * 1000.0f), sc.shi, sc.ret, sc.noteMs, sc.dryMute ? ", reverb alone" : "");

    testRevbWave(sc.wave);
    effects_init();                                             // clean lines, echo off
    setRevbCoder(0, sc.dur, 0, sc.shi, 0, sc.ret, 0);
    setVoiceRevbCoders(&voices[REVB_TEST_VOICE], WAVE_LEVEL_STEPS - 1, 0);
    asetup(REVB_TEST_ADSR, 0, 0, testDurStep(sc.noteMs), 12);   // fast attack and decay, sustain = note length, short release
    testDryMute = sc.dryMute;

    const uint32_t under0 = i2sUnderruns;
    const uint32_t irq0 = save_and_disable_interrupts();
    revbTestN = 0; revbTestTimeSum = 0; revbTestTimeMax = 0; revbTestCalls = 0; revbTestClip = 0;
    restore_interrupts(irq0);

    testWaitMs(50);
    const uint16_t noteStart = revbTestN;                       // log entry where the note starts
    const uint32_t irq1 = save_and_disable_interrupts();
    adsrStatus[REVB_TEST_ADSR]  = ADSR_ATT;                     // same as a trigger on the start input
    adsrCurrEch[REVB_TEST_ADSR] = 0;
    restore_interrupts(irq1);
    testWaitMs(sc.noteMs + tailMs);
    testDryMute = false;

    // measures
    const uint32_t n = revbTestN;
    const float bufMs = (float)SAMPLES_PER_BUFFER * 1000.0f / (float)SAMPLE_RATE;
    uint32_t peak = 0, peakAt = 0;
    for (uint32_t i = 0; i < n; i++) { if (revbTestLog[i] > peak) { peak = revbTestLog[i]; peakAt = i; } }
    const uint32_t noteEnd = noteStart + (uint32_t)((float)sc.noteMs / bufMs);
    uint32_t ref = 0;                                           // level at the end of the note: the decay is measured from there
    for (uint32_t i = noteEnd; i < noteEnd + 3 && i < n; i++) { if (revbTestLog[i] > ref) ref = revbTestLog[i]; }

    // decay time: slope of the envelope (peak of every 100 ms) between 5 and 35 dB below the level at the end of the note, extended to 60 dB
    // (a single buffer of a sine can dip far below the mean: the first one under -60 dB would give too short a time)
    const uint32_t step = (uint32_t)(100.0f / bufMs + 0.5f);   // log entries per 100 ms
    int32_t decayMs = -1;
    if (ref > 0) {
        const float refDb = 20.0f * log10f((float)ref);
        float sx = 0, sy = 0, sxx = 0, sxy = 0;
        uint32_t cnt = 0;
        for (uint32_t i = noteEnd; i + step <= n; i += step) {
            uint32_t m = 0;
            for (uint32_t j = i; j < i + step; j++) { if (revbTestLog[j] > m) m = revbTestLog[j]; }
            if (m == 0) break;
            const float d = 20.0f * log10f((float)m) - refDb;   // dB below the end of the note
            if (d < -35.0f) break;
            if (d <= -5.0f) {
                const float x = (float)(i - noteEnd) * bufMs;
                sx += x; sy += d; sxx += x * x; sxy += x * d; cnt++;
            }
        }
        if (cnt >= 3) {
            const float slope = (cnt * sxy - sx * sy) / (cnt * sxx - sx * sx);    // dB per ms, negative
            if (slope < 0.0f) decayMs = (int32_t)(-60.0f / slope);
        }
    }
    const int pk = testDb10(peak);

    printf("   time of the reverb: mean %lu us, max %lu us over %lu buffers ; mix beyond full scale: %lu samples ; i2s underruns: %lu\n",
           (unsigned long)(revbTestCalls ? revbTestTimeSum / revbTestCalls : 0), (unsigned long)revbTestTimeMax, (unsigned long)revbTestCalls,
           (unsigned long)revbTestClip, (unsigned long)(i2sUnderruns - under0));
    fillVoices();
    const int pka = (pk < 0) ? -pk : pk;
    if (peak == 0) printf("   reverb peak: none (no reverb output) ; decay time (slope from -5 to -35 dB): ");
    else           printf("   reverb peak %s%d.%d dBFS at %d ms ; decay time (slope from -5 to -35 dB): ", (pk < 0) ? "-" : "", pka / 10, pka % 10, (int)((float)((int32_t)peakAt - (int32_t)noteStart) * bufMs));
    if (decayMs >= 0) printf("%ld ms (expected %d ms)\n", (long)decayMs, (int)(rt * 1000.0f));
    else              printf("not measured (no reverb, or the decay is too short for the 100 ms steps)\n");
    fillVoices();

    printf("   envelope from the start of the note, every 100 ms (dBFS):\n  ");
    uint8_t col = 0;
    for (uint32_t i = noteStart; i < n; i += step) {
        uint32_t m = 0;
        for (uint32_t j = i; j < i + step && j < n; j++) { if (revbTestLog[j] > m) m = revbTestLog[j]; }
        const int d = testDb10(m);
        if (d <= -999) printf("  -inf"); else printf(" %5d", d / 10);
        if (++col == 10) { col = 0; printf("\n  "); fillVoices(); }
    }
    printf("\n");
}

void test_reverb()
{
    printf("\n========== reverb test: every step starts with tbget(tb) ==========\n");
    const uint8_t v = REVB_TEST_VOICE;
    const uint16_t coderF = calcCoderFreq(REVB_TEST_FREQ);

    // the voice: wave level 0 + ADSR through the attenuator, filter wide open, gain coder 1, no echo
    vsetup(v, coderF, 0, 0, REVB_TEST_ATT, 0, 0, REVB_TEST_WAVE, FILTER_CODE_MAX, 0, MAX_ATT_CODER_VAL, 0, 0, LEVEL_STEPS - 1, 0, 0, 0, WAVE_LEVEL_STEPS - 1, 0);
    revbTestWave = REVB_TEST_WAVE;
    obj_connect(objects_first_input_id[VOICE____] + v * VOICES_INPUTS_NB + VSPW + REVB_TEST_WAVE,
                objects_first_output_id[ADSR_____] + REVB_TEST_ADSR * ADSR_OUTPUTS_NB + ADSR_SHAPE);
    setAdsrLevCoders(REVB_TEST_ADSR, ADSR_MAX_LEVEL_CODERS, FULL_ATTENUATION_VALUE);

    const uint8_t nb = sizeof(revbScenarios) / sizeof(revbScenarios[0]);
    do {
        for (uint8_t k = 0; k < nb; k++) {
            printf("\n-> tbget(%u): step %u/%u, %s\n", tb, k + 1, nb, revbScenarios[k].name);
            testStep(0);
            test_reverb_one(k, revbScenarios[k]);
        }
        printf("\n-> tbget(%u): run the reverb test again (without it for %lu s, the test ends)\n", tb, (unsigned long)(TEST_END_WAIT_MS / 1000));
    } while (testStep(TEST_END_WAIT_MS));
    printf("========== end of the reverb test ==========\n\n");
}
#endif  // TEST_REVERB

#ifdef TEST_SYNTH_LEVEL
// ================= general level test =====================
// voice SL_TEST_VOICE plays a sine ; every step sets the general level coder, then prints the level and the time of the level loop (end of fillVoiceBuffer)
// every step starts with touch button SL_TEST_TB ; at the end, SL_TEST_TB runs the test again ; without it for TEST_END_WAIT_MS, the test ends

extern uint16_t          genSynthLevelCoder;
extern uint16_t          genSynthLevelAttCoder;
extern int32_t           genSynthLevel;
extern volatile uint32_t synthLevelTimeSum, synthLevelTimeMax, synthLevelCalls;
extern bool              i2s_running;

#define SL_TEST_TB       tb                                     // touch button of the steps: the common test touch button (tb, 7)
#define SL_TEST_VOICE    0
#define SL_TEST_FREQ     440.0f                                 // Hz
#define SL_TEST_WAVE_LEV (WAVE_LEVEL_STEPS-10)                  // sine level: about 10 dB below the top
#define SL_TEST_HOLD_MS  500                                    // time measured after a setting
#define SL_SWEEP_STEP_MS 16                                     // sweep: one coder step every 16 ms (about 1 s from 0 to LEVEL_STEPS-1)

struct SlTestStep {
    const char* text;
    int16_t     coder;                                          // value of the general level coder ; -1: sweep 0 -> LEVEL_STEPS-1 -> 0
};

static const SlTestStep slTestSteps[] = {
    { "coder 63: unity gain (0 dB)",                              LEVEL_STEPS-1 },
    { "coder 56: -6.5 dB",                                        LEVEL_STEPS-8 },
    { "coder 48: -15.7 dB",                                       LEVEL_STEPS-16 },
    { "coder 1: -69 dB, the lowest audible step",                 1 },
    { "coder 0: silence",                                         0 },
    { "sweep 0 -> 63 -> 0 (about 2 s): listen for clicks",        -1 },
    { "coder 63",                                                 LEVEL_STEPS-1 },
};

static void slTestWait(uint32_t ms)                             // waits while the audio keeps running
{
    const uint32_t t0 = millisCounter;
    while (millisCounter - t0 < ms) { fillVoices(); }
}

static void slTestReport()                                      // level and time of the level loop since the last report
{
    const uint32_t n = synthLevelCalls;
    const int32_t dbx100 = (genSynthLevel > 0) ? (int32_t)lroundf(2000.0f * log10f((float)genSynthLevel / (float)LEVEL_UNITY_Q16)) : -99900;   // dB x 100 (no float printf)
    printf("   coder %u, level %ld (Q16), %s%ld.%02ld dB ; level loop: mean %lu us, max %lu us over %lu buffers\n",
           genSynthLevelCoder, (long)genSynthLevel, (dbx100 < 0) ? "-" : "", (long)(labs(dbx100) / 100), (long)(labs(dbx100) % 100),
           (unsigned long)(n ? synthLevelTimeSum / n : 0), (unsigned long)synthLevelTimeMax, (unsigned long)n);
    synthLevelTimeSum = 0; synthLevelTimeMax = 0; synthLevelCalls = 0;  // written by fillVoiceBuffer, in the main loop as here: no masking needed
}

void test_synth_level()
{
    printf("\n========== general level test: touch button %u starts every step ==========\n", SL_TEST_TB);
    const uint8_t v = SL_TEST_VOICE;

    if (!i2s_running) { i2s_start(true); muteLedUpdate(); }    // testSetup runs before i2s_start(true) in main: without it, no buffer is played

    showLevelLaws();                                            // plan 54: dB of every step of the laws LAW_VOL and LAW_FX

    // the voice: a sine, filter wide open, unity gain, no echo, no reverb
    vsetup(v, calcCoderFreq(SL_TEST_FREQ), 0, 0, 0, WSIN, SL_TEST_WAVE_LEV, 0, 0, 0, 0, FILTER_CODE_MAX, 0, MAX_ATT_CODER_VAL, 0, 0, LEVEL_STEPS-1, 0, 0, 0, 0, 0);
    const uint16_t coderStart = genSynthLevelCoder;             // set back at the end of the test

    const uint8_t nb = sizeof(slTestSteps) / sizeof(slTestSteps[0]);
    do {
        for (uint8_t k = 0; k < nb; k++) {
            printf("\n-> touch button %u: step %u/%u, %s\n", SL_TEST_TB, k + 1, nb, slTestSteps[k].text);
            testStepTb(SL_TEST_TB, 0);
            slTestReport();                                     // level and time before the step
            if (slTestSteps[k].coder >= 0) {
                setSynthLevelCoders((uint16_t)slTestSteps[k].coder, genSynthLevelAttCoder);
                slTestWait(SL_TEST_HOLD_MS);
            }
            else {
                for (int16_t c = 0; c <= LEVEL_STEPS-1; c++)  { setSynthLevelCoders((uint16_t)c, genSynthLevelAttCoder); slTestWait(SL_SWEEP_STEP_MS); }
                for (int16_t c = LEVEL_STEPS-1; c >= 0; c--)  { setSynthLevelCoders((uint16_t)c, genSynthLevelAttCoder); slTestWait(SL_SWEEP_STEP_MS); }
            }
            slTestReport();                                     // level and time after the step
        }
        printf("\n-> touch button %u: run the general level test again (without it for %lu s, the test ends)\n", SL_TEST_TB, (unsigned long)(TEST_END_WAIT_MS / 1000));
    } while (testStepTb(SL_TEST_TB, TEST_END_WAIT_MS));

    setSynthLevelCoders(coderStart, genSynthLevelAttCoder);
    setVoiceAmplCoders(&voices[v], WSIN, 0, 0);                 // the test voice is muted
    printf("========== end of the general level test ==========\n\n");
}
#endif  // TEST_SYNTH_LEVEL

#ifdef TEST_PING 
void test_ping_init()
{ 
        //      tb1->adsr3->voice3(w)

        uint8_t adsr=3;
        uint8_t v=3;
        uint8_t b=1;
        uint16_t coderf=calcCoderFreq(220.0f);
        uint8_t w=WSAW;

        obj_connect(objects_first_input_id[ADSR_____]+adsr*ADSR_INPUTS_NB+STAR,objects_first_output_id[TBUTTON__]+b*TBUT_OUTPUTS_NB+TOUCH_BUTTON);
        obj_connect(objects_first_input_id[VOICE____]+v*VOICES_INPUTS_NB+VSPW+w,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
        asetup(adsr,1,84,0,0,0);    //void asetup(uint8_t adsr,uint8_t att,uint8_t dec, uint8_t sus,uint8_t rel, uint8_t lev)
        //vsetup(v,coderf,0,0,120,0,0,WSIN,coderf+INCRNB,0,MAX_ATT_CODER_VAL,0,0,1,0,63,0,0,0);
        //setEchoCoder(0,100,0,50,0,63,0);setRevbCoder(0,0,0,0,0,0,0);
        vsetup(v,coderf,0,0,120,0,0,w,coderf+2*INCRNB,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);    // void vsetup(uint8_t v,uint16_t coderFreq,uint16_t coderFreqAtt,uint16_t coderAmp,uint16_t coderAmpAtt,int8_t cr,int16_t crAtt,uint8_t wave,int16_t filterFr,int16_t filterFrAtt,int16_t filterLevAtt,int16_t filterRes,int16_t filterResAtt,uint8_t cga,uint16_t cgaa,uint8_t echo,uint8_t echoAtt,uint8_t revb,uint8_t revbAtt)
        //setRevbCoder(0,100,0,63,0,63,0);setEchoCoder(0,0,0,0,0,0,0);
}
#endif // TEST_PING

#ifdef TEST_A

void test_A()       // son "a"
{
    uint8_t v0=4;
    uint8_t v1=5;
    uint8_t v2=6;
    uint16_t coderF=calcCoderFreq(110);
    uint16_t f0=750;
    uint16_t f1=1200;
    uint16_t f2=2500;
    uint8_t w=WSAW;
    uint8_t w2=PONK;
    uint8_t l0=4;
    uint8_t adsr=3;
    uint8_t b=2;


    vsetup(v0,coderF,6,0,0,w,0,40,w2,0,10,FILTER_CODE_MAX,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);
    vsetup(v1,coderF,6,0,0,w,0,40,w2,0,10,FILTER_CODE_MAX,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);
    vsetup(v2,coderF,6,0,0,w,0,40,w2,0,10,FILTER_CODE_MAX,0,MAX_ATT_CODER_VAL,0,0,LEVEL_STEPS-1,0,0,0,0,0);

    setVoiceFilter(&voices[v0],calcCoderFreq(f0),0,64,200,0);
    setVoiceFilter(&voices[v1],calcCoderFreq(f1),0,32,200,0);
    setVoiceFilter(&voices[v2],calcCoderFreq(f2),0,12,200,0);
    
    lfoSetup(l0,5,0,0,0);

    obj_connect(objects_first_input_id[VOICE____]+v0*VOICES_INPUTS_NB+VSPW+w,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
    obj_connect(objects_first_input_id[VOICE____]+v1*VOICES_INPUTS_NB+VSPW+w,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
    obj_connect(objects_first_input_id[VOICE____]+v2*VOICES_INPUTS_NB+VSPW+w,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);

    obj_connect(objects_first_input_id[VOICE____]+v0*VOICES_INPUTS_NB+VSPW+w2,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
    obj_connect(objects_first_input_id[VOICE____]+v1*VOICES_INPUTS_NB+VSPW+w2,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
    obj_connect(objects_first_input_id[VOICE____]+v2*VOICES_INPUTS_NB+VSPW+w2,objects_first_output_id[ADSR_____]+adsr*ADSR_OUTPUTS_NB+ADSR_SHAPE);
    
    obj_connect(objects_first_input_id[ADSR_____]+adsr*ADSR_INPUTS_NB+STAR,objects_first_output_id[TBUTTON__]+b*TBUT_OUTPUTS_NB+TOUCH_BUTTON);

    asetup(adsr,18,0,50,35,ADSR_MAX_LEVEL_CODERS);

    voices[v0].phase=0;
    voices[v1].phase=0;
    voices[v2].phase=0;
    
}
#endif  // TEST_A

#ifdef TEST_CODERS
// ================= coder test =====================
// prints every change of CK, DT or SW read by the coder handler, position by position, with the detent counted and the value of the coder
// the first lines give the state of every position at start-up
// tbget(tb) clears the log and restarts ; without any change for TEST_END_WAIT_MS, the test ends

extern CoderLogEntry     coderLog[CODER_LOG_LEN];
extern volatile uint16_t coderLogHead, coderLogTail;
extern volatile uint32_t coderLogLost;


    extern volatile int16_t*  coderTimerCount;                     // values of the coders (coder.cpp)
    extern volatile uint16_t* coderCountMaxi;                      // maxima of the coders (coder.cpp)

extern uint16_t          menu0MaxCoders[CODER_NB];
extern volatile int16_t  menu0Coders[CODER_NB];
extern CoderPhys         coderPhys[];

// ----- acceleration and coarse step of the coders -----
// every step: tbget(tb) starts it, a new tbget(tb) ends it
// a frequency coder (maximum VCES_MAX_FREQ_CODERS) and an attenuator (maximum 255) ; every detent of these coders is printed
// (from the log of the coder handler) with its change of value and the time since the previous detent: the change gives
// the factor of the acceleration (1, 4, 16, 64) or the coarse step (CODER_COARSE_PITCH, touch button CODER_COARSE_TOUCH held)

#define ACC_TEST_CODER_F   1                                    // logical number of the coder tested as a frequency coder
#define ACC_TEST_CODER_A   2                                    // logical number of the coder tested as an attenuator
#define ACC_TEST_F_START   2000                                 // value of the frequency coder at the start of a step
#define ACC_TEST_A_MAX     255

struct AccTestStep {
    const char* text;                                           // what to do, what should be seen
    bool        reset;                                          // values set back to their start at the beginning of the step
};

static const AccTestStep accTestSteps[] = {
    { "coder F: turn SLOWLY about 10 detents (more than 80 ms apart) -> every change +1 or -1", true },
    { "coder F: one FAST turn -> changes +1, then +4, +16, +64 as the speed grows", true },
    { "coder F: turn FAST, stop short and turn ONE detent back -> that detent gives -1", true },
    { "coder F: turn FAST up to the top, then down to the bottom -> stops exactly at the top value, then at 0", false },
    { "coder F: HOLD touch button CODER_COARSE_TOUCH and turn slowly, then fast, both ways -> every change +-CODER_COARSE_PITCH", true },
    { "coder A (attenuator 0-255): FAST turns, with and without touch button CODER_COARSE_TOUCH -> +1 then +2 at most, the touch button changes nothing", true },
};

static void accTestReset(uint16_t maxF,uint16_t maxA,int16_t valF,int16_t valA)
{
    const uint32_t irq = save_and_disable_interrupts();         // the coder interrupt writes the same values
    menu0MaxCoders[ACC_TEST_CODER_F] = maxF;
    menu0MaxCoders[ACC_TEST_CODER_A] = maxA;
    menu0Coders[ACC_TEST_CODER_F] = valF;
    menu0Coders[ACC_TEST_CODER_A] = valA;
    restore_interrupts(irq);
}

void test_coders()
{

    //test_coder_acc();

    printf("\n========== coder test: every change of CK, DT or SW read by the coder handler ==========\n");
    printf("columns: time (ms), position, CK DT SW, detent counted, value of the coder\n");
    printf("tbget(%u) clears the log and restarts ; without any change for %lu s, the test ends\n", tb, (unsigned long)(TEST_END_WAIT_MS / 1000));

    if (coderTimerCount != nullptr && coderCountMaxi != nullptr) {      // every coder as a frequency coder: maximum 4498, start 2000
        for (uint8_t i = 0; i < CODER_NB; i++) { coderCountMaxi[i] = VCES_MAX_FREQ_CODERS; coderTimerCount[i] = 2000; }
    }
    else printf("coderSetup not done: no maximum set\n");

    uint32_t last = millisCounter;                              // time of the last change printed
    uint32_t lost = coderLogLost;
    while (millisCounter - last < TEST_END_WAIT_MS) {
        fillVoices();

        static bool coarseLast = false;                                  // coarse touch button: print its changes
        if (coderTouchB != nullptr && coderTouchB[CODER_COARSE_TOUCH] != coarseLast) {
            coarseLast = coderTouchB[CODER_COARSE_TOUCH]; printf("   coarse touch %u: %u\n", CODER_COARSE_TOUCH, coarseLast); }

        if (tbget(tb)) {                                        // restart: log cleared
            while (tbget(tb)) { fillVoices(); }
            coderLogTail = coderLogHead;
            last = millisCounter;
            printf("\n---------- restart ----------\n");
        }
        while (coderLogTail != coderLogHead) {
            const CoderLogEntry e = coderLog[coderLogTail & (CODER_LOG_LEN - 1)];
            coderLogTail = coderLogTail + 1;
            printf("%8lu  pos %2u  ck %u dt %u sw %u", (unsigned long)e.time, e.pos, (e.raw >> 2) & 1, (e.raw >> 1) & 1, e.raw & 1);
            if (e.detent != 0) printf("  detent %+d  value %d", e.detent, e.value);
            printf("\n");
            last = millisCounter;
            fillVoices();
        }
        if (coderLogLost != lost) {
            printf("   %lu entries lost (log full)\n", (unsigned long)(coderLogLost - lost));
            lost = coderLogLost;
        }
    }
    printf("========== end of the coder test ==========\n\n");

    int16_t coders_value[CODER_NB];
    memset(coders_value,0x00,CODER_NB*2);
    memset(menu0MaxCoders,0x01,CODER_NB*2);
    for(uint8_t i=0;i<CODER_NB;i++) printf("max%u:%u\n",i,menu0MaxCoders[i]);
    while(1){
        for(uint8_t c=0;c<CODER_NB;c++){
            uint16_t cc=menu0Coders[c];
            if(coders_value[c]!=cc){
                coders_value[c]=cc;
                printf("c:%u %u\n",c,cc);
            }
        }
    }
}    
#endif  // TEST_CODERS

#ifdef TEST_WSLEDS
// ================= ws2812 test =====================
// LEDs 0 to 7: brightness 0 to 7 ; LEDs 8 to WS_TEST_LEDS-1: a single LED lit, going back and forth
// tbget(tb): next colour (0 to 31, 0 = off) for every LED of the test ; tbget(WS_TEST_TB_END): end of the test
// the LEDs are written by setWsLeds and sent by bb_leds_handler (1 kHz interrupt, every WS_REFRESH_MS ms)

#define WS_TEST_LEDS     NBLEDS                                 // the whole strip
#define WS_TEST_LEVELS   8                                      // LEDs 0 to 7: brightness 0 to 7
#define WS_TEST_STEP_MS  120                                    // time of the moving LED on each position
#define WS_TEST_TB_END   6                                      // touch button that ends the test
#define WS_TEST_BYTE(col,lev)  ((uint8_t)(((lev) << 5) | (col)))

static_assert(WS_TEST_LEDS <= NBLEDS && WS_TEST_LEDS > WS_TEST_LEVELS + 1,
    "WS_TEST_LEDS must not exceed NBLEDS and must leave at least 2 LEDs for the moving one");

void test_wsleds()
{
    static bool all[WS_TEST_LEDS];                              // every LED modified
    for (uint8_t i = 0; i < WS_TEST_LEDS; i++) all[i] = true;
    uint8_t leds[WS_TEST_LEDS];
    uint8_t col = 1;                                            // white
    uint8_t pos = WS_TEST_LEVELS;                               // position of the moving LED
    int8_t  dir = 1;

    printf("\n========== ws2812 test (%u LEDs) ==========\n", WS_TEST_LEDS);
    printf("LEDs 0 to %u: brightness 0 to 7 ; LEDs %u to %u: one LED going back and forth\n", WS_TEST_LEVELS - 1, WS_TEST_LEVELS, WS_TEST_LEDS - 1);
    printf("tbget(%u): next colour ; tbget(%u): end of the test\n", tb, WS_TEST_TB_END);
    printf("   colour %u\n", col);

    bool newCol = true;                                         // whole test zone to be written
    bool tbLast = tbget(tb);
    uint32_t t0 = millisCounter;

    while (!tbget(WS_TEST_TB_END)) {
        fillVoices();

        const bool tbNow = tbget(tb);
        if (tbNow && !tbLast) {                                 // new touch: next colour
            col = (col + 1) & 0x1f;
            printf("   colour %u\n", col);
            newCol = true;
        }
        tbLast = tbNow;

        if (newCol) {                                           // every LED of the test zone
            newCol = false;
            memset(leds, 0, WS_TEST_LEDS);
            for (uint8_t l = 0; l < WS_TEST_LEVELS; l++) leds[l] = WS_TEST_BYTE(col, l);
            leds[pos] = WS_TEST_BYTE(col, 7);
            setWsLeds(leds, 0, WS_TEST_LEDS, all);
        }

        if (millisCounter - t0 >= WS_TEST_STEP_MS) {            // moving LED: only the 2 LEDs that change are written
            t0 = millisCounter;
            const uint8_t old = pos;
            if (pos + dir < WS_TEST_LEVELS || pos + dir >= WS_TEST_LEDS) dir = -dir;
            pos += dir;
            leds[old] = 0;
            leds[pos] = WS_TEST_BYTE(col, 7);
            const uint8_t first = (old < pos) ? old : pos;
            setWsLeds(&leds[first], first, 2, all);
        }
    }

    memset(leds, 0, WS_TEST_LEDS);                              // every LED of the test off
    setWsLeds(leds, 0, WS_TEST_LEDS, all);
    printf("========== end of the ws2812 test ==========\n\n");
}
#endif  // TEST_WSLEDS

void testSetup()
{
#ifdef TEST_WSLEDS
    test_wsleds();
#endif

#ifdef TEST_CODERS
    test_coders();
#endif

#ifdef TEST_PING    
    test_ping_init();return;
#endif

#ifdef TEST_REVERB
    test_reverb();
#endif

#ifdef TEST_SYNTH_LEVEL
    test_synth_level();
#endif

#ifdef OLD_TEST
    oldTest();
#endif

#ifdef TEST_A
    test_A();
#endif
}

// ----- repérage cablage ------

#define NC 18
#define NT 16 

void pr(const char* s1,uint8_t n1,volatile int16_t* v,const char* s2,uint8_t n2,volatile bool* x,const char* s3,uint8_t n3,volatile bool* y){
    const char z=0x00;
    if(s2==nullptr){s2=&z;}
    printf("%s ",s1);for(uint8_t i=0;i<n1;i++){printf("%u ",v[i]);}
    printf("%s ",s2);for(uint8_t i=0;i<n2;i++){printf("%u ",x[i]);}
    printf("%s ",s3);for(uint8_t i=0;i<n3;i++){printf("%u ",y[i]);}
    printf("\n");
}

void tc_clear(uint8_t n,volatile int16_t* v){for(uint8_t i=0;i<n;i++){v[i]=0;}}
void tc_clear(uint8_t n,volatile bool* v){for(uint8_t i=0;i<n;i++){v[i]=0;}}

void cablage(){

    // coders
    char ca[8];memcpy(ca,"coders ",8);
    volatile int16_t c[NC];tc_clear(NC,c);
    int16_t cc[NC];tc_clear(NC,cc);

    // switchs
    char sa[8];memcpy(sa,"switchs",8);
    uint16_t sMaxi[NC];for(uint8_t i=0;i<NC;i++){sMaxi[i]=10000;}
    volatile bool s[NC];tc_clear(NC,s);
    bool ss[NC];tc_clear(NC,ss);

    // touch
    char ta[8];memcpy(ta,"touchs ",8);
    uint16_t maxi[NC];for(uint8_t i=0;i<NC;i++){maxi[i]=10000;}
    volatile bool t[NT];tc_clear(NT,t);
    bool tt[NT];tc_clear(NT,tt);

    coderSetup(c,s,t,maxi,NC);

    pr("coders ",NC,c," switchs ",NC,s," touchs ",NT,t);

    while(1){
    
        debug_ticker();

        for(uint8_t i=0;i<NC;i++){
            if(cc[i]!=c[i]){cc[i]=c[i];pr(ca,NC,c,nullptr,NC,s,nullptr,NT,t);}
        }
        for(uint8_t i=0;i<NC;i++){
            if(ss[i]!=s[i]){ss[i]=s[i];pr(sa,NC,c,nullptr,NC,s,nullptr,NT,t);}
        }
        for(uint8_t i=0;i<NT;i++){
            if(tt[i]!=t[i]){tt[i]=t[i];pr(ta,NC,c,nullptr,NC,s,nullptr,NT,t);}
        }
    }
}


// ================= sequencer test (TEST_SEQ) =====================
// a monitor, without steps: every second, the console shows what the clock input of SEQ0 receives
//      calls: passages in update_inputs (case SEQ_CK_) ; up / down: edges seen ; upd: calls of seqUpdate
//      then the clock input (id, value, trigger mode, trigger level, source output) and the counter (run bit, step, count ; 255: before the first step)
#ifdef TEST_SEQ

extern int16_t  seq_ctl_input_id[MAX_SEQ][SEQ_INPUTS_NB];
extern int16_t  ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern int16_t  ctl_input_srce[TOTAL_INPUTS_ID_REAL];
extern uint8_t  ctl_input_trig[TOTAL_INPUTS_ID_REAL];
extern int16_t  ctl_input_tlev[TOTAL_INPUTS_ID_REAL];
extern uint8_t  seqStatus[MAX_SEQ];
extern uint8_t  seqStep[MAX_SEQ];
extern uint8_t  seqCount[MAX_SEQ];
extern volatile uint32_t millisCounter;

static volatile uint32_t tsCkCalls=0;          // written by the interrupt, read by the main loop
static volatile uint32_t tsCkUp=0;
static volatile uint32_t tsCkDown=0;
static volatile uint32_t tsUpd=0;

void __not_in_flash_func(testSeqCk)(uint8_t seq,bool up,bool down)         // interrupt: clock input of a sequencer (update_inputs, case SEQ_CK_)
{
    if(seq!=0){return;}
    tsCkCalls++;
    if(up){tsCkUp++;}
    if(down){tsCkDown++;}
}

void __not_in_flash_func(testSeqUpd)(uint8_t seq)                          // interrupt: seqUpdate called
{
    if(seq==0){tsUpd++;}
}

void testSeqPrint()                                                         // main loop (seqPoll): one line every second
{
    static uint32_t last=0;
    if((millisCounter-last)<1000){return;}
    last=millisCounter;
    const int16_t id=seq_ctl_input_id[0][SEQ_CK];
    printf("SEQ0 ck calls:%lu up:%lu down:%lu upd:%lu | in id:%d val:%d trig:%u tlev:%d srce:%d | run:%u step:%u count:%u\n",
           (unsigned long)tsCkCalls,(unsigned long)tsCkUp,(unsigned long)tsCkDown,(unsigned long)tsUpd,
           id,ctl_input_val[id],ctl_input_trig[id],ctl_input_tlev[id],ctl_input_srce[id],
           seqStatus[0]&SEQ_S_RUN_BIT,seqStep[0],seqCount[0]);
}

#endif  // TEST_SEQ



/*

// **** test voice ****

        Voice*      testV;
        uint8_t     voice=0;
        uint8_t     wave=WSIN;
        
        uint16_t    coderF=calcCoderFreq(440);
        uint16_t    coderFAtt=0;        
        int8_t      cr=0;
        uint8_t     crAtt=0;

        int16_t     coderFilterF=coderF+INCRNB;
        int16_t     coderFilterFAtt=0;
        int16_t     coderFilterLevAtt=0;
        int16_t     coderFilterRes=0;
        int16_t     coderFilterResAtt=0;

        uint16_t    coderWA[BASIC_WAVES_NB];
        uint16_t    coderWAA[BASIC_WAVES_NB];

        uint16_t    coderGA=1;
        uint16_t    coderGAA=0;

void testVoiceInit(uint8_t vv,uint8_t w)
{
        voice=vv;
        testV=&voices[voice];                           
        wave=w;
        coderF=calcCoderFreq(440);
        coderFAtt=0;        
        cr=0;
        crAtt=0;

        coderFilterF=coderF+INCRNB;
        coderFilterFAtt=0;
        coderFilterLevAtt=MAX_ATT_CODER_VAL;
        coderFilterRes=252;
        coderFilterResAtt=0;

        for(uint8_t w=0;w<BASIC_WAVES_NB;w++){coderWA[w]=0;}
        coderWA[wave]=WAVE_LEVEL_STEPS/3;

        for(uint8_t w=0;w<BASIC_WAVES_NB;w++){coderWAA[w]=0;}
        coderWAA[wave]=0;

        coderGA=LEVEL_STEPS-1;
        coderGAA=0;
        
        vsetup(voice,coderF,coderFAtt,coderWA[wave],coderWAA[wave],cr,crAtt,wave,coderFilterF,coderFilterFAtt,coderFilterLevAtt,coderFilterRes,coderFilterResAtt,coderGA,coderGAA,63,0,0,0); 
}

void testVoice()
{ 
            Voice* v=testV;

            fillVoices();

            if( 
                   v->coderFreq             != coderF
                || v->coderFreqAtt          != coderFAtt
                || v->coderCycleR           != cr
                || v->coderCycleRAtt        != crAtt
                || v->coderFilterFreq       !=coderFilterF
                || v->coderFilterFreqAtt    != coderFilterFAtt
                || v->coderFilterLevAtt     != coderFilterLevAtt
                || v->coderFilterRes        != coderFilterRes
                || v->coderFilterResAtt     != coderFilterResAtt
                || v->coderWaveAmpl[0]      != coderWA[0]
                || v->coderWaveAmpl[1]      != coderWA[1]
                || v->coderWaveAmpl[2]      != coderWA[2]
                || v->coderWaveAmpl[3]      != coderWA[3]
                || v->coderWaveAmpl[4]      != coderWA[4]
                || v->coderWaveAmpl[5]      != coderWA[5]
                || v->coderGenAmpl          != coderGA
                || v->coderGenAmplAtt       != coderGAA
            )
            {
                dumpVoices(v,voice);

                coderF                  = v->coderFreq;         
                coderFAtt               = v->coderFreqAtt;      
                cr                      = v->coderCycleR;
                crAtt                   = v->coderCycleRAtt;
                coderFilterF            = v->coderFilterFreq;
                coderFilterFAtt         = v->coderFilterFreqAtt;
                coderFilterLevAtt       = v->coderFilterLevAtt;
                coderFilterRes          = v->coderFilterRes;
                coderFilterResAtt       = v->coderFilterResAtt;
                coderWA[0]              = v->coderWaveAmpl[0];
                coderWA[1]              = v->coderWaveAmpl[1];
                coderWA[2]              = v->coderWaveAmpl[2];
                coderWA[3]              = v->coderWaveAmpl[3];
                coderWA[4]              = v->coderWaveAmpl[4];
                coderWA[5]              = v->coderWaveAmpl[5];
                coderGA                 = v->coderGenAmpl;
                coderGAA                = v->coderGenAmplAtt;
            }
}
*/
// ================= interrupt profile (TEST_IRQ_PROF) =====================
// every IRQ_PROF_PRINT_MS: for each handler of pwm_irq_handler (util.cpp), mean and longest time in us since the previous line
#ifdef TEST_IRQ_PROF
extern volatile uint32_t irqProfMax[IRQ_PROF_NB];
extern volatile uint32_t irqProfSum[IRQ_PROF_NB];
extern volatile uint32_t irqProfCnt;
extern volatile uint32_t adsrProfMax, adsrProfLevelUs;                 // miscControls.cpp
extern volatile uint8_t  adsrProfAdsr, adsrProfStage, adsrProfFlags;

static const char *const irqProfName[IRQ_PROF_NB]={"coder","lfo","adsr","lfmScope","ampGlide","filtGlide","leds","total"};

void testIrqProfPrint()                                                     // main loop (seqPoll)
{
    static uint32_t last=0;
    if((millisCounter-last)<IRQ_PROF_PRINT_MS){return;}
    last=millisCounter;
    uint32_t mx[IRQ_PROF_NB],sm[IRQ_PROF_NB];
    const uint32_t irqState=save_and_disable_interrupts();                  // consistent copy: the interrupt cannot write during it
    for(uint8_t i=0;i<IRQ_PROF_NB;i++){mx[i]=irqProfMax[i];sm[i]=irqProfSum[i];irqProfMax[i]=0;irqProfSum[i]=0;}
    const uint32_t cnt=irqProfCnt;irqProfCnt=0;
    const uint32_t aMax=adsrProfMax, aLev=adsrProfLevelUs;                     // slowest pass of one envelope (adsrHandler, miscControls.cpp)
    const uint8_t  aNum=adsrProfAdsr, aStage=adsrProfStage, aFlags=adsrProfFlags;
    adsrProfMax=0;
    restore_interrupts(irqState);
    if(cnt==0){printf("irq prof: no interrupt\n");return;}
    printf("irq prof (%lu irq, us mean/max):",(unsigned long)cnt);
    for(uint8_t i=0;i<IRQ_PROF_NB;i++){
        const uint32_t m10=(sm[i]*10)/cnt;                                  // mean in tenths of us
        printf(" %s %lu.%lu/%lu",irqProfName[i],(unsigned long)(m10/10),(unsigned long)(m10%10),(unsigned long)mx[i]);
    }
    printf("\n   slowest adsr pass: adsr %u, stage %u (0 off 1 att 2 dec 3 sus 4 rel), flags 0x%x (1 led 2 level 4 gate 8 scope), %lu us, level update %lu us\n",
           aNum,aStage,aFlags,(unsigned long)aMax,(unsigned long)aLev);
}
#endif  // TEST_IRQ_PROF