#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "pico/stdlib.h"
#include "const.h"
#include "coder.h"
#include "util.h"
#include "std_utils.h"
#include "menus.h"
#include "leds.h"
#include "frequences.h"
#include "miscControls.h"
#include "adsr.h"
#include "bb_i2s.h"
#include "input_tables_management.h"
#include "sound_level_management.h"
#include "sequencer.h"
#include "hardware/sync.h"
#include "tests.h"
#include "screen.h"
#include "display_esp.h"

#ifdef ST7789
#include "st7789.h"
#endif

extern int16_t  ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern char     ctl_input_name[TOTAL_INPUTS_ID_REAL][IN_OUT_NAME_LEN];
extern int16_t  ctl_input_srce[TOTAL_INPUTS_ID_REAL];
extern int16_t  ctl_input_shft[TOTAL_INPUTS_ID_REAL];                      // all inputs values shift type (0 no shift ; 1 +0x8000)
extern uint8_t  ctl_input_trig[TOTAL_INPUTS_ID_REAL];                      // all inputs trig type (0 no trig ; 1 up ; 2 down ; 3 both)
extern int16_t  ctl_input_tlev[TOTAL_INPUTS_ID_REAL];                      // all inputs trig level

extern char     ctl_output_name[MAX_OUTPUTS_REAL][IN_OUT_NAME_LEN];
extern int16_t  ctl_output_id_chain[];

extern volatile uint32_t millisCounter;

extern volatile uint32_t i2sUnderruns;

extern volatile bool dumpRequest; 
extern volatile uint8_t dumpLine;

extern volatile bool tbut[MAX_TBUT];
bool oldTbut[MAX_TBUT];

uint8_t tbLeds[TB_WS_2SHOW];
bool tbLedsMask[TB_WS_2SHOW];



// mapping

void inputsInit(){
memset(ctl_input_srce,0x00,sizeof(ctl_input_srce));
}

extern Voice voices[MAX_VOICES];

// frequences/ampl/lfos

//volatile int16_t voicesWaveAmplCoders[MAX_VOICES][VCES_OUTPUTS_NB];

extern float lfosFrequency[];                       // current lfo freq
extern uint16_t lfosCodersFreq[];
extern uint16_t lfosCodersFreqAtt[];
extern uint16_t lfosCoderCycleR[];
extern uint16_t lfosCoderCycleRAtt[];
extern uint16_t lfosCycleR[MAX_LFO];
extern uint16_t* lfosVar[];
extern int32_t lfoScopeBuffer[];
extern int32_t lfoScopeBufReal[];
extern int32_t* waveformTable[];
extern volatile int16_t menuLfosCoders[];
extern int16_t lfo_ctl_input_id[][LFO_INPUTS_NB];

extern uint16_t* vcesVarF[];
uint16_t tempVceCoderFreq[MAX_VOICES];                      // pour accéder d'un ptr aux coders de freq
uint16_t tempVceCoderFreqAtt[MAX_VOICES];
uint16_t tempVceCoderCycleR[MAX_VOICES];
uint16_t tempVceCoderCycleRAtt[MAX_VOICES];

extern volatile int16_t menuVcesCodersF[];
extern int32_t voicesScopeDataBuffer[];

extern uint16_t* vcesVarM[];
uint16_t tempVcesCoderAmp[VCES_OUTPUTS_NB][MAX_VOICES];     // pour accéder d'un ptr aux ampl (sin, ampl tri etc)
extern volatile int16_t menuVcesCodersM[];

uint16_t tempVcesCoderAtt[VCES_OUTPUTS_NB][MAX_VOICES];      // pour accéder d'un ptr aux att (sin, ampl tri etc)

extern uint16_t* vcesVarE[];
uint16_t tempVceCoderGenAmp[MAX_VOICES];
uint16_t tempVceCoderGenAmpAtt[MAX_VOICES];
uint16_t tempVceCoderEcho[MAX_VOICES];
uint16_t tempVceCoderEchoAtt[MAX_VOICES];
uint16_t tempVceCoderRevb[MAX_VOICES];
uint16_t tempVceCoderRevbAtt[MAX_VOICES];
extern volatile int16_t menuVcesCodersE[];

extern uint16_t* vcesVarFi[];
uint16_t tempVceCoderFiFreq[MAX_VOICES];
uint16_t tempVceCoderFiFreqAtt[MAX_VOICES];
uint16_t tempVceCoderFiLevAtt[MAX_VOICES];
uint16_t tempVceCoderFiRes[MAX_VOICES];
uint16_t tempVceCoderFiResAtt[MAX_VOICES];
extern volatile int16_t menuVcesCodersFi[];


extern uint16_t adsrCoderAtt[MAX_ADSR];                      // attack duration coder
extern uint16_t adsrCoderDec[MAX_ADSR];
extern uint16_t adsrCoderSus[MAX_ADSR];
extern uint16_t adsrCoderRel[MAX_ADSR];
extern uint16_t adsrCoderLev[MAX_ADSR];
extern uint16_t adsrCoderAttAtt[MAX_ADSR];
extern uint16_t adsrCoderDecAtt[MAX_ADSR];
extern uint16_t adsrCoderSusAtt[MAX_ADSR];
extern uint16_t adsrCoderRelAtt[MAX_ADSR];
extern uint16_t adsrCoderLevAtt[MAX_ADSR];
extern uint8_t  adsrMode[MAX_ADSR];                           // modes of the ADSR, one bit per AdsrModes (adsr.cpp)
extern uint16_t adsrCoderShape[ADSR_SHAPE_STAGES][MAX_ADSR];  // shape coders of the attack, the decay and the release (adsr.cpp)
extern uint16_t adsrCoderCreux[ADSR_SHAPE_STAGES][MAX_ADSR];  // creux coders

extern volatile int16_t menuAdsrCoders[];
extern uint16_t* adsrVar[];
extern int32_t  adsrScopeBufReal[MAX_ADSR*ADSR_SCOPE_BUFFER_LEN];
extern bool     adsrScopeDisp[];
extern int16_t  adsr_ctl_input_id[MAX_ADSR][ADSR_INPUTS_NB];

extern uint16_t lfmCoder[LFM_INPUTS_NB][MAX_LFM];
extern uint16_t lfmCoderAtt[LFM_INPUTS_NB][MAX_LFM];
extern uint8_t  lfmInputType[LFM_INPUTS_NB][MAX_LFM];
extern uint8_t  lfmCh[];
extern int16_t  lfmOutputValues[MAX_LFM];
extern int16_t  intermediateOutputValues[MAX_LFM];
extern volatile int16_t menuLfmCoders[];
extern uint16_t* lfmVar[];                          // ptr sur les valeur du coder de l'input pour chaque mux
uint16_t tempLfmCoders[CODER_NB][MAX_LFM];    // lfmVar ne peut vas être utilisé pour modifier directement lfmCoder qui est "ré-encodé" dans setLfm
extern int32_t  lfmScopeBufReal[MAX_LFM*LFM_SCOPE_BUFFER_LEN];
extern bool     lfmScopeDisp[];

extern uint16_t echoCoderDur[MAX_ECHO];
extern uint16_t echoCoderInj[MAX_ECHO];
extern uint16_t echoCoderRet[MAX_ECHO];
extern uint16_t echoCoderDurAtt[MAX_ECHO];
extern uint16_t echoCoderInjAtt[MAX_ECHO];
extern uint16_t echoCoderRetAtt[MAX_ECHO];
extern volatile int16_t menuEchoCoders[];
extern uint16_t* echoVar[];

extern uint16_t revbCoderDur[MAX_REV];
extern uint16_t revbCoderShi[MAX_REV];
extern uint16_t revbCoderRet[MAX_REV];
extern uint16_t revbCoderDurAtt[MAX_REV];
extern uint16_t revbCoderShiAtt[MAX_REV];
extern uint16_t revbCoderRetAtt[MAX_REV];
extern volatile int16_t menuRevbCoders[];
extern uint16_t* revbVar[];

volatile bool codersSw[CODER_NB];                           // the coder IRQ handler scans all the physical coders
volatile bool codersTB[CODER_NB];                           // coder it handler scans all touchButtons
extern volatile bool* coderTouchB;
//bool oldCTB[CODER_NB];

extern uint16_t seqCoderGLev[MAX_SEQ];
extern uint16_t seqCoderGLevAtt[MAX_SEQ];
extern uint16_t seqCoderMode[MAX_SEQ];
extern uint16_t seqCoderStepsNb[MAX_SEQ];
extern uint16_t seqCoderStepLev[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];
extern volatile int16_t menuSeqCoders[];
extern uint16_t* seqVar[];
extern uint8_t seqMode[];
extern uint8_t seqStepsNb[];
extern uint8_t seqStatus[MAX_SEQ];
extern uint8_t seqChanCtl[MAX_SEQ][SEQ_CHANNEL_NB];
extern uint8_t seqStepCtl[MAX_SEQ][SEQ_STEP_NB][SEQ_CHANNEL_NB];

extern volatile int16_t menuChanCoders[];                   // channel menu of a sequencer (boumboum.cpp)
extern uint16_t menuMaxChanCoders[];
extern uint16_t* chanVar[];

uint8_t menuLevel=0;                                        // depth of the menus: +1 at every entry in coders_for_menu, -1 at every exit (1: first-level menu)

extern uint16_t genSynthLevelCoder;                         // general level of the synth (sound_level_management.cpp)
extern uint16_t genSynthLevelAttCoder;
extern int32_t  genSynthLevel;

// sequencer
// sequencers menu (one line per sequencer):
//      coder 0: choice of the sequencer ; its switch goes back to the general menu
//      coders SEQGLEV and SEQGLEVATT: general level of the sequencer and attenuator of its level input
//      coder SEQMODE: mode (Seq_modes, const.h)
//      coder SEQSTEPSNB: number of steps
//      switch SUB_MENU_SWITCH (the switch of the mode coder): opens the channel menu of the line
//      switch SEQ_START_STOP_SW: start / stop of the sequencer (red triangle: running, _ stopped, after its number) ;
//      switch SEQ_RESET_SW: back to the start of the course of the mode (seqRestart)
// channel menu (one line per channel): coder 0 chooses the channel, its switch goes back to the sequencers menu ;
//      coders CHANSTEP0..7: levels of the 8 steps of the current segment, their switches turn the gates of the steps on and off ;
//      coder CHANSEG: current segment of the channel ; its switch turns the channel on and off
//      line: channel, on (red triangle) or off ('_'), segment, then for every step its level and its gate (red triangle: active)
// in both menus, GLCODER and GLCODERATT set the general level of the synth, as in every menu


uint8_t  curSeq=0;
uint8_t  curSeqChannel[MAX_SEQ];
uint16_t curSeqSegment[MAX_SEQ][SEQ_CHANNEL_NB];            // current segment of every channel (uint16_t: a menu var table can point at it)

void seqMenuInit()
{
    curSeq=0;
    for(uint8_t s=0;s<MAX_SEQ;s++){
        curSeqChannel[s]=0;
        for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
            curSeqSegment[s][c]=0;
        }
    }
}

#ifndef ST7789
// pictogram of every mode, in the order of Seq_modes (index = seqMode): LNK_ICON_FLAG + pictogram number, the pictograms being loaded
// in the ESP as numbers SEQ_PICTO_FIRST + mode by setup() ; in a text, preceded by LNK_ICON_MIDDLE
char pictos[SEQ_MODES_NB]={        
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_UP_FR),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_DOWN_FR),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_UD_FR),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_UP_OW),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_DOWN_OW),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_UD_OW),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_DU_OW),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_RND_FR),
    LNK_ICON_CODE(SEQ_PICTO_FIRST+SEQM_RND_OW)
};
#endif

// mapping

#define MAPPING_CODER_NB 6
volatile int16_t mappingCoders[CODER_NB];   // [0] curr input nb ; [1] curr_input value ; [2] norm ; [3] shift ; [4] trig ; [5] trig level
uint16_t maxMappingCoders[CODER_NB]={TOTAL_INPUTS_ID_REAL,MAX_OUTPUTS_REAL,3,2,4,0xffff,0,0};

// mapping menu (MAPPING_2): line MM_IN_LINE describes an input, line MM_OUT_LINE an output
//      fields of a line: type of object (coder MM_OBJ_CODER), number of the object (MM_NUMOBJ_CODER), number of the input or output (MM_NUMIO_CODER)
//      switch of MM_OBJ_CODER, the 6 fields filled: if the input is connected to the output described, disconnects it ;
//          otherwise disconnects it from its current output, if any, then connects it to the output described
//      a type without the input (line MM_IN_LINE) or the output (line MM_OUT_LINE) needed is skipped
//      a change of the input loads in line MM_OUT_LINE the output connected to it (empty fields if none)
//      every line in a frame the width of the screen: green without connection, light blue with one
//          (line MM_IN_LINE: the input is connected ; line MM_OUT_LINE: the output feeds at least one input)
//      between the 2 frames, 3 triangles pointing up, one above every field of line MM_OUT_LINE: each one is shown when its field
//          is the same as that of the output feeding the input of line MM_IN_LINE (type, object, output: independent conditions) ;
//          yellow, light blue when the 3 are shown (the output of line MM_OUT_LINE feeds the input of line MM_IN_LINE)
//      under the frames, the inputs connected to the output of line MM_OUT_LINE, one per line (font 0) ; the input of
//          line MM_IN_LINE first, in yellow ; when there are more than MM_LIST_LINES, the last line is "..."

extern volatile int16_t menuMappingCoders[];            // boumboum.cpp
extern uint16_t menuMaxMappingCoders[];
extern uint16_t* mappingVar[];

extern int16_t  ctl_input_id_chain[];
extern int16_t  lfm_ctl_input_id[LFM_INPUTS_NB][MAX_LFM];
extern int16_t  rev_ctl_input_id[REVB_INPUTS_NB][MAX_REV];
extern int16_t  echo_ctl_input_id[ECHO_INPUTS_NB][MAX_ECHO];
extern int16_t  seq_ctl_input_id[][SEQ_INPUTS_NB];
extern int16_t  lfo_ctl_output_id[][LFO_OUTPUTS_NB];
extern int16_t  adsr_ctl_output_id[][ADSR_OUTPUTS_NB];
extern int16_t  tbut_ctl_output_id[][TBUT_OUTPUTS_NB];
extern int16_t  lfm_ctl_output_id[LFM_OUTPUTS_NB][MAX_LFM];
extern int16_t  seq_ctl_output_id[MAX_SEQ][SEQ_OUTPUTS_NB];

extern const char objects_names[][OBJECTS_NAME_LEN];    // input_tables_management.cpp
extern const char lfo_inputs_names[][OBJ_IO_NAME_LEN];
extern const char voices_inputs_names[][OBJ_IO_NAME_LEN];
extern const char adsr_inputs_names[][OBJ_IO_NAME_LEN];
extern const char lfm_inputs_names[][OBJ_IO_NAME_LEN];
extern const char rev_inputs_names[][OBJ_IO_NAME_LEN];
extern const char echo_inputs_names[][OBJ_IO_NAME_LEN];
extern const char seq_inputs_names[][OBJ_IO_NAME_LEN];
extern const char lfo_outputs_names[][OBJ_IO_NAME_LEN];
extern const char adsr_outputs_names[][OBJ_IO_NAME_LEN];
extern const char tbut_outputs_names[][OBJ_IO_NAME_LEN];
extern const char lfm_outputs_names[][OBJ_IO_NAME_LEN];
extern const char seq_outputs_names[][OBJ_IO_NAME_LEN];

uint16_t mappingObj[MM_LINES];                  // type of object of every line (objects.def) ; MM_EMPTY: empty field (uint16_t: a menu var table points at it)
uint16_t mappingObjNum[MM_LINES];               // number of the object
uint16_t mappingIoNum[MM_LINES];                // number of the input (line MM_IN_LINE) or of the output (line MM_OUT_LINE)
static uint16_t mmPrevObj[MM_LINES];            // type before the last move of MM_OBJ_CODER: direction of the skip of the types without the input or output needed
static uint8_t  mmObjNb[OBJECT_TYPES_NB];               // number of objects of every type
static uint8_t  mmIoNb[MM_LINES][OBJECT_TYPES_NB];      // number of inputs ([MM_IN_LINE]) and of outputs ([MM_OUT_LINE]) of every type

static_assert(MM_LIST_LINES >= 2, "the list of the mapping menu needs at least 2 lines");
static uint16_t mmConnSerial=0;                 // +1 at every connection or disconnection made by the menu
static bool     mmLinksValid=false;             // the triangle and the list on the screen are up to date (false: draw them again)
static int16_t  mmLinksIn,mmLinksOut;           // input and output they were drawn for
static uint16_t mmLinksSerial;
static_assert(OBJECT_TYPES_NB < MM_EMPTY && MAX_TBUT < MM_EMPTY, "MM_EMPTY must not be a type or an object number");

static void mappingMenuInit()
{
    memset(mmObjNb,0,sizeof(mmObjNb));
    memset(mmIoNb,0,sizeof(mmIoNb));
    mmObjNb[VOICE____]=MAX_VOICES;  mmIoNb[MM_IN_LINE][VOICE____]=VOICES_INPUTS_NB;                                                 // no control output
    mmObjNb[LFO______]=MAX_LFO;     mmIoNb[MM_IN_LINE][LFO______]=LFO_INPUTS_NB;    mmIoNb[MM_OUT_LINE][LFO______]=LFO_OUTPUTS_NB;
    mmObjNb[ADSR_____]=MAX_ADSR;    mmIoNb[MM_IN_LINE][ADSR_____]=ADSR_INPUTS_NB;   mmIoNb[MM_OUT_LINE][ADSR_____]=ADSR_OUTPUTS_NB;
    mmObjNb[TBUTTON__]=MAX_TBUT;                                                    mmIoNb[MM_OUT_LINE][TBUTTON__]=TBUT_OUTPUTS_NB; // no input
    mmObjNb[LF_MUX___]=MAX_LFM;     mmIoNb[MM_IN_LINE][LF_MUX___]=LFM_INPUTS_NB;    mmIoNb[MM_OUT_LINE][LF_MUX___]=LFM_OUTPUTS_NB;
    mmObjNb[REVERB___]=MAX_REV;     mmIoNb[MM_IN_LINE][REVERB___]=REVB_INPUTS_NB;                                                   // no control output
    mmObjNb[ECHOS____]=MAX_ECHO;    mmIoNb[MM_IN_LINE][ECHOS____]=ECHO_INPUTS_NB;                                                   // no control output
    mmObjNb[SEQUENCER]=MAX_SEQ;     mmIoNb[MM_IN_LINE][SEQUENCER]=SEQ_INPUTS_NB;    mmIoNb[MM_OUT_LINE][SEQUENCER]=SEQ_OUTPUTS_NB;

    for(uint8_t l=0;l<MM_LINES;l++){
        mappingObj[l]=MM_EMPTY;mappingObjNum[l]=MM_EMPTY;mappingIoNum[l]=MM_EMPTY;mmPrevObj[l]=MM_EMPTY;
    }
    for(uint8_t c=0;c<CODER_NB;c++){mappingVar[c]=nullptr;}
    mappingVar[MM_OBJ_CODER-1]=mappingObj;
    mappingVar[MM_NUMOBJ_CODER-1]=mappingObjNum;
    mappingVar[MM_NUMIO_CODER-1]=mappingIoNum;
    menuMappingCoders[0]=MM_IN_LINE;                // line 0 du menu
    menuMappingCoders[MM_OBJ_CODER]=MM_EMPTY;
    menuMappingCoders[MM_NUMOBJ_CODER]=MM_EMPTY;
    menuMappingCoders[MM_NUMIO_CODER]=MM_EMPTY;
}

// id of input io of object o of type t (NO_LINK if none)
static int16_t mmInputId(uint16_t t,uint16_t o,uint16_t io)
{
    if(t>=OBJECT_TYPES_NB || o>=mmObjNb[t] || io>=mmIoNb[MM_IN_LINE][t]){return NO_LINK;}
    switch(t){
        case VOICE____: return voices[o].voice_ctl_input_id[io];
        case LFO______: return lfo_ctl_input_id[o][io];
        case ADSR_____: return adsr_ctl_input_id[o][io];
        case LF_MUX___: return lfm_ctl_input_id[io][o];
        case REVERB___: return rev_ctl_input_id[io][o];
        case ECHOS____: return echo_ctl_input_id[io][o];
        case SEQUENCER: return seq_ctl_input_id[o][io];
        default:        return NO_LINK;
    }
}

// id of output io of object o of type t (NO_LINK if none)
static int16_t mmOutputId(uint16_t t,uint16_t o,uint16_t io)
{
    if(t>=OBJECT_TYPES_NB || o>=mmObjNb[t] || io>=mmIoNb[MM_OUT_LINE][t]){return NO_LINK;}
    switch(t){
        case LFO______: return lfo_ctl_output_id[o][io];
        case ADSR_____: return adsr_ctl_output_id[o][io];
        case TBUTTON__: return tbut_ctl_output_id[o][io];
        case LF_MUX___: return lfm_ctl_output_id[io][o];
        case SEQUENCER: return seq_ctl_output_id[o][io];
        default:        return NO_LINK;
    }
}

// id of the input (line MM_IN_LINE) or of the output (line MM_OUT_LINE) described by the line ; NO_LINK if a field is empty
static int16_t mmLineId(uint8_t line)
{
    if(line==MM_IN_LINE){return mmInputId(mappingObj[line],mappingObjNum[line],mappingIoNum[line]);}
    return mmOutputId(mappingObj[line],mappingObjNum[line],mappingIoNum[line]);
}

// first type from t, in the direction dir (+1 or -1), that has objects and the input or output of the line ; NO_LINK if none
static int16_t mmNextType(uint8_t line,int16_t t,int8_t dir)
{
    for(;t>=0 && t<OBJECT_TYPES_NB;t+=dir){
        if(mmObjNb[t]>0 && mmIoNb[line][t]>0){return t;}
    }
    return NO_LINK;
}

// new value cc of the type coder (already stored in mappingObj[line]): skips the types without the input or output of the line,
// then keeps the number of the object and of the input or output, lowered to the maxima of the new type (0 if the type was empty)
static void mmObjChange(uint8_t line,uint16_t cc)
{
    const uint16_t prev=mmPrevObj[line];
    int16_t t;
    if(prev>=OBJECT_TYPES_NB){                          // empty field: the first type that has the input or output of the line, whatever the direction
        t=mmNextType(line,0,1);
    }
    else{
        const int8_t dir=(cc>prev)?1:-1;
        t=mmNextType(line,(cc>=OBJECT_TYPES_NB)?OBJECT_TYPES_NB-1:cc,dir);
        if(t==NO_LINK){t=prev;}                         // no type further in this direction: the type stays
    }
    if(t==NO_LINK){                                     // no type has what the line needs (not expected)
        mappingObj[line]=MM_EMPTY;mappingObjNum[line]=MM_EMPTY;mappingIoNum[line]=MM_EMPTY;
    }
    else{
        const uint16_t maxObj=mmObjNb[t]-1;
        const uint16_t maxIo=mmIoNb[line][t]-1;
        if(prev>=OBJECT_TYPES_NB || mappingObjNum[line]==MM_EMPTY){mappingObjNum[line]=0;}
        else if(mappingObjNum[line]>maxObj){mappingObjNum[line]=maxObj;}
        if(prev>=OBJECT_TYPES_NB || mappingIoNum[line]==MM_EMPTY){mappingIoNum[line]=0;}
        else if(mappingIoNum[line]>maxIo){mappingIoNum[line]=maxIo;}
        mappingObj[line]=(uint16_t)t;
    }
    mmPrevObj[line]=mappingObj[line];
}

// new value cc of the object or input/output coder (already stored in field[line]): empty while the type is empty, otherwise at most nb[type]-1
static void mmFieldChange(uint16_t* field,uint8_t line,uint16_t cc,const uint8_t* nb)
{
    const uint16_t t=mappingObj[line];
    if(t>=OBJECT_TYPES_NB){field[line]=MM_EMPTY;return;}
    field[line]=(cc>=nb[t])?nb[t]-1:cc;
}

// the 3 field coders take the values of the fields of the line
static void mmCodersLoad(uint8_t line)
{
    menuMappingCoders[MM_OBJ_CODER]=mappingObj[line];
    menuMappingCoders[MM_NUMOBJ_CODER]=mappingObjNum[line];
    menuMappingCoders[MM_NUMIO_CODER]=mappingIoNum[line];
}

// maxima of the 3 field coders for the line, then coderSetup ; while the type is empty, the maxima are MM_EMPTY+1:
// a coder at MM_EMPTY can move both ways, and the first move of the type coder chooses the first type (mmObjChange)
static void mmCoderSetup(uint8_t line)
{
    const uint16_t t=mappingObj[line];
    const bool empty=(t>=OBJECT_TYPES_NB);
    menuMaxMappingCoders[MM_OBJ_CODER]=empty?MM_EMPTY+1:OBJECT_TYPES_NB-1;
    menuMaxMappingCoders[MM_NUMOBJ_CODER]=empty?MM_EMPTY+1:mmObjNb[t]-1;
    menuMaxMappingCoders[MM_NUMIO_CODER]=empty?MM_EMPTY+1:mmIoNb[line][t]-1;
    coderSetup(menuMappingCoders,codersSw,codersTB,menuMaxMappingCoders,MM_LINES);
}

// type, object and number of output out ; false if out is not a control output
static bool mmFindOutput(int16_t out,uint16_t* t,uint16_t* o,uint16_t* io)
{
    for(uint8_t tt=0;tt<OBJECT_TYPES_NB;tt++){
        for(uint8_t oo=0;oo<mmObjNb[tt];oo++){
            for(uint8_t ii=0;ii<mmIoNb[MM_OUT_LINE][tt];ii++){
                if(mmOutputId(tt,oo,ii)==out){*t=tt;*o=oo;*io=ii;return true;}
            }
        }
    }
    return false;
}

// line MM_OUT_LINE: the output connected to the input of line MM_IN_LINE (empty fields if none)
static void mmLoadOutput()
{
    mappingObj[MM_OUT_LINE]=MM_EMPTY;mappingObjNum[MM_OUT_LINE]=MM_EMPTY;mappingIoNum[MM_OUT_LINE]=MM_EMPTY;
    const int16_t in=mmLineId(MM_IN_LINE);
    if(in!=NO_LINK && ctl_input_srce[in]>0){            // srce: 0 (start-up) or NO_LINK (disconnected): no output
        uint16_t t,o,io;
        if(mmFindOutput(ctl_input_srce[in],&t,&o,&io)){
            mappingObj[MM_OUT_LINE]=t;mappingObjNum[MM_OUT_LINE]=o;mappingIoNum[MM_OUT_LINE]=io;
        }
    }
    mmPrevObj[MM_OUT_LINE]=mappingObj[MM_OUT_LINE];
}

// line MM_IN_LINE: the input is connected ; line MM_OUT_LINE: the output feeds at least one input (colour of the frame)
static bool mmLinked(uint8_t line)
{
    const int16_t id=mmLineId(line);
    if(id==NO_LINK){return false;}
    if(line==MM_IN_LINE){return ctl_input_srce[id]>0;}         // srce: 0 (start-up) or NO_LINK (disconnected): no output
    return ctl_output_id_chain[id]!=NO_LINK;
}

// name of input or output io of type t (line MM_IN_LINE: input ; MM_OUT_LINE: output), MM_IO_CHARS characters ; s: MM_IO_CHARS+1 bytes
static void mmIoName(uint8_t line,uint16_t t,uint16_t io,char* s)
{
    const char* n="";
    char ch=' ';                                        // channel of a sequencer output
    if(line==MM_IN_LINE){
        switch(t){
            case VOICE____: n=voices_inputs_names[io];break;
            case LFO______: n=lfo_inputs_names[io];break;
            case ADSR_____: n=adsr_inputs_names[io];break;
            case LF_MUX___: n=lfm_inputs_names[io];break;
            case REVERB___: n=rev_inputs_names[io];break;
            case ECHOS____: n=echo_inputs_names[io];break;
            case SEQUENCER: n=seq_inputs_names[io];break;
            default:break;
        }
    }
    else{
        switch(t){
            case LFO______: n=lfo_outputs_names[io];break;
            case ADSR_____: n=adsr_outputs_names[io];break;
            case TBUTTON__: n=tbut_outputs_names[io];break;
            case LF_MUX___: n=lfm_outputs_names[io];break;
            case SEQUENCER:                             // order of the outputs (const.h): the value of every channel, the gate of every channel, then the others
                if(io<SEQ_CHANNEL_NB)        {n=seq_outputs_names[SEQ_CH_VALUE];ch=(char)('0'+io);}
                else if(io<2*SEQ_CHANNEL_NB) {n=seq_outputs_names[SEQ_GEN_GATE];ch=(char)('0'+io-SEQ_CHANNEL_NB);}
                else                         {n=seq_outputs_names[SEQ_COUNTER_RESET+io-2*SEQ_CHANNEL_NB];}
                break;
            default:break;
        }
    }
    snprintf(s,MM_IO_CHARS+1,"%-*.*s%c",OBJ_IO_NAME_LEN-1,OBJ_IO_NAME_LEN-1,n,ch);
}

// the 3 fields in columns (type, number of the object, input or output), MM_TEXT_CHARS characters ; an empty field is blank ; s: MM_TEXT_CHARS+1 bytes
static void mmFieldsStr(uint8_t line,uint16_t t,uint16_t o,uint16_t io,char* s)
{
    char typ[MM_TYPE_CHARS+1];
    char num[MM_NUM_CHARS+1];
    char ion[MM_IO_CHARS+1];
    const bool empty=(t>=OBJECT_TYPES_NB);
    if(empty){snprintf(typ,sizeof(typ),"%*s",MM_TYPE_CHARS,"");}
    else{snprintf(typ,sizeof(typ),"%-*.*s",MM_TYPE_CHARS,MM_TYPE_CHARS,objects_names[t]);}
    if(empty || o==MM_EMPTY){snprintf(num,sizeof(num),"%*s",MM_NUM_CHARS,"");}
    else{snprintf(num,sizeof(num),"%-*u",MM_NUM_CHARS,(unsigned)o);}
    if(empty || io==MM_EMPTY){snprintf(ion,sizeof(ion),"%*s",MM_IO_CHARS,"");}
    else{mmIoName(line,t,io,ion);}
    snprintf(s,MM_TEXT_CHARS+1,"%s %s %s",typ,num,ion);
}

// frame of a line: 1 pixel, the width of the screen, from MM_FRAME_Y(line), MM_FRAME_H high (4 rectangles of 1 pixel)
static void mmFrameDsp(uint8_t line,uint16_t col)
{
#ifndef ST7789
    const uint16_t y=MM_FRAME_Y(line);
    lnk_clear(0,y,TFT_W,1,col);                         // top
    lnk_clear(0,y+MM_FRAME_H-1,TFT_W,1,col);            // bottom
    lnk_clear(0,y,1,MM_FRAME_H,col);                    // left
    lnk_clear(TFT_W-1,y,1,MM_FRAME_H,col);              // right
#endif
}

// displays a line of the mapping menu: its frame (green: no connection ; light blue: connected), then the 3 fields centred in it
static void mmLineDsp(uint8_t line,bool rev)
{
    mmFrameDsp(line,mmLinked(line)?MM_COL_LINKED:MM_COL_FREE);
    char b[MM_TEXT_CHARS+1];
    mmFieldsStr(line,mappingObj[line],mappingObjNum[line],mappingIoNum[line],b);
    const uint16_t fgc=rev?COL_BLACK:MM_COL_TEXT;
    const uint16_t bgc=rev?MM_COL_TEXT:COL_BLACK;
    display((TFT_W-MM_TEXT_CHARS*LNK_FONT32_W)/2,MM_FRAME_Y(line)+2,b,fgc,bgc,MM_FONT);
}

// the triangle between the frames and the list of the inputs connected to the output of line MM_OUT_LINE ;
// drawn again only when the input, the output or the connections have changed (or after a full display: mmLinksValid false)
static void mmLinksDsp()
{
    const int16_t in=mmLineId(MM_IN_LINE);
    const int16_t out=mmLineId(MM_OUT_LINE);
    if(mmLinksValid && in==mmLinksIn && out==mmLinksOut && mmConnSerial==mmLinksSerial){return;}
    mmLinksValid=true;mmLinksIn=in;mmLinksOut=out;mmLinksSerial=mmConnSerial;

#ifndef ST7789
    // 3 triangles between the frames, one above every field of line MM_OUT_LINE, each one shown when its field is the same as that
    // of the output feeding the input of line MM_IN_LINE (independent conditions) ; yellow, light blue when the 3 are shown
    bool same[3]={false,false,false};                   // type, object, output
    uint16_t st,so,sio;
    if(in!=NO_LINK && ctl_input_srce[in]>0 && mmFindOutput(ctl_input_srce[in],&st,&so,&sio)){
        same[0]=(mappingObj[MM_OUT_LINE]==st);
        same[1]=(mappingObj[MM_OUT_LINE]<OBJECT_TYPES_NB && mappingObjNum[MM_OUT_LINE]==so);    // an empty line has no triangle
        same[2]=(mappingObj[MM_OUT_LINE]<OBJECT_TYPES_NB && mappingIoNum[MM_OUT_LINE]==sio);
    }
    const uint16_t tcol=(same[0] && same[1] && same[2])?MM_COL_LINKED:COL_YELLOW;
    const uint8_t first[3]={0,MM_TYPE_CHARS+1,MM_TYPE_CHARS+1+MM_NUM_CHARS+1};                  // first character of every field
    const uint8_t width[3]={MM_TYPE_CHARS,MM_NUM_CHARS,MM_IO_CHARS};
    const uint16_t x0=(TFT_W-MM_TEXT_CHARS*LNK_FONT32_W)/2;
    const uint16_t ty=MM_FRAME_Y(MM_IN_LINE)+MM_FRAME_H+1;
    lnk_color(tcol,COL_BLACK);
    for(uint8_t f=0;f<3;f++){
        const uint16_t tx=x0+first[f]*LNK_FONT32_W+width[f]*LNK_FONT32_W/2-MM_UP_PICTO_W/2;   // centred above the field
        if(same[f]){lnk_icon_at(MM_UP_PICTO,tx,ty);}
        else{lnk_clear(tx,ty,MM_UP_PICTO_W,MM_UP_PICTO_H,COL_BLACK);}
    }
#endif

    // list: every input connected to the output ; the input of line MM_IN_LINE first (in yellow, never hidden by "..."),
    // then the others in the order of the types (objects.def)
    tft_fill_rect_blank(MM_LIST_Y,0,TFT_H-MM_LIST_Y,TFT_W);
    if(out==NO_LINK){return;}
    uint16_t total=0;                                   // inputs connected to the output
    for(int16_t id=1;id<TOTAL_INPUTS_ID_REAL;id++){if(ctl_input_srce[id]==out){total++;}}
    const uint8_t shown=(total>MM_LIST_LINES)?MM_LIST_LINES-1:total;      // too many: the last line is "..."
    uint8_t n=0;                                        // lines written
    char b[MM_TEXT_CHARS+1];
    const bool self=(in!=NO_LINK && ctl_input_srce[in]==out);
    if(self && shown>0){
        mmFieldsStr(MM_IN_LINE,mappingObj[MM_IN_LINE],mappingObjNum[MM_IN_LINE],mappingIoNum[MM_IN_LINE],b);
        display(0,MM_LIST_Y,b,MM_COL_SELF,COL_BLACK,LNK_FONT_SMALL);
        n++;
    }
    for(uint8_t t=0;t<OBJECT_TYPES_NB && n<shown;t++){
        for(uint8_t o=0;o<mmObjNb[t] && n<shown;o++){
            for(uint8_t io=0;io<mmIoNb[MM_IN_LINE][t] && n<shown;io++){
                const int16_t id=mmInputId(t,o,io);
                if(ctl_input_srce[id]!=out || id==in){continue;}            // the input of line MM_IN_LINE is already first
                mmFieldsStr(MM_IN_LINE,t,o,io,b);
                display(0,MM_LIST_Y+n*MM_LIST_LINE_H,b,MM_COL_OTHER,COL_BLACK,LNK_FONT_SMALL);
                fillVoices();
                n++;
            }
        }
    }
    if(total>shown){display(0,MM_LIST_Y+n*MM_LIST_LINE_H,"...",MM_COL_OTHER,COL_BLACK,LNK_FONT_SMALL);}
}

// switch of the type coder, the 6 fields filled: if the input is connected to the output described, disconnects it ;
// otherwise disconnects it from its current output, if any, then connects it to the output described
static void mmConnect()
{
    const int16_t in=mmLineId(MM_IN_LINE);
    const int16_t out=mmLineId(MM_OUT_LINE);
    if(in==NO_LINK || out==NO_LINK){return;}            // a field is empty
    const int16_t srce=ctl_input_srce[in];
    if(srce==out){
        disconnect_input(in,out);
        ctl_input_srce[in]=0;                           // no output, as at start-up (the old mapping menu reads ctl_output_name[ctl_input_srce[]]: NO_LINK would be read out of the table)
    }
    else{
        if(srce>0){disconnect_input(in,srce);}
        connect_input(in,out);
    }
    mmConnSerial++;
}

// i2s

extern int32_t* i2s_buffer[];
extern volatile int32_t* i2s_buf_scope;                      // last loaded buffer for scope
extern bool i2s_running;

// menu

#define SWIGNORE 500                        // ms: delay between two switches taken into account
uint32_t swIgnore=millisCounter;
uint32_t tbIgnore=millisCounter+1;  // décale swIgnore/tbIgnore

#define LINE_LEN (TFT_W/12+1)
char buf[LINE_LEN];
#define MENU_LINE_H   (12*2+1)            // height of a menu line (pixels)
#define ADSR_PER_PAGE 4                   // ADSR menu: 2 lines of the normal font per ADSR, so 4 ADSR per page
#define ADSR_LINE2_DY (LNK_FONT16_H+2)    // ADSR menu: second line of an ADSR, below the first one
char buf2[LINE_LEN];
char buf11x12[TFT_W/11+2];

uint16_t begline=34;    // first line after title
uint16_t begline_menu0=3;//17;
uint16_t first_row=0;

const char menu0_names[][MENU_NAME_LEN]={
    #define Z(name,text) text,
    #include "menu.def"
    #undef Z
};

/* ----------------------------------------- */
enum OscCoders {        // coders pour menu voices et lfos
     OSCMENU,
     OSCCODERFREQ,
     OSCCODERCRA,
     OSCCODERFREQATT,
     OSCCODERCRAATT,
     OSCCODERUNUSED,    // pour décaler OSCGENAMP aussi utilisé avec Wavesamps et WavesAtt
};

enum EffectsCoders {
     EFFMENU,
     EFFECHO,
     EFFECHOATT,
     EFFREVB,
     EFFREVBATT,
     EFFGENAMP,
     EFFGENAMPATT
};

enum FiltersCoders {
    FILTMENU,
    FILTCODERFREQ,
    FILTCODERFREQATT,
    FILTCODERLEVELATT,
    FILTCODERRES,
    FILTCODERRESATT
};

enum AdsrCoders {        // coders pour menu adsr
     ADSRMENU,
     ADSRATT,             // coders 1 to 4: durations (their switches: modes R, M, G, L)
     ADSRDEC,
     ADSRSUS,
     ADSRREL,
     ADSRATTATT,          // coders 5 to 8: attenuators of the duration inputs
     ADSRDECATT,
     ADSRSUSATT,
     ADSRRELATT,
     ADSRSHD,             // coders 9 to 12: shape and creux of the decay and the release
     ADSRCRD,
     ADSRSHR,
     ADSRCRR,
     ADSRSHA=15,          // coders 15 and 16: shape and creux of the attack (13 and 14: general level, GLCODERATT and GLCODER)
     ADSRCRA,
     ADSRLEV              // coder 17: sustain level
};
static_assert(ADSRCRR<GLCODERATT && ADSRSHA>GLCODER && ADSRLEV<CODER_NB, "ADSR menu: coders 13 and 14 are the general level");

enum EchoCoders {        // coders pour menu echo
     ECHOMENU,
     ECHODUR,
     ECHODURATT,
     ECHOINJ,
     ECHOINJATT,
     ECHORET,
     ECHORETATT
};

enum RevbCoders {        // coders pour menu reverb
     REVBMENU,
     REVBDUR,
     REVBDURATT,
     REVBSHI,
     REVBSHIATT,
     REVBRET,
     REVBRETATT
};

enum SeqCoders {        // coders pour menu sequencers (line = sequencer)
     SEQMENU=0,
     SEQGLEV=1,
     SEQGLEVATT=2,
     SEQMODE=15,
     SEQSTEPSNB=16
};

enum ChanCoders {       // coders pour menu canal d'un sequencer (line = channel)
     CHANMENU=0,
     CHANSTEP0=1,           // CHANSTEP0..CHANSTEP0+SEQ_SEG_STEPS-1: levels of the steps of the current segment ; their switches: gates
     CHANSEG=15             // current segment of the channel ; its switch (SUB_MENU_SWITCH, which opens no sub-menu here): channel on / off
};
static_assert(CHANSTEP0+SEQ_SEG_STEPS-1 < GLCODERATT, "the step coders of the channel menu must not reach the general level coders");
static_assert(2*LFM_INPUTS_NB < GLCODERATT, "the coders of the lf mux menu must not reach the general level coders");

// ****** inits ******

// the coders of voice v copied in the tables tempVceXxx that the var tables of the voices menus point at ; done for every voice at init,
// and for the voice of the line at every change of line (menuLineChange): a voice set after menus_init (testSetup) is shown with its own values
static void vceTempLoad(uint8_t v)
{
    for(uint8_t a=0;a<VCES_OUTPUTS_NB;a++){
        tempVcesCoderAmp[a][v]=voices[v].coderWaveAmpl[a];
        tempVcesCoderAtt[a][v]=voices[v].coderWaveAmplAtt[a];
    }
    tempVceCoderFreq[v]=voices[v].coderFreq;
    tempVceCoderCycleR[v]=voices[v].coderCycleR;
    tempVceCoderCycleRAtt[v]=voices[v].coderCycleRAtt;
    tempVceCoderFreqAtt[v]=voices[v].coderFreqAtt;
    tempVceCoderGenAmp[v]=voices[v].coderGenAmpl;
    tempVceCoderGenAmpAtt[v]=voices[v].coderGenAmplAtt;
    tempVceCoderEcho[v]=voices[v].coderEcho;
    tempVceCoderEchoAtt[v]=voices[v].coderEchoAtt;
    tempVceCoderRevb[v]=voices[v].coderReverb;
    tempVceCoderRevbAtt[v]=voices[v].coderReverbAtt;
    tempVceCoderFiFreq[v]=voices[v].coderFilterFreq;
    tempVceCoderFiFreqAtt[v]=voices[v].coderFilterFreqAtt;
    tempVceCoderFiLevAtt[v]=voices[v].coderFilterLevAtt;
    tempVceCoderFiRes[v]=voices[v].coderFilterRes;
    tempVceCoderFiResAtt[v]=voices[v].coderFilterResAtt;
}

// the coders of lf mux l copied in tempLfmCoders, that lfmVar points at (2*in: level of input in ; 2*in+1: its attenuator) ; done for every
// lf mux at init, and for the lf mux of the line at every change of line (menuLineChange): a lf mux set after menus_init is shown with its own values
static void lfmTempLoad(uint8_t l)
{
    for(uint8_t in=0;in<LFM_INPUTS_NB;in++){
        tempLfmCoders[in*2][l]=lfmCoder[in][l];
        tempLfmCoders[in*2+1][l]=lfmCoderAtt[in][l];
    }
}

// xxxVar est la liste des pointeurs sur les variables d'une ligne de menu (pointeurs du tableau des valeurs de codeur pour une donnée) 
// *xxxVar[1] 1ère variable ; *xxxVar[2] seconde etc
// à l'init xxxVar doit être chargée avec l'adresse des tables qui contiennent les variables de chaque ligne
// les tables de certaines variables sont organisées différemment 
// il faut alors utiliser un tableau local préchargé dans l'init 
//      tempxxxCoderyyy par ex pour la structure Voice dont les données ne sont pas en tableau consécutif
//      les variables de voices sont dans voices[v].variable([type]) : on n'a pas de liste de variable homogène sur quoi pointer
//      tempVceCoder{var}[voice]([type]) est le tableau sur lequel xxxVar peut pointer :
//      tempVceCoder{var}[voice] qui est la table des variables du genre var pour chaque voice
// la valorisation des variables de la table "originelle" se fait dans menuLineDsp pour tous les coders
// 
// la table mémoire des coders correspond à une ligne de variable ; il y en a une par genre : menu{nom}Coders[coder]
// elle est chargée par coders_for_menu à l'entrée du menu et à chaque changement de ligne (menuCodersReload)
//
void menus_init(){ 
    printf("====== menu_init ======");
    
    seqMenuInit();

    for(uint8_t v=0;v<MAX_VOICES;v++){vceTempLoad(v);}
    // *** switchs ***
    for(uint8_t c=0;c<CODER_NB;c++){
        codersSw[c]=!ON_SWITCH;
        codersTB[c]=false;
    }
    // ***   var   ***
    for(uint8_t c=0;c<CODER_NB;c++){
        lfosVar[c]=nullptr;
        vcesVarF[c]=nullptr;
        vcesVarM[c]=nullptr;
        vcesVarFi[c]=nullptr;
        adsrVar[c]=nullptr;
        lfmVar[c]=nullptr;
        echoVar[c]=nullptr;
        revbVar[c]=nullptr;
        seqVar[c]=nullptr;
    }
    
    // pour chaque menu : setup des xxxVar
    // (les coders ne sont pas préchargés ici : coders_for_menu les charge avec les valeurs de la ligne à l'entrée de chaque menu, menuCodersReload)

    // ***   lfos  ***
    lfosVar[OSCCODERFREQ-1]=lfosCodersFreq;     // lfosVar[0]
    lfosVar[OSCCODERCRA-1]=lfosCoderCycleR;     // lfosVar[1]
    lfosVar[OSCCODERFREQATT-1]=lfosCodersFreqAtt;     // lfosVar[2] (atténuateur de la valeur de l'input)  
    lfosVar[OSCCODERCRAATT-1]=lfosCoderCycleRAtt;     // lfosVar[3] (atténuateur de la valeur de l'input)    
    // ***  voices Fr ***
    vcesVarF[OSCCODERFREQ-1]=tempVceCoderFreq;   // vcesVarF[0]
    vcesVarF[OSCCODERCRA-1]=tempVceCoderCycleR;  // vcesVarF[1]
    vcesVarF[OSCCODERCRAATT-1]=tempVceCoderCycleRAtt;
    vcesVarF[OSCCODERFREQATT-1]=tempVceCoderFreqAtt;
        // ***  voices Amp ***  (coders by pair: level, then attenuator of every wave)
    for(uint8_t w=0;w<VCES_OUTPUTS_NB;w++){
        vcesVarM[2*w]=tempVcesCoderAmp[w];                          // coder 2*w+1: level of wave w
        vcesVarM[2*w+1]=tempVcesCoderAtt[w];                        // coder 2*w+2: attenuator of its input
    }
        // *** voices effects ***
    vcesVarE[EFFECHO-1]=tempVceCoderEcho;  
    vcesVarE[EFFECHOATT-1]=tempVceCoderEchoAtt;
    vcesVarE[EFFREVB-1]=tempVceCoderRevb;  
    vcesVarE[EFFREVBATT-1]=tempVceCoderRevbAtt;    
    vcesVarE[EFFGENAMP-1]=tempVceCoderGenAmp;
    vcesVarE[EFFGENAMPATT-1]=tempVceCoderGenAmpAtt;
        // *** voices Filters ***
    vcesVarFi[FILTCODERFREQ-1]=tempVceCoderFiFreq;
    vcesVarFi[FILTCODERFREQATT-1]=tempVceCoderFiFreqAtt;
    vcesVarFi[FILTCODERLEVELATT-1]=tempVceCoderFiLevAtt;
    vcesVarFi[FILTCODERRES-1]=tempVceCoderFiRes;
    vcesVarFi[FILTCODERRESATT-1]=tempVceCoderFiResAtt;            
        // ***  Adsr  ****
    adsrVar[ADSRATT-1]=adsrCoderAtt;            // adsrVar[0]
    adsrVar[ADSRDEC-1]=adsrCoderDec;            // adsrVar[1]
    adsrVar[ADSRSUS-1]=adsrCoderSus;            // adsrVar[2]
    adsrVar[ADSRREL-1]=adsrCoderRel;            // adsrVar[3]
    adsrVar[ADSRATTATT-1]=adsrCoderAttAtt;
    adsrVar[ADSRDECATT-1]=adsrCoderDecAtt;
    adsrVar[ADSRSUSATT-1]=adsrCoderSusAtt;
    adsrVar[ADSRRELATT-1]=adsrCoderRelAtt;
    adsrVar[ADSRLEV-1]=adsrCoderLev;
    adsrVar[ADSRSHA-1]=adsrCoderShape[ADSR_SS_ATT];
    adsrVar[ADSRCRA-1]=adsrCoderCreux[ADSR_SS_ATT];
    adsrVar[ADSRSHD-1]=adsrCoderShape[ADSR_SS_DEC];
    adsrVar[ADSRCRD-1]=adsrCoderCreux[ADSR_SS_DEC];
    adsrVar[ADSRSHR-1]=adsrCoderShape[ADSR_SS_REL];
    adsrVar[ADSRCRR-1]=adsrCoderCreux[ADSR_SS_REL];
            // ***  Echo  ****
    echoVar[ECHODUR-1]=echoCoderDur;
    echoVar[ECHODURATT-1]=echoCoderDurAtt;
    echoVar[ECHOINJ-1]=echoCoderInj;
    echoVar[ECHOINJATT-1]=echoCoderInjAtt;
    echoVar[ECHORET-1]=echoCoderRet;
    echoVar[ECHORETATT-1]=echoCoderRetAtt;
            // ***  Reverb  ****
    revbVar[REVBDUR-1]=revbCoderDur;
    revbVar[REVBDURATT-1]=revbCoderDurAtt;
    revbVar[REVBSHI-1]=revbCoderShi;
    revbVar[REVBSHIATT-1]=revbCoderShiAtt;
    revbVar[REVBRET-1]=revbCoderRet;
    revbVar[REVBRETATT-1]=revbCoderRetAtt;
    // ***  Lfm  ****     
    for(uint8_t l=0;l<MAX_LFM;l++){lfmTempLoad(l);}
    for(uint8_t in=0;in<LFM_INPUTS_NB;in++){
        lfmVar[in*2]=tempLfmCoders[in*2];            // inputs data ptr
        lfmVar[in*2+1]=tempLfmCoders[in*2+1];        // inputs data ptr        
    }                         
    
    // ***  Sequencer  ****  (line = sequencer)
    seqVar[SEQGLEV-1]=seqCoderGLev;                     // seqVar[0]
    seqVar[SEQGLEVATT-1]=seqCoderGLevAtt;               // seqVar[1]
    seqVar[SEQMODE-1]=seqCoderMode;
    seqVar[SEQSTEPSNB-1]=seqCoderStepsNb;

    //disp_lfm(255,(char*)"menu_Init");

    // *** tbut ***
    for(uint8_t b=0;b<MAX_TBUT;b++){
        oldTbut[b]=tbut[b];
    }

    // *** leds ***
    for(uint8_t l=0;l<TB_WS_2SHOW;l++){
        tbLeds[l]=((oldTbut[l]?TB_LED_STRONG:TB_LED_WEAK)<<5)|WS_COL_GREEN;
        tbLedsMask[l]=true;
    }

    setWsLeds(tbLeds,TB_FIRST_LED,TB_WS_2SHOW,tbLedsMask);
    muteLedUpdate();                                    // red until i2s_start(true) (main), then green
        
    mappingCoders[0]=0; // ligne 0

    mappingMenuInit();
    printf(" end\n"); 
}

// ****** touch button LEDs ******
// LED of the mute touch button: strong red while the sound is off, strong green while it runs (it follows i2s_running, whatever the state of the touch button)
void muteLedUpdate()
{
    tbLeds[MUTE_TBUT]=(TB_LED_STRONG<<5)|(i2s_running?WS_COL_GREEN:WS_COL_RED);
    setWsLeds(tbLeds+MUTE_TBUT,TB_FIRST_LED+MUTE_TBUT,1,tbLedsMask);
}

// ****** display title ******
// general level of the synth for the title line: coder and dB (" (128)-6dB")
static void synthLevelStr(char* s,uint8_t len)
{
    const int32_t lev=(genSynthLevel>0)?genSynthLevel:1;          // level 0: the dB of the smallest level (-157dB) instead of -inf
    snprintf(s,len," (%u)%ddB",genSynthLevelCoder,(int)lroundf(20.0f*log10f((float)lev/(float)LEVEL_UNITY_Q16)));
}

void title_dsp(const char* title,uint8_t item,uint8_t type,float v0, int32_t v1, int32_t v2){

    char onoff[2]={'O','I'};
    bool tb7=tbut[7];

    memset(buf,0x20,LINE_LEN);buf[LINE_LEN-1]=0x00;
    memset(buf2,0x20,LINE_LEN);buf2[LINE_LEN-1]=0x00;
    switch(type){
        case VOICES_FR:snprintf(buf,LINE_LEN,"%s:%u %+i %c%c",title,item,voices[item].coderCycleR-MAXCODER_RC/2,onoff[i2s_running],onoff[tb7]);break;
        case VOICES_AM:snprintf(buf,LINE_LEN,"%s:%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case MAPPING_2:snprintf(buf,LINE_LEN,"%s %c%c",title,onoff[i2s_running],onoff[tb7]);break;
        case VOICES_FI:snprintf(buf,LINE_LEN,"%s %u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case LFOS_____:snprintf(buf,LINE_LEN,"%s:%u %u %+i %c%c",title,item,lfosCodersFreq[item],lfosCoderCycleR[item]-MAXCODER_RC/2,onoff[i2s_running],onoff[tb7]);
                       snprintf(buf2,LINE_LEN,"crAt:%i frAt:%i",lfosCoderCycleRAtt[item],lfosCodersFreqAtt[item]);break;        
        case ADSRL____:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);
                       {
                       static const char modeChar[ADSR_MODES_NB]={'R','M','G','L'};      // modes of the current ADSR after its level ; '-' when off
                       char m[ADSR_MODES_NB+1];
                       for(uint8_t k=0;k<ADSR_MODES_NB;k++){m[k]=((adsrMode[item]>>k)&1)?modeChar[k]:'-';}
                       m[ADSR_MODES_NB]=0;
                       snprintf(buf2,LINE_LEN,"%3u %3u %3u %3u %2u %s",adsrCoderAtt[item],adsrCoderDec[item],adsrCoderSus[item],adsrCoderRel[item],adsrCoderLev[item],m);
                       }
                       break;
        case ECHOs____:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case REVERb___:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case SEQ______:snprintf(buf,LINE_LEN,"%s:%u %u %u %c%c",title,item,seqCoderGLev[item],seqCoderGLevAtt[item],onoff[i2s_running],onoff[tb7]);break;
        case SEQCHAN__:snprintf(buf,LINE_LEN,"%s:%u S%u %c%c",title,item,curSeq,onoff[i2s_running],onoff[tb7]);break;      // channel, sequencer
        default:snprintf(buf,LINE_LEN,"%s %u %c%c",title,type,onoff[i2s_running],onoff[tb7]);break;
    }        
    char lev[16];                                       // general level of the synth, after the 2 booleans
    synthLevelStr(lev,sizeof(lev));
    size_t n=strlen(buf);
    snprintf(buf+n,LINE_LEN-n,"%s",lev);
    n=strlen(buf);
    memset(buf+n,' ',LINE_LEN-1-n);                     // padded with spaces: a shorter title erases the end of the previous one (still left of debug_ticker)
    buf[LINE_LEN-1]=0x00;
    n=strlen(buf2);
    memset(buf2+n,' ',LINE_LEN-1-n);                    // padded with spaces too: shorter values erase the end of the previous second line
    buf2[LINE_LEN-1]=0x00;
    display(0,0,buf,0x001f,0x0000,1);
    if(type!=MENU0____){display(0,14,buf2,0x001f,0x0000,1);}
}

void title_dsp(const char* title,uint8_t item,uint8_t type){
    title_dsp(title,item,type,0,0,0);
}

// ****** switchs obsolete
// return -1 if nothing, 0-n coder number, -99 return button 
// other values deprecated
/*#define SCOPE_MODE -2
extern bool gpio_irq_set;
int8_t tst_switchs(uint8_t coder,uint8_t maxi){
    if((millisCounter-swIgnore)>=SWIGNORE){ 
        volatile int vs=codersSw[coder];          
        if(gpio_irq_set){
            swIgnore=millisCounter;
            gpio_irq_set=false;
            return -99;}      // button return
        if((volatile int)vs==0){        // coder[coder] on
            swIgnore=millisCounter;
            codersSw[coder]=1;
            if(coder<maxi){                      
                return coder;}          // coder number
            return -(coder-maxi+2);     // if maxi == 2 values are -2,-3,-4,-5
        }                               // if maxi == 4 values are -2,-3
    }
    return -1;                          // nothing
} */

// ****** switchs
#define SCOPE_MODE -2       
extern volatile bool gpio_irq_set;

int8_t __not_in_flash_func(tst_switchs_)(uint8_t max_sw){      // returns -1: nothing ; 0..n: number of the coder ; EMERGENCY_BUTTON (-100): emergency button

    if((millisCounter-swIgnore)>=SWIGNORE){ 
        for(uint8_t c=0;c<max_sw;c++){
            if(__builtin_expect(codersSw[c]==ON_SWITCH,false)){    // switch of coder c pressed
                swIgnore=millisCounter;
                codersSw[c]=!ON_SWITCH;                     
                return c;               // coder number
            }      
        }
    }
    
    if((millisCounter-tbIgnore)>=SWIGNORE){
        if(gpio_irq_set){
            gpio_irq_set=false;
            return EMERGENCY_BUTTON;
        }
    }                
    return -1;                          // nothing
}

// ****** coders for mapping ******

#define NB_DSP_LINES 13
#define FIRSTLINEH 20

void mappingLineDsp(uint16_t inp,uint16_t line,bool rev){
    
    memset(buf11x12,0x00,LINE_LEN);
    convIntToString(buf11x12,(int32_t)inp,3);                           //  3 input#
    buf11x12[3]=' ';                                                    // +1
    uint8_t ln=IN_OUT_NAME_LEN-2;
    memcpy(buf11x12+4,&ctl_input_name[inp][0],ln);                      // +8 input name
    //printf("%s i:%d %s\n",buf,inp,ctl_input_name[inp]);

    buf11x12[3+1+ln]=' ';                                                 // +1
    memcpy(buf11x12+3+1+ln+1,&ctl_output_name[ctl_input_srce[inp]],IN_OUT_NAME_LEN);    // +10: the whole output name (23 characters per line, 29 fit in 320 pixels)
    uint16_t fgc=0x07EF;
    uint16_t bgc=0x0000;
    uint16_t buc=fgc;
    if(rev){fgc=bgc;bgc=buc;}

    display11(0,line*((11+2))+FIRSTLINEH,buf11x12,fgc,bgc,1);
}

void fullMappingDsp(uint16_t firstInput,uint16_t currDspInput){
    tft_fill_rect_blank(FIRSTLINEH,0,TFT_H,TFT_W);
    for(uint8_t l=0;l<NB_DSP_LINES;l++){
        while(ctl_input_name[firstInput+l][0]==0 && (firstInput+l)<TOTAL_INPUTS_ID_REAL){firstInput++;}
        fillVoices();
        mappingLineDsp(firstInput+l,l,currDspInput==l);
    }
}

uint8_t coders_for_mapping(){

    uint8_t cnt=0;
    
    bool mode_scope=false;
    
    uint16_t currInput=1;    // input for current cursor 
    uint16_t currDsp=0;      // line for current cursor

    mappingCoders[3]=ctl_input_shft[currInput];mappingCoders[4]=ctl_input_trig[currInput];mappingCoders[5]=ctl_input_tlev[currInput];

    coderSetup(mappingCoders,codersSw,codersTB,maxMappingCoders,3);
    
    //uint16_t ci=46;printf("menu_mapping id:%u %s %u \n",ci,ctl_input_name[ci],ctl_input_trig[ci]);

    fullMappingDsp(currInput,currDsp);

        while(1){

            ledblinkn(2);
            //if(!mode_scope){test_st7789_2();}       // animation balayage de lignes
            //debug_ticker();

            seqPoll();                                                  // LEDs of the steps of the sequencers

            for(uint8_t coder=0;coder<MAPPING_CODER_NB;coder++){        // coder 0 line ; coder 1 output ; coder 2 Shifted or not

                fillVoices();

                int s=tst_switchs_(MAPPING_CODER_NB);            
                if(s>=0 || s== EMERGENCY_BUTTON){
                    // erase line 0 (tft_draw_text_11x12_dma_mult(0,line*((11+2))+FIRSTLINEH,buf11x12,fgc,bgc,1);)
                    tft_fill_rect_blank(FIRSTLINEH,0,11+3,TFT_W);
                    return s;}

                uint8_t cod=coder;if(coder>1){cod++;}
                uint32_t cc=mappingCoders[cod];
                if(coder==0){                                           // coder 0 vertical movements(scroll)

                        if(currInput<TOTAL_INPUTS_ID_REAL-1 && cc>currInput){             // cursor moves down
                                              
                            if(currDsp<NB_DSP_LINES-1){                         // no scroll                                
                                mappingLineDsp(currInput,currDsp,false);        // restore prev
                                currDsp++;currInput++;
                                while(ctl_input_name[currInput][0]==0 && currInput<TOTAL_INPUTS_ID_REAL){currInput++;}
                                mappingLineDsp(currInput,currDsp,true);    
                            }
                            else {                                              // scroll down
                                currInput++;                                    
                                while(ctl_input_name[currInput][0]==0 && currInput<TOTAL_INPUTS_ID_REAL){currInput++;} // get next Input to display
                                uint16_t schdInput=currInput;
                                for(uint8_t l=0;l<NB_DSP_LINES-1;l++){          // search first displayable input
                                    // INPUT 1 MUST BE DISPLAYABLE
                                    schdInput--;
                                    while(ctl_input_name[schdInput][0]==0 && schdInput>1){schdInput--;}
                                }                                         
                                fullMappingDsp(schdInput,currDsp);
                            }
                            mappingCoders[1]=ctl_input_srce[currInput];
                            mappingCoders[3]=ctl_input_shft[currInput];
                            mappingCoders[4]=ctl_input_trig[currInput];
                            mappingCoders[5]=ctl_input_tlev[currInput];
                        }
                        else if(currInput>1 && cc<currInput){                   // cursor moves up
                                               
                            if(currDsp>0){                                      // no scroll
                                mappingLineDsp(currInput,currDsp,false);        // restore prev
                                currDsp--;currInput--;
                                while(ctl_input_name[currInput][0]==0 && currInput>1){currInput--;}
                                mappingLineDsp(currInput,currDsp,true);    
                            }
                            else {                                              // scroll up
                                currInput--;
                                while(ctl_input_name[currInput][0]==0 && currInput>1){currInput--;}
                                fullMappingDsp(currInput,currDsp);                                
                            }
                            mappingCoders[1]=ctl_input_srce[currInput];
                            mappingCoders[3]=ctl_input_shft[currInput];
                            mappingCoders[4]=ctl_input_trig[currInput];
                            mappingCoders[5]=ctl_input_tlev[currInput];
                        }
                        mappingCoders[0]=currInput;
                }
                if(coder==1 && cc!=ctl_input_srce[currInput]){                   // coder 1 output choice 
                    
                    if(ctl_output_name[cc][0]=='-'){                             // search valid output
                        
                        if(cc>ctl_input_srce[currInput]){
                            while(ctl_output_name[cc][0]=='-' && cc<MAX_OUTPUTS_REAL-1){cc++;}
                            if(ctl_output_name[cc][0]=='-'){cc=ctl_input_srce[currInput];continue;}   
                        }
                        else {
                            while(ctl_output_name[cc][0]=='-' && cc>0){cc--;}
                        }  
                    }
                    if(cc<(MAX_OUTPUTS_REAL-1) && (cc>=0)){                           // cc output sélectionnée

                        disconnect_input(currInput,ctl_input_srce[currInput]);   // previous srce output
                        mappingCoders[coder]=cc;                                 // valid output store
                        ctl_input_srce[currInput]=cc;                            // update srce output
                        connect_input(currInput,ctl_input_srce[currInput]);      // connect new srce

                        mappingLineDsp(currInput,currDsp,true);
                        printf("(%c)out#(cc):%d out_chain:%d input#:%d src:%d \n",ctl_output_name[cc][0],cc,ctl_output_id_chain[ctl_input_srce[currInput]],currInput,ctl_input_srce[currInput]);
                    }
                }
                if(coder==2 && cc!=ctl_input_shft[currInput]){                   // coder 3 output shift
                    ctl_input_shft[currInput]=cc;
                    mappingLineDsp(currInput,currDsp,true);
                }    
                if(coder==3 && cc!=ctl_input_trig[currInput]){                   // coder 4 output trig
                    ctl_input_trig[currInput]=cc;
                    mappingLineDsp(currInput,currDsp,true);
                }                    
                if(coder==4 && cc!=ctl_input_tlev[currInput]){                   // coder 4 output trig level
                    ctl_input_tlev[currInput]=cc;
                    mappingLineDsp(currInput,currDsp,true);
                }                    
            }
        }          
}

// ****** coders for menu ******
#define NO_VAR_CHANGE   false       // pas de modif de variables
#define VAR_CHANGE      true

static bool menuReloadRequest=false;                    // set by menuLineDsp when a coder changes what the other coders point at (segment of the channel menu)
static char chanBuf[LNK_TEXT_MAX+1];                    // line of the channel menu: longer than buf (font 0, colour and pictogram codes)

void menuLineDsp(const char* menu,uint8_t line,uint8_t len,bool rev,uint8_t type,uint8_t coder,uint32_t cc,bool mode_scope,bool varChge)    // varChge false : display only
{
//printf("line:%u rev:%u type:%u ",line,rev);    
        uint16_t fgc=COL_GREEN;
        uint16_t bgc=0x0000;
        uint16_t buc=fgc;
        if(rev){fgc=bgc;bgc=buc;}
        memset(buf,0x20,LINE_LEN-1);
        buf[LINE_LEN-1]=0x00;
        buf[0]=line+48;
        buf[1]=' ';
        uint16_t cc16=(uint16_t)cc;
        char fl[]={'F','L'};
        float f;

        if(varChge){                                    // general level of the synth: the same 2 coders in every menu
            switch(coder){
                case GLCODER:   setSynthLevelCoders(cc16,genSynthLevelAttCoder);varChge=false;break;     // varChge=false: the switch(type) below does not take this coder for one of its own
                case GLCODERATT:setSynthLevelCoders(genSynthLevelCoder,cc16);varChge=false;break;
                default:break;
            }
        }

        switch(type){
            case MENU0____:snprintf(buf+2,LINE_LEN-2,"%s  ",menu+line*len);break;           // général
            case LFOS_____:
                switch(coder){
                    case OSCCODERFREQ:if(varChge){                                          // cc=coder freq
                        setLfosFrCoders(line,(uint16_t)cc,lfosCodersFreqAtt[line]);         // stores the coders, then computes the frequency
                        }break;
                    case OSCCODERFREQATT:if(varChge){                                       // cc = coder: attenuator of the frequency input 
                        setLfosFrCoders(line,lfosCodersFreq[line],(uint16_t)cc);
                        }break;                        
                    case OSCCODERCRA:if(varChge){                                           // cc=coder cra (base value)
                        setLfosCycleRCoders(line,cc,lfosCoderCycleRAtt[line]);              // stores the coders, then computes lfosCycleR
                        signal_overflow("lfo_cra:",line,(int16_t)lfosCycleR[line],MINCODER_RC,MAXCODER_RC);
                        }break;
                    case OSCCODERCRAATT:if(varChge){                                        // cc = coder: attenuator of the cra input
                        setLfosCycleRCoders(line,lfosCoderCycleR[line],cc);
                        printf("lfo#:%d cc(att):%d crinp:%i cr:%i f_id:%d \n",line,cc,ctl_input_val[lfo_ctl_input_id[line][LCR_]]>>10,(int16_t)lfosCycleR[line],lfo_ctl_input_id[line][LCR_]);
                        signal_overflow("lfo_cra:",line,(int16_t)lfosCycleR[line],MINCODER_RC,MAXCODER_RC);
                        }break;                        
                    default:break;
                }
                snprintf(buf+2,LINE_LEN-2,"%1.3f %1.3f %d %u ",lfosFrequency[line],1/lfosFrequency[line],lfosCoderCycleR[line]-MAXCODER_RC/2,lfosCodersFreq[line]);
                break; 
            case VOICES_FR:
                switch (coder){
                    case OSCCODERFREQ:if(varChge){
                        setVoiceFreqCoders(&voices[line], cc, voices[line].coderFreqAtt);}
                        break;
                    case OSCCODERCRA:if(varChge){
                        setVoiceCycleRCoders(&voices[line],cc,voices[line].coderCycleRAtt);
                        printf("v:%u coderCr:%i coderCrAtt:%i input:%i cycleR:%i \n",line,voices[line].coderCycleR,voices[line].coderCycleRAtt,ctl_input_val[voices[line].voice_ctl_input_id[VCR_]],voices[line].cycleR);}
                        break;                         
                    case OSCCODERFREQATT:if(varChge){
                        setVoiceFreqCoders(&voices[line], voices[line].coderFreq, cc);}
                        break;                                   
                    case OSCCODERCRAATT:if(varChge){
                        setVoiceCycleRCoders(&voices[line],voices[line].coderCycleR,cc);}
                        break;
                    //case OSCGENAMP:if(varChge){                                             // voice gain coder
                        //setVoiceAmplCoders(&voices[line],BASIC_WAVES_NB,cc,voiceAmplAtt(&voices[line],BASIC_WAVES_NB));}
                        //break;
                    default: break;
                }

                snprintf(buf+2,LINE_LEN-2,"%4.3f %i %u %i %u ", calcFreq(voices[line].coderFreq),voices[line].coderCycleR-MAXCODER_RC/2,
                    voices[line].coderFreqAtt,voices[line].coderCycleRAtt,voices[line].coderFreq);               // voices[line].frequency,
                break;

            case VOICES_EF:          
                if(varChge){
                    switch(coder){
                        case EFFECHO:setVoiceEchoCoders(&voices[line], cc16, voices[line].coderEchoAtt);break;
                        case EFFECHOATT:setVoiceEchoCoders(&voices[line], voices[line].coderEcho, cc16);break;
                        case EFFREVB:setVoiceRevbCoders(&voices[line], cc16, voices[line].coderReverbAtt);break;
                        case EFFREVBATT:setVoiceRevbCoders(&voices[line], voices[line].coderReverb, cc16);break;                        
                        case EFFGENAMP:setVoiceAmplCoders(&voices[line],BASIC_WAVES_NB,cc,voiceAmplAtt(&voices[line],BASIC_WAVES_NB));break;
                        case EFFGENAMPATT:setVoiceAmplCoders(&voices[line],BASIC_WAVES_NB,voiceAmplCoder(&voices[line],BASIC_WAVES_NB),cc);break;                                                 
                        default: break;                       
                   }
                }
                              
                snprintf(buf+2,LINE_LEN-2,"%u %u %u %u %u %u ",voices[line].coderEcho,voices[line].coderEchoAtt,voices[line].coderReverb,voices[line].coderReverbAtt,voices[line].coderGenAmpl,voices[line].coderGenAmplAtt);               
                break;                 

            case VOICES_AM:                                                     // coders by pair: 2*w+1 level of wave w, 2*w+2 attenuator of its input ; font 0
                if(varChge && coder>=1 && coder<=2*VCES_OUTPUTS_NB){
                    const uint8_t w=(coder-1)>>1;
                    if(((coder-1)&1)==0){                                       // level of the wave
                        setVoiceAmplCoders(&voices[line],w,cc,voiceAmplAtt(&voices[line],w));
                        dumpLine=line; dumpRequest=true;
                    }
                    else{                                                       // attenuator of its input
                        setVoiceAmplCoders(&voices[line],w,voiceAmplCoder(&voices[line],w),cc);
                    }
                }
                {
                    int n=snprintf(chanBuf,sizeof(chanBuf),"%u ",line);         // voice, then level/attenuator of every wave
                    for(uint8_t w=0;w<VCES_OUTPUTS_NB;w++){
                        n+=snprintf(chanBuf+n,sizeof(chanBuf)-n,"%2u/%-3u ",(unsigned)voices[line].coderWaveAmpl[w],(unsigned)voices[line].coderWaveAmplAtt[w]);
                    }
                    if(!mode_scope){display(0,line*(12*2+1)+first_row,chanBuf,fgc,bgc,LNK_FONT_SMALL);}
                }
                return;                                                         // displayed here, not with buf

            case VOICES_FI:
                switch (coder){
                    case FILTMENU:
                        break;
                    case FILTCODERFREQ:if(varChge){
                        setVoiceFilter(&voices[line],cc, voices[line].coderFilterFreqAtt, voices[line].coderFilterLevAtt,voices[line].coderFilterRes,voices[line].coderFilterResAtt);}
                        break;
                    case FILTCODERFREQATT:if(varChge){
                        setVoiceFilter(&voices[line],voices[line].coderFilterFreq,cc, voices[line].coderFilterLevAtt,voices[line].coderFilterRes,voices[line].coderFilterResAtt);}
                        break;
                    case FILTCODERLEVELATT:if(varChge){
                        setVoiceFilter(&voices[line],voices[line].coderFilterFreq,voices[line].coderFilterFreqAtt,cc,voices[line].coderFilterRes,voices[line].coderFilterResAtt);}
                        break;
                    case FILTCODERRES:if(varChge){
                        setVoiceFilter(&voices[line],voices[line].coderFilterFreq,voices[line].coderFilterFreqAtt,voices[line].coderFilterLevAtt,cc,voices[line].coderFilterResAtt);}
                        break;
                    case FILTCODERRESATT:if(varChge){
                        setVoiceFilter(&voices[line],voices[line].coderFilterFreq,voices[line].coderFilterFreqAtt,voices[line].coderFilterLevAtt,voices[line].coderFilterRes,cc);}
                        break;
                    default: break;
                }
                f=voices[line].filterFrequency;
                if(f>=1000){f/=1000;}
                snprintf(buf+2,LINE_LEN-2,"%.1f %i %i %i %i %i",f,voices[line].coderFilterFreq,voices[line].coderFilterFreqAtt,voices[line].coderFilterLevAtt,voices[line].coderFilterRes,voices[line].coderFilterResAtt);

                break;               

            case ADSRL____:
                if(varChge){
                    switch (coder){
                        case ADSRMENU: break;
                        case ADSRATT:setAdsrDurCoders(line,ADSR_ATT,cc,adsrCoderAttAtt[line]);break;
                        case ADSRDEC:setAdsrDurCoders(line,ADSR_DEC,cc,adsrCoderDecAtt[line]);break;
                        case ADSRSUS:setAdsrDurCoders(line,ADSR_SUS,cc,adsrCoderSusAtt[line]);break;
                        case ADSRREL:setAdsrDurCoders(line,ADSR_REL,cc,adsrCoderRelAtt[line]);break;
                        case ADSRATTATT:setAdsrDurCoders(line,ADSR_ATT,adsrCoderAtt[line],cc);break;
                        case ADSRDECATT:setAdsrDurCoders(line,ADSR_DEC,adsrCoderDec[line],cc);break;
                        case ADSRSUSATT:setAdsrDurCoders(line,ADSR_SUS,adsrCoderSus[line],cc);break;
                        case ADSRRELATT:setAdsrDurCoders(line,ADSR_REL,adsrCoderRel[line],cc);break;
                        case ADSRLEV:setAdsrLevCoders(line,cc,adsrCoderLevAtt[line]);break;
                        case ADSRSHA:setAdsrShapeCoders(line,ADSR_SS_ATT,cc,adsrCoderCreux[ADSR_SS_ATT][line]);break;
                        case ADSRCRA:setAdsrShapeCoders(line,ADSR_SS_ATT,adsrCoderShape[ADSR_SS_ATT][line],cc);break;
                        case ADSRSHD:setAdsrShapeCoders(line,ADSR_SS_DEC,cc,adsrCoderCreux[ADSR_SS_DEC][line]);break;
                        case ADSRCRD:setAdsrShapeCoders(line,ADSR_SS_DEC,adsrCoderShape[ADSR_SS_DEC][line],cc);break;
                        case ADSRSHR:setAdsrShapeCoders(line,ADSR_SS_REL,cc,adsrCoderCreux[ADSR_SS_REL][line]);break;
                        case ADSRCRR:setAdsrShapeCoders(line,ADSR_SS_REL,adsrCoderShape[ADSR_SS_REL][line],cc);break;
                        default: break;
                    }
                }
                {
                static const char modeChar[ADSR_MODES_NB]={'R','M','G','L'};          // auto-Retrig, Masking, Gate, attack from the Level reached ; '-' when off
                char m[ADSR_MODES_NB+1];
                for(uint8_t k=0;k<ADSR_MODES_NB;k++){m[k]=((adsrMode[line]>>k)&1)?modeChar[k]:'-';}
                m[ADSR_MODES_NB]=0;
                // 2 lines of the normal font per ADSR, ADSR_PER_PAGE ADSR per page: 1) every duration with its attenuator ;
                // 2) shape and creux (detents from the straight line) of A, D and R, the sustain level, then the modes
                const uint16_t y=(line%ADSR_PER_PAGE)*2*MENU_LINE_H+first_row;
                snprintf(chanBuf,sizeof(chanBuf),"%u A%3u/%-3u D%3u/%-3u S%3u/%-3u R%3u/%-3u",line,
                    adsrCoderAtt[line],adsrCoderAttAtt[line],adsrCoderDec[line],adsrCoderDecAtt[line],
                    adsrCoderSus[line],adsrCoderSusAtt[line],adsrCoderRel[line],adsrCoderRelAtt[line]);
                if(!mode_scope){display(0,y,chanBuf,fgc,bgc,1);}
                snprintf(chanBuf,sizeof(chanBuf),"  A%u%+3d D%u%+3d R%u%+3d L%2u %s",
                    adsrCoderShape[ADSR_SS_ATT][line],(int)adsrCoderCreux[ADSR_SS_ATT][line]-ADSR_CREUX_SIDE,
                    adsrCoderShape[ADSR_SS_DEC][line],(int)adsrCoderCreux[ADSR_SS_DEC][line]-ADSR_CREUX_SIDE,
                    adsrCoderShape[ADSR_SS_REL][line],(int)adsrCoderCreux[ADSR_SS_REL][line]-ADSR_CREUX_SIDE,adsrCoderLev[line],m);
                if(!mode_scope){display(0,y+ADSR_LINE2_DY,chanBuf,fgc,bgc,1);}
                }
                return;                                                         // displayed here, not with buf

            case LMUX_____:
                //printf("%c=%u:%u cc:%3u v:%3u la:%3u lc:%3u ",fl[varChge ? 1:0],line,coder-(varChge ? 1:0),cc16,lfmVar[coder-(varChge ? 1:0)][line],lfmCoderAtt[coder-(varChge ? 1:0)][line],lfmCoder[coder-(varChge ? 1:0)][line]); // varChge true uniquement avec coder>0
                if(varChge && coder>=1 && coder<=2*LFM_INPUTS_NB){
                // coder 0 : line ; coders 2*in+1 and 2*in+2: level and attenuator of input in (0: general gain ; 1 to LFM_INPUTS_NB-1: signals)
                    const uint8_t in=(coder-1)>>1;
                    if(((coder-1)&1)==0){setLfmCoders(line,in,cc16,lfmCoderAtt[in][line]);}       // level
                    else{setLfmCoders(line,in,lfmCoder[in][line],cc16);}                          // attenuator
                }
//disp_lfm(line);
//printf("c0:%u a0:%u c1:%u a1:%u c2:%u a2:%u out:%i\n",lfmCoder[0][line],lfmCoderAtt[0][line],lfmCoder[1][line],lfmCoderAtt[1][line],lfmCoder[2][line],lfmCoderAtt[2][line],lfmOutputValues[line]);
//printf(" lc:%6u iv:%i out:%i\n",lfmCoder[coder-(varChge ? 1:0)][line],intermediateOutputValues[line],lfmOutputValues[line]);                
                {                                                               // every input, level and attenuator: longer than buf (LFM_INPUTS_NB = 4: 34 characters of font 1)
                    int n=snprintf(chanBuf,sizeof(chanBuf),"%u ",line);
                    for(uint8_t in=0;in<LFM_INPUTS_NB;in++){
                        n+=snprintf(chanBuf+n,sizeof(chanBuf)-n,"%3u %3u ",(unsigned)lfmCoder[in][line],(unsigned)lfmCoderAtt[in][line]);
                    }
                    if(!mode_scope){display(0,line*(12*2+1)+first_row,chanBuf,fgc,bgc,1);}
                }
                return;                                                         // displayed here, not with buf

            case ECHOs____: 
                if(varChge){                   
                    switch(coder){
                        case 1:setEchoCoder(line,cc16              ,echoCoderDurAtt[line],echoCoderInj[line],echoCoderInjAtt[line],echoCoderRet[line],echoCoderRetAtt[line]);break;
                        case 2:setEchoCoder(line,echoCoderDur[line],cc16                 ,echoCoderInj[line],echoCoderInjAtt[line],echoCoderRet[line],echoCoderRetAtt[line]);break;
                        case 3:setEchoCoder(line,echoCoderDur[line],echoCoderDurAtt[line],cc16              ,echoCoderInjAtt[line],echoCoderRet[line],echoCoderRetAtt[line]);break;
                        case 4:setEchoCoder(line,echoCoderDur[line],echoCoderDurAtt[line],echoCoderInj[line],cc16                 ,echoCoderRet[line],echoCoderRetAtt[line]);break;
                        case 5:setEchoCoder(line,echoCoderDur[line],echoCoderDurAtt[line],echoCoderInj[line],echoCoderInjAtt[line],cc16              ,echoCoderRetAtt[line]);break;
                        case 6:setEchoCoder(line,echoCoderDur[line],echoCoderDurAtt[line],echoCoderInj[line],echoCoderInjAtt[line],echoCoderRet[line],cc16);break;
                        default:break;
                    }            
                            //setVoiceEchoCoders(&voices[line], coderEcho, coderEchoAtt);
                }
                snprintf(buf+2,LINE_LEN-2,"%3u %3u %3u %3u %3u %3u",echoCoderDur[line],echoCoderDurAtt[line],echoCoderInj[line],echoCoderInjAtt[line],echoCoderRet[line],echoCoderRetAtt[line]);
                break;

            case REVERb___: 
                if(varChge){                   
                    switch(coder){
                        case 1:setRevbCoder(line,cc16              ,revbCoderDurAtt[line],revbCoderShi[line],revbCoderShiAtt[line],revbCoderRet[line],revbCoderRetAtt[line]);break;
                        case 2:setRevbCoder(line,revbCoderDur[line],cc16                 ,revbCoderShi[line],revbCoderShiAtt[line],revbCoderRet[line],revbCoderRetAtt[line]);break;
                        case 3:setRevbCoder(line,revbCoderDur[line],revbCoderDurAtt[line],cc16              ,revbCoderShiAtt[line],revbCoderRet[line],revbCoderRetAtt[line]);break;
                        case 4:setRevbCoder(line,revbCoderDur[line],revbCoderDurAtt[line],revbCoderShi[line],cc16                 ,revbCoderRet[line],revbCoderRetAtt[line]);break;
                        case 5:setRevbCoder(line,revbCoderDur[line],revbCoderDurAtt[line],revbCoderShi[line],revbCoderShiAtt[line],cc16              ,revbCoderRetAtt[line]);break;
                        case 6:setRevbCoder(line,revbCoderDur[line],revbCoderDurAtt[line],revbCoderShi[line],revbCoderShiAtt[line],revbCoderRet[line],cc16);break;
                        default:break;
                    }            
                            //setVoiceEchoCoders(&voices[line], coderEcho, coderEchoAtt);
                }
                snprintf(buf+2,LINE_LEN-2,"%3u %3u %3u %3u %3u %3u",revbCoderDur[line],revbCoderDurAtt[line],revbCoderShi[line],revbCoderShiAtt[line],revbCoderRet[line],revbCoderRetAtt[line]);
                break;

            case MAPPING_2:                                                     // line MM_IN_LINE: input ; line MM_OUT_LINE: output ; font MM_FONT
                if(varChge && (coder==MM_OBJ_CODER || coder==MM_NUMOBJ_CODER || coder==MM_NUMIO_CODER)){    // coders_for_menu has already stored cc in the field
                    switch(coder){
                        case MM_OBJ_CODER:   mmObjChange(line,cc16);break;
                        case MM_NUMOBJ_CODER:mmFieldChange(mappingObjNum,line,cc16,mmObjNb);break;
                        case MM_NUMIO_CODER: mmFieldChange(mappingIoNum,line,cc16,mmIoNb[line]);break;
                        default:break;
                    }
                    mmCodersLoad(line);                                         // the coders follow the corrected fields
                    if(line==MM_IN_LINE){                                       // new input: line MM_OUT_LINE shows the output connected to it
                        mmLoadOutput();
                        if(!mode_scope){mmLineDsp(MM_OUT_LINE,false);}
                    }
                }
                if(rev){mmCoderSetup(line);}                                    // the maxima of the field coders depend on the line and on the type
                if(!mode_scope){
                    mmLineDsp(line,rev);
                    if(line==MM_LINES-1 || rev){mmLinksDsp();}                  // triangle and list, once both lines are displayed (redrawn only if something changed)
                }
                return;                                                         // displayed here, not with buf

            case SEQ______:                                                     // line = sequencer
                if(varChge){
                    if(coder==SEQSTEPSNB && seqCoderStepsNb[line]<1){          // number of steps: 1..SEQ_STEP_NB (setSeqCoders would turn 0 into 1 step:
                        seqCoderStepsNb[line]=1;                                // two positions of the coder for the same length) ; the coder follows
                        menuSeqCoders[SEQSTEPSNB]=1;
                    }
                    switch (coder){                                             // coders_for_menu has already stored the new coder value in seqCoderXxx[line]
                        case SEQGLEV:
                        case SEQGLEVATT:
                        case SEQMODE:
                        case SEQSTEPSNB:setSeqCoders(line,seqCoderGLev[line],seqCoderGLevAtt[line],seqCoderMode[line],seqCoderStepsNb[line]);break;
                        default: break;
                    }
                }
#ifndef ST7789
                {
                    // running: red triangle on the background of the line, then back to the colours of the line ; stopped: '_'
                    const char run[]={LNK_TXT_FG,LNK_PAL_CODE(LNK_PAL_RED),LNK_ICON_MIDDLE,LNK_ICON_CODE(RUN_PICTO),LNK_TXT_KCOL,0};
                    snprintf(buf+1,LINE_LEN-1,"%s %3u %3u %c%c %2u ",((seqStatus[line]&SEQ_S_RUN_BIT)==SEQ_S_RUNNING)?run:"_",
                             seqCoderGLev[line],seqCoderGLevAtt[line],LNK_ICON_MIDDLE,pictos[seqMode[line]],seqStepsNb[line]);  // running, level, attenuator, pictogram of the mode, number of steps
                }
#else
                buf[1]=((seqStatus[line]&SEQ_S_RUN_BIT)==SEQ_S_RUNNING)?'#':'_';                                    // running or stopped
                snprintf(buf+2,LINE_LEN-2,"%3u %3u m%u %2u ",seqCoderGLev[line],seqCoderGLevAtt[line],seqMode[line],seqStepsNb[line]);         // no pictograms on the ST7789
#endif
                break;

            case SEQCHAN__:                                                     // line = channel of the sequencer curSeq ; font 0
                if(varChge && coder==CHANSEG){                                  // new segment (already stored in curSeqSegment by coders_for_menu)
                    menuReloadRequest=true;                                     // the step coders must point at the steps of the new segment
                }
                {
                    const uint16_t seg=curSeqSegment[curSeq][line];
                    const char on[]={LNK_TXT_FG,LNK_PAL_CODE(LNK_PAL_RED),LNK_ICON_MIDDLE,LNK_ICON_CODE(RUN_PICTO),LNK_TXT_KCOL,0};
                    int n=snprintf(chanBuf,sizeof(chanBuf),"%u%s %u ",line,seqChanCtl[curSeq][line]?on:"_",seg);     // channel, on (red triangle) or off, segment
                    for(uint8_t k=0;k<SEQ_SEG_STEPS;k++){
                        const uint8_t step=seg*SEQ_SEG_STEPS+k;
                        n+=snprintf(chanBuf+n,sizeof(chanBuf)-n,"%3u",seqCoderStepLev[curSeq][step][line]);
                        if(seqStepCtl[curSeq][step][line]){                     // active gate: red triangle, then back to the colours of the line
                            n+=snprintf(chanBuf+n,sizeof(chanBuf)-n,"%c%c%c%c%c",LNK_TXT_FG,LNK_PAL_CODE(LNK_PAL_RED),LNK_ICON_MIDDLE,LNK_ICON_CODE(GATE_PICTO),LNK_TXT_KCOL);
                        }
                        else{n+=snprintf(chanBuf+n,sizeof(chanBuf)-n," ");}
                        if(k<SEQ_SEG_STEPS-1){n+=snprintf(chanBuf+n,sizeof(chanBuf)-n," ");}
                    }
                    if(!mode_scope){display(0,line*(12*2+1)+first_row,chanBuf,fgc,bgc,LNK_FONT_SMALL);}
                }
                return;                                                         // displayed here, not with buf

            default:break;

        }

    if(!mode_scope){    
        switch (type){
            case MENU0____:display(0,line*(12*1+6)+first_row,buf,fgc,bgc,1);break;
            case VOICES_FI:display11(0,line*(12*2+1)+first_row,buf,fgc,bgc,1);break;   // 11-pixel font: 29 characters fit in 320 pixels
            default:display(0,line*(12*2+1)+first_row,buf,fgc,bgc,1);break;
        }
    }
}

bool tbChge(uint8_t t,const char* title,uint8_t line,uint8_t object_type){             // detects a button change, then toggles its LED (displaying the title is no longer needed and should be removed)
    if(__builtin_expect(tbut[t] != oldTbut[t],false)){
        oldTbut[t]=!oldTbut[t];
        if(t!=MUTE_TBUT && t<TB_WS_2SHOW){              // the mute LED follows the sound state (muteLedUpdate) ; only the touch buttons that have a LED
            tbLeds[t]=((oldTbut[t]?TB_LED_STRONG:TB_LED_WEAK)<<5)|WS_COL_GREEN;
            setWsLeds(tbLeds+t,TB_FIRST_LED+t,1,tbLedsMask);
        }
        title_dsp(title,line,object_type);
        return true;
    }
    return false;
}


// lines per page of a menu shown by pages (0: every line on one screen)
static uint8_t menuPageLines(uint8_t type)
{
    return (type==ADSRL____)?ADSR_PER_PAGE:0;
}

void fullMenuDsp(const char* title,const char* menu,uint8_t linesNb,uint8_t line_len,uint8_t currline,uint8_t type,uint8_t coder,uint32_t cc,bool mode_scope){

    first_row=begline;
    if(type==MENU0____){first_row=begline_menu0;}
    tft_fill_rect_blank(0,0,TFT_H,TFT_W);   // clear screen
    if(type==MAPPING_2){mmLinksValid=false;}  // mapping menu: triangle and list to be drawn again
    title_dsp(title,0,type);
    uint8_t bgl=0;                          // first line to display
    if(type==MENU0____){bgl=1;}             // skip unused MENU0___ entry

    const uint8_t pl=menuPageLines(type);
    for(uint8_t l=bgl;l<linesNb;l++){
        if(pl && l/pl!=currline/pl){continue;}  // shown by pages: only the page of the current line
        fillVoices();
        //printf("beg:%d m:%s l:%d len:%d cl:%d type:%d cod:%d\n",first_row,menu+line_len*l,l,line_len,currline==l,type,coder);//,cc,mode_scope,NO_VAR_CHANGE);
        menuLineDsp(menu,l,line_len,currline==l,type,coder,cc,mode_scope,NO_VAR_CHANGE);
    }
}

// index of the value of a coder in its var table: the line, except for the coders of the general level of the synth,
// whose single value is the same for every line (var[GLCODER-1] and var[GLCODERATT-1] point at a single variable: var[k][line] would read past it)
static inline uint8_t coderIdx(uint8_t coder,uint8_t line)
{
    return (coder==GLCODER || coder==GLCODERATT) ? 0 : line;
}

// called when the line changes, before the coders are reloaded: a menu whose var table depends on the line points it at the values of the new line
static void menuLineChange(uint8_t type,uint8_t line,uint16_t** var)
{
    switch(type){
        case SEQCHAN__:                                         // channel menu of the sequencer curSeq (line = channel): the step coders show the current segment of the new channel
            for(uint8_t k=0;k<SEQ_SEG_STEPS;k++){
                var[CHANSTEP0-1+k]=seqCoderStepLev[curSeq][curSeqSegment[curSeq][line]*SEQ_SEG_STEPS+k];    // the channels of a step are contiguous: [line] gives the channel
            }
            var[CHANSEG-1]=curSeqSegment[curSeq];               // segment of every channel of this sequencer, indexed by the line
            break;
        case VOICES_FR:                                         // voices menus (line = voice): the coders start from the values of the voice,
        case VOICES_AM:                                         // even if it was set after menus_init
        case VOICES_FI:
        case VOICES_EF:
            vceTempLoad(line);
            break;
        case LMUX_____:                                         // lf mux menu (line = lf mux): the same for the copies of its coders
            lfmTempLoad(line);
            break;
        default:break;
    }
}

// reloads every coder of the menu with the values of the line (after menuLineChange: the var tables may depend on the line)
static void menuCodersReload(uint8_t type,uint8_t line,uint16_t** var,volatile int16_t* cTC)
{
    menuLineChange(type,line,var);
    for(uint8_t k=0;k<CODER_NB-1;k++){                      // var[k] serves coder k+1 ; coder 0 is the line
        if(var[k]!=nullptr){
            cTC[k+1]=var[k][coderIdx(k+1,line)];
        }
    }
}

// sub-menu of a line, opened by the switch SUB_MENU_SWITCH from a first-level menu: dispatched on the type of the menu ; returns true if a sub-menu was opened
static bool subMenu(uint8_t type,uint8_t line)
{
    bool opened=false;
    switch(type){
        case SEQ______:                                     // channel menu of the sequencer of the line
            curSeq=line;
            coders_for_menu("CHAN",(const char*)nullptr,SEQ_CHANNEL_NB,0,SEQCHAN__,menuChanCoders,codersSw,codersTB,menuMaxChanCoders,chanVar,0,CODER_NB,0,0);
            opened=true;
            break;
        default:break;                                      // no sub-menu for this menu
    }
    return opened;
}

// switches 1..n of a menu (the switch of coder 0 and SUB_MENU_SWITCH are handled by coders_for_menu): dispatched on the type of the menu
static void menuSwitch(uint8_t type,uint8_t line,int s)
{
    switch(type){
        case SEQ______:                                     // line = sequencer
            if(s==SEQ_START_STOP_SW){seqStartStop(line);}              // start / stop: toggles the run bit (interrupts masked by seqStartStop)
            else if(s==SEQ_RESET_SW){seqRestart(line);}                 // back to the start of the course of the mode
            break;
        case MAPPING_2:                                     // switch of the type coder: connection or disconnection
            if(s==MM_OBJ_CODER){
                mmConnect();
                mmLineDsp(MM_LINES-1-line,false);               // the other line: the colour of its frame may change (the line of the cursor, the triangle and the list: menuLineDsp, called next by coders_for_menu)
            }
            break;
        case ADSRL____:                                     // line = ADSR: the switches of coders 1 to 4 toggle its modes (AdsrModes, adsr.h)
            if(s>=ADSRATT && s<ADSRATT+ADSR_MODES_NB){adsrModeSwitch(line,(uint8_t)(s-ADSRATT));}
            break;
        case SEQCHAN__:                                     // line = channel: the switches of the step coders toggle the gates of the current segment
            if(s==CHANSEG){seqChanOnOff(curSeq,line);}          // switch of the segment coder: channel on / off
            else if(s>=CHANSTEP0 && s<CHANSTEP0+SEQ_SEG_STEPS){
                uint8_t* g=&seqStepCtl[curSeq][curSeqSegment[curSeq][line]*SEQ_SEG_STEPS+(s-CHANSTEP0)][line];
                *g=!*g;
            }
            break;
        default:break;
    }
}

// ****** coders_for_menu() ****** affiche un menu avec ligne courante en reverse avec des saisies optionnelles ; 
// si les lignes ont un libellé, text pointe sur le tableau[lineNb,line_len] ; lineNb nombre de lignes du menu et line_len la longueur du libellé
// si aucune saisie/variables c'est le type 0 (cTC[0] contient la valeur courante du 1er coder et maxi le nombre de lignes à afficher-1) 
//          - utilisé pour afficher un menu de dispatch sans saisie : voir menu0
// s'il y a des variables à afficher c'est un type!=0 : créer l'enum du type et une ligne d'affichage dans menuLineDsp
// s'il y a des variables à saisir via coder, uint16_t* var[] contient les pointeurs sur les tableaux uint16_t[line] (valeur courante du coder correspondant) voir comments dans boumboum.cpp
// donc var[coder-1][line] permet d'accéder à ces valeurs de coder (traitement spécifique éventuel selon le type dans menuLineDsp (ou ailleurs)
// tous les coders (CODER_NB) sont scrutés : ceux dont var[coder-1] vaut nullptr sont ignorés, les coders utilisés peuvent donc être discontinus
// exception : GLCODER et GLCODERATT (niveau général du synthé) sont actifs dans tous les menus, leur valeur est unique (indice 0, voir coderIdx)
// varNb n'est plus utilisé (la boucle couvre tous les coders) ; var ne doit pas valoir nullptr
// les traitements associés à la modif de variables sont appelés depuis menuLineDsp() ou l'affichage de la ligne est décrit
// switch : la sortie est déclenchée soit par le "return button" soit par l'appui du coder 0 ; la valeur retournée est le n° de ligne
// les autres switchs ne déclenchent plus le mode scope (débranché pour l'instant) ; coderNb indique le nombre de switchs scrutés (coder 0 inclu)
// cTC table des coders de la ligne ; cTS table des switchs ; cTB table des touchButtons 
uint8_t coders_for_menu(const char* title,const char* text,uint8_t linesNb,uint8_t line_len,uint8_t object_type,volatile int16_t* cTC,volatile bool* cTS, volatile bool *cTB,
     uint16_t *maxi,uint16_t** var,uint8_t varNb,uint8_t switchsNb,uint8_t line0,int8_t item)
{

    uint8_t line=line0;
    bool mode_scope=false;
    uint8_t type_scope=0;
    bool firstScope=true;
    uint8_t wave=0;
    uint8_t debug=false;

    menuLevel++;

    // general level of the synth: GLCODER and GLCODERATT are active in every menu, at the same place, with a single value (not indexed by the line)
    var[GLCODER-1]=&genSynthLevelCoder;
    var[GLCODERATT-1]=&genSynthLevelAttCoder;
    maxi[GLCODER]=LEVEL_STEPS-1;
    maxi[GLCODERATT]=MAX_ATT_CODER_VAL;
    cTC[GLCODER]=(int16_t)genSynthLevelCoder;           // the coders start from the current values: no jump when entering the menu
    menuCodersReload(object_type,line,var,cTC);         // the coders start from the values of the line: what a previous visit left in cTC is not written back

    coderSetup(cTC,cTS,cTB,maxi,linesNb);   // coderSetup initialise les variables du coder_handler avec cTC,cTS,cTB,maxi ; ignore lineNb

    printf("menu: %s ",title);
    fullMenuDsp(title,text,linesNb,line_len,line,object_type,0,0,false);

    while(1){
            
            fillVoices();        

            ledblinkn(2);           
            if(debug_ticker()){
                //if(adsrStatus[0]==ADSR_OFF){adsrStatus[0]=ADSR_ATT;adsrCurrEch[0]=0;}
            }
            
            int s=tst_switchs_(switchsNb);      // returns -1: nothing ; 0..n: number of the coder ; EMERGENCY_BUTTON (-100): unique button

            //if(s==EMERGENCY_BUTTON){i2s_start(!i2s_running);title_dsp(title,line,object_type);}           
            if(s==0){menuLevel--;return line;}    // switch du coder 0 ou capaTouch
            /*if(s>0){                          // switch coders 1 à n: scope mode, disconnected for now (cosmetic, and time saved)
                mode_scope=true;firstScope=true;
                if((s-1)!=wave){type_scope=1;}
                else type_scope^=1;
                wave=s-1;
            }*/
            if(s==SUB_MENU_SWITCH && menuLevel==1 && subMenu(object_type,line)){     // sub-menu of the line ; a menu without one gets this switch in menuSwitch
                menuCodersReload(object_type,line,var,cTC);     // back in this menu: its coders and its tables again for the coder interrupt, and its display
                coderSetup(cTC,cTS,cTB,maxi,linesNb);
                fullMenuDsp(title,text,linesNb,line_len,line,object_type,0,0,false);
            }
            else if(s>0){                                       // the other switches: their action depends on the menu
                menuSwitch(object_type,line,s);
                menuLineDsp(text,line,line_len,true,object_type,0,line,mode_scope,NO_VAR_CHANGE);
                title_dsp(title,line,object_type);                  // the title can show what the switch changed (modes of an ADSR)
            }

            if(tbChge(MUTE_TBUT,title,line,object_type)){i2s_start(!i2s_running);muteLedUpdate();title_dsp(title,line,object_type);}
            tbChge(SEQ_TBUT,title,line,object_type);   
//i2s_start(true);
            const uint8_t seqRun=seqPoll();                     // LEDs of the steps ; sequencers started or stopped by the interrupt (start/stop input, end of a one-way course)
            if(seqRun && object_type==SEQ______){               // their line again, for the triangle
                for(uint8_t s=0;s<MAX_SEQ;s++){
                    if(seqRun & (1<<s)){menuLineDsp(text,s,line_len,s==line,object_type,0,s,mode_scope,NO_VAR_CHANGE);}
                }
            }
            
            for(uint8_t coder=0;coder<CODER_NB;coder++){    // every coder: those whose var is nullptr are skipped ; coder 0 is the scroll

                uint32_t cc=cTC[coder];
                if(object_type==MENU0____ && coder==0 && cc==0){cc=1;}  // skip unused MENU0____ entry

                if(coder==0 && cc!=line){                   // coder 0 && line chge : scroll
                    const uint8_t pl=menuPageLines(object_type);
                    if(pl && cc/pl!=line/pl){               // shown by pages: another page
                        line=cc;
                        menuCodersReload(object_type,line,var,cTC);
                        fullMenuDsp(title,text,linesNb,line_len,line,object_type,0,0,mode_scope);
                    }
                    else{
                        menuLineDsp(text,line,line_len,false,object_type,coder,cc,mode_scope,NO_VAR_CHANGE);    // prev line no reverse display
                        line=cc;
                        menuCodersReload(object_type,line,var,cTC);     // rechargement de la valeur actuelle des coders (1 à n, le 0 est pour le depl vertical) pour la nouvelle ligne
                        menuLineDsp(text,line,line_len,true,object_type,coder,cc,mode_scope,NO_VAR_CHANGE);     // new line reverse display
                        title_dsp(title,line,object_type);
                    }
                }

                if(coder>0 && var[coder-1]!=nullptr){                   // coder 1-n pour variables de l'objet ; (ex lfos : coder 1 freq, coder 2 rc)
                                                                        // var[coder-1] : current coder object var ptr (ex lfos : var[0] = lfosCodersFreq ; var[1] lfosCoderCr etc )   
                        const uint8_t idx=coderIdx(coder,line);         // the line, or 0 for the general level coders
                        if(var[coder-1][idx]!=cc){                      // update coder value & display changes 
//printf("c=%u var:%u cc:%u\n",coder,var[coder-1][idx],cc);    // coders 1-n pour var 0-(n-1)                          
                            var[coder-1][idx]=cc;
                            menuLineDsp(text,line,line_len,true,object_type,coder,cc,mode_scope,VAR_CHANGE);  // values updates included 
                            if(menuReloadRequest){                      // the coder changed what the other coders point at: reload them, display again
                                menuReloadRequest=false;
                                menuCodersReload(object_type,line,var,cTC);
                                menuLineDsp(text,line,line_len,true,object_type,0,line,mode_scope,NO_VAR_CHANGE);
                            }
                            title_dsp(title,line,object_type);
                        }
                }        
            }

            if(mode_scope){
                switch(object_type){
                    case LFOS_____:if(firstScope){title_dsp(title,line,LFOS_____);}    
                        scope(lfoScopeBufReal,lfosFrequency[line],begline,false,firstScope,0,wave,2,line,0);
                        firstScope=false;break;
                    
                    case VOICES_FR:
                        if(firstScope){title_dsp(title,line,VOICES_FR);}
                        if(type_scope==1){scope(voicesScopeDataBuffer+line*SAMPLES_PER_BUFFER,voices[line].frequency,begline,false,firstScope,0,wave,1,line,0);}
                        else{scope((int32_t*)i2s_buf_scope,voices[line].frequency,begline,false,firstScope,0,wave,0,0,0);}
                        firstScope=false;         
                        break;

                    case ADSRL____: 
                        if(adsrScopeDisp[line]==true){
                        //for(uint16_t w=0;w<TFT_W;w++){printf("%i\n",adsrScopeBufReal[w]);}
                            adsrScopeDisp[line]=false;
                            if(firstScope){title_dsp(title,line,ADSRL____);}
                            scope(&adsrScopeBufReal[line],0,begline,false,firstScope,0,0,3,line,1);
                        }
                        break;
                    case LMUX_____:
                        if(lfmScopeDisp[line]==true){
                            lfmScopeDisp[line]=false;
                            if(firstScope){title_dsp(title,line,LFM____);}
                            scope(&lfmScopeBufReal[line],0,begline,false,firstScope,0,0,3,line,1);
                        }
                        break;
                    default:break;
                }
            }          
    }
}
