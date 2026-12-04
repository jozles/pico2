#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "const.h"
#include "coder.h"
#include "util.h"
#include "std_utils.h"
#include "menus.h"
#include "leds.h"
#include "frequences.h"
#include "miscControls.h"
#include "bb_i2s.h"
#include "input_tables_management.h"
#include "sound_level_management.h"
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

uint8_t tbLeds[TB_LEDS_NB];
bool tbLedsMask[TB_LEDS_NB];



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

extern uint16_t* vcesVarT[];
uint16_t tempVcesCoderAtt[VCES_OUTPUTS_NB][MAX_VOICES];      // pour accéder d'un ptr aux att (sin, ampl tri etc)
extern volatile int16_t menuVcesCodersT[];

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

extern uint16_t* vcesVarNs[];
uint16_t tempVceCoderNsW[MAX_VOICES];
uint16_t tempVceCoderNsWAtt[MAX_VOICES];
uint16_t tempVceCoderNsP[MAX_VOICES];
uint16_t tempVceCoderNsPAtt[MAX_VOICES];
extern volatile int16_t menuVcesCodersNs[];

extern uint16_t adsrCoderAtt[MAX_ADSR];                      // current lfo freq
extern uint16_t adsrCoderDec[MAX_ADSR];
extern uint16_t adsrCoderSus[MAX_ADSR];
extern uint16_t adsrCoderRel[MAX_ADSR];
extern uint16_t adsrCoderLev[MAX_ADSR];
extern uint16_t adsrCoderAttAtt[MAX_ADSR];
extern uint16_t adsrCoderDecAtt[MAX_ADSR];
extern uint16_t adsrCoderSusAtt[MAX_ADSR];
extern uint16_t adsrCoderRelAtt[MAX_ADSR];
extern uint16_t adsrCoderLevAtt[MAX_ADSR];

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

volatile bool codersSw[CODER_NB];                           // coder it handler scans all physical coders
volatile bool codersTB[CODER_NB];                           // coder it handler scans all touchButtons
extern volatile bool* coderTouchB;
//bool oldCTB[CODER_NB];

extern uint16_t seqCoderGLev[MAX_SEQ];
extern uint16_t seqCoderGLevAtt[MAX_SEQ];
extern uint16_t seqCoderMode[MAX_SEQ];
extern uint16_t seqCoderStepsNb[MAX_SEQ];
extern uint16_t seqCoderStepLev[MAX_SEQ][SEQ_CHANNEL_NB][SEQ_STEP_NB];
extern volatile int16_t menuSeqCoders[];
extern uint16_t* seqVar[];
extern uint8_t seqMode[];
extern uint8_t seqCtl[MAX_SEQ];

// sequencer
// the sequencer choice is made with the menu button always active ; pressing it go back to general menu
// the sequencer # general level is made with the coder SEQ_CODER_GLEV ;
// the sequencer # general level att is made with the coder SEQ_CODER_GLEV_ATT ;
// the channel choice is made with the coder SEQ_CODER_CHANNEL ; 
// the ative step number choice is made with SEQ_CODER_STEP_NB ; pressing it follow the validation rules (see below)
// the sequencer config choice is made with SEQ_CODER_CONFIG ; pressing it follow the validation rules (see below)
// the channel start/stop is made by pressing SEQ_CODER_CHANNEL ;
// validation rules : initialy pressing the coder is needed to validate the entry ; 
//      pressing while the entry is not modified go to direct entry : no validation needed ; pressing again go back to validation mode


uint8_t curSeq=0;
uint8_t curSeqChannel[MAX_SEQ];
uint8_t curSeqSegment[MAX_SEQ][SEQ_CHANNEL_NB];
bool    curSeqStepValid[MAX_SEQ];
uint8_t curSeqStepCapture[MAX_SEQ];
bool    curSeqConfValid[MAX_SEQ];
uint8_t curSeqConfCapture[MAX_SEQ];

void seqMenuInit()
{
    curSeq=0;
    for(uint8_t s=0;s<MAX_SEQ;s++){
        curSeqChannel[s]=0;
        curSeqStepValid[s];
        curSeqStepCapture[s]=0;
        curSeqConfValid[s]=false;
        curSeqConfCapture[s]=0;
        for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
            curSeqSegment[s][c]=0;
        }
    }
}

// mapping

#define MAPPING_CODER_NB 6
volatile int16_t mappingCoders[CODER_NB];   // [0] curr input nb ; [1] curr_input value ; [2] norm ; [3] shift ; [4] trig ; [5] trig level
uint16_t maxMappingCoders[CODER_NB]={TOTAL_INPUTS_ID_REAL,MAX_OUTPUTS_REAL,3,2,4,0xffff,0,0};

// i2s

extern int32_t* i2s_buffer[];
extern volatile int32_t* i2s_buf_scope;                      // last loaded buffer for scope
extern bool i2s_running;

// menu

#define SWIGNORE 1000
uint32_t swIgnore=millisCounter;
uint32_t tbIgnore=millisCounter+1;  // décale swIgnore/tbIgnore

#define LINE_LEN (TFT_W/12+1)
char buf[LINE_LEN];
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

enum WavesAmps {
     OSCSINAMP,
     OSCTRIAMP,
     OSCSAWAMP,
     OSCSQRAMP,
     OSCWHAMP,
     OSCPNKAMP
};

enum WavesAtt {
     OSCSINAMPATT,
     OSCTRIAMPATT,
     OSCSAWAMPATT,
     OSCSQRAMPATT,
     OSCWHAMPATT,
     OSCPNKAMPATT  
};

enum AdsrCoders {        // coders pour menu adsr
     ADSRMENU,
     ADSRATT,
     ADSRDEC,
     ADSRSUS,
     ADSRREL,
     ADSRLEV
};

enum NoisesCoders {
     NOISEMENU,
     NOISEWHCODERAMP,
     NOISEWHCODERAMPATT,
     NOISEPKCODERAMP,
     NOISEPKCODERAMPATT
};

enum EchoCoders {        // coders pour menu echo
     ECHOMENU,
     ECHODUR,
     ECHODURATT,
     ECHOINJ,
     ECHOINJATT,
     ECHORET,
     ECHORETATT
};

enum RevbCoders {        // coders pour menu echo
     REVBMENU,
     REVBDUR,
     REVBDURATT,
     REVBSHI,
     REVBSHIATT,
     REVBRET,
     REVBRETATT
};

enum SeqCoders {        // coders pour menu sequencers
     SEQMENU,
     SEQGLEV,
     SEQGLEVATT,
     SEQMODE,
     SEQSTEPSNB,
     SEQCHAN_NB
};

// ****** inits ******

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
// la ligne 0 de tous les menus est préchargée dans l'init ; c'est ensuite géré dans coders_for_menu
//
void menus_init(){ 
    printf("====== menu_init ======");
    
    seqMenuInit();

    for(uint8_t v=0;v<MAX_VOICES;v++){
        
        for(uint8_t a=0;a<VCES_OUTPUTS_NB;a++){
            //voices[v].coderSw[a]=true;
            tempVcesCoderAmp[a][v]=voices[v].coderWaveAmpl[a];
            tempVcesCoderAtt[a][v]=voices[v].coderWaveAmplAtt[a];
        }
        //for(uint8_t i=0;i<VCES_OUTPUTS_NB;i++){printf("+++++v:%u w:%u =%i \n",v,i,tempVcesCoderAmp[i][v]);}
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
        vcesVarT[c]=nullptr;
        vcesVarFi[c]=nullptr;
        adsrVar[c]=nullptr;
        lfmVar[c]=nullptr;
        echoVar[c]=nullptr;
        revbVar[c]=nullptr;
    }
    
    // pour chaque menu : 
    //          setup des xxxVar  
    //          pré-chargement dans menuxxx des valeurs de la ligne 0

    // ***   lfos  ***
    lfosVar[OSCCODERFREQ-1]=lfosCodersFreq;     // lfosVar[0]
    lfosVar[OSCCODERCRA-1]=lfosCoderCycleR;     // lfosVar[1]
    lfosVar[OSCCODERFREQATT-1]=lfosCodersFreqAtt;     // lfosVar[2] (atténuateur de la valeur de l'input)  
    lfosVar[OSCCODERCRAATT-1]=lfosCoderCycleRAtt;     // lfosVar[3] (atténuateur de la valeur de l'input)    
    menuLfosCoders[OSCMENU]=0;                  // line 0 du menu
    menuLfosCoders[1]=lfosCodersFreq[0];
    menuLfosCoders[2]=lfosCoderCycleR[0];
    menuLfosCoders[3]=lfosCodersFreqAtt[0];     // (atténuateur de la valeur de l'input)
    menuLfosCoders[4]=lfosCoderCycleRAtt[0];    // (atténuateur de la valeur de l'input)
    // ***  voices Fr ***
    vcesVarF[OSCCODERFREQ-1]=tempVceCoderFreq;   // vcesVarF[0]
    vcesVarF[OSCCODERCRA-1]=tempVceCoderCycleR;  // vcesVarF[1]
    vcesVarF[OSCCODERCRAATT-1]=tempVceCoderCycleRAtt;
    vcesVarF[OSCCODERFREQATT-1]=tempVceCoderFreqAtt;
    menuVcesCodersF[OSCMENU]=0;                  // line 0 du menu
    menuVcesCodersF[OSCCODERFREQ]=voices[0].coderFreq;
    menuVcesCodersF[OSCCODERCRA]=voices[0].coderCycleR;
    menuVcesCodersF[OSCCODERFREQATT]=voices[0].coderFreqAtt;    // (atténuateur de la valeur de l'input)
    menuVcesCodersF[OSCCODERCRAATT]=voices[0].coderCycleRAtt;   // (atténuateur de la valeur de l'input)
        // ***  voices Amp ***
    vcesVarM[WSIN]=tempVcesCoderAmp[WSIN];   
    vcesVarM[WTRI]=tempVcesCoderAmp[WTRI];
    vcesVarM[WSAW]=tempVcesCoderAmp[WSAW];
    vcesVarM[WSQR]=tempVcesCoderAmp[WSQR];
    vcesVarM[WHIT]=tempVcesCoderAmp[WHIT];
    vcesVarM[PONK]=tempVcesCoderAmp[PONK];
    //for(uint8_t i=0;i<VCES_OUTPUTS_NB;i++){printf("=====v:%u w:%u =%i\n",0,i,vcesVarM[i][0]);}
    menuVcesCodersM[OSCMENU]=0;                  // line 0 du menu
    menuVcesCodersM[WSIN+1]=voices[0].coderWaveAmpl[WSIN];
    menuVcesCodersM[WTRI+1]=voices[0].coderWaveAmpl[WTRI];
    menuVcesCodersM[WSAW+1]=voices[0].coderWaveAmpl[WSAW];     
    menuVcesCodersM[WSQR+1]=voices[0].coderWaveAmpl[WSQR];
    menuVcesCodersM[WHIT+1]=voices[0].coderWaveAmpl[WHIT];
    menuVcesCodersM[PONK+1]=voices[0].coderWaveAmpl[PONK];
        // *** voices effects ***
    vcesVarE[EFFECHO-1]=tempVceCoderEcho;  
    vcesVarE[EFFECHOATT-1]=tempVceCoderEchoAtt;
    vcesVarE[EFFREVB-1]=tempVceCoderRevb;  
    vcesVarE[EFFREVBATT-1]=tempVceCoderRevbAtt;    
    vcesVarE[EFFGENAMP-1]=tempVceCoderGenAmp;
    vcesVarE[EFFGENAMPATT-1]=tempVceCoderGenAmpAtt;
    menuVcesCodersE[EFFMENU]=0;                  // line 0 du men
    menuVcesCodersE[EFFECHO]=voices[0].coderEcho;
    menuVcesCodersE[EFFECHOATT]=voices[0].coderEchoAtt;
    menuVcesCodersE[EFFREVB]=voices[0].coderReverb;
    menuVcesCodersE[EFFREVBATT]=voices[0].coderReverbAtt;
    menuVcesCodersE[EFFGENAMP]=voices[0].coderGenAmpl;
    menuVcesCodersE[EFFGENAMPATT]=voices[0].coderGenAmplAtt;
        // ***  voices Att ***
    vcesVarT[WSIN]=tempVcesCoderAtt[WSIN];   
    vcesVarT[WTRI]=tempVcesCoderAtt[WTRI];
    vcesVarT[WSAW]=tempVcesCoderAtt[WSAW];
    vcesVarT[WSQR]=tempVcesCoderAtt[WSQR];
    vcesVarT[WHIT]=tempVcesCoderAtt[WHIT];
    vcesVarT[PONK]=tempVcesCoderAtt[PONK];
    menuVcesCodersT[OSCMENU]=0;                  // line 0 du menu
    menuVcesCodersT[WSIN+1]=voices[0].coderWaveAmplAtt[WSIN];
    menuVcesCodersT[WTRI+1]=voices[0].coderWaveAmplAtt[WTRI];
    menuVcesCodersT[WSAW+1]=voices[0].coderWaveAmplAtt[WSAW];     
    menuVcesCodersT[WSQR+1]=voices[0].coderWaveAmplAtt[WSQR];
    menuVcesCodersT[WHIT+1]=voices[0].coderWaveAmplAtt[WHIT];
    menuVcesCodersT[PONK+1]=voices[0].coderWaveAmplAtt[PONK];
        // *** voices Filters ***
    vcesVarFi[FILTCODERFREQ-1]=tempVceCoderFiFreq;
    vcesVarFi[FILTCODERFREQATT-1]=tempVceCoderFiFreqAtt;
    vcesVarFi[FILTCODERLEVELATT-1]=tempVceCoderFiLevAtt;
    vcesVarFi[FILTCODERRES-1]=tempVceCoderFiRes;
    vcesVarFi[FILTCODERRESATT-1]=tempVceCoderFiResAtt;            
    menuVcesCodersFi[FILTMENU]=0;                  // line 0 du menu 
    menuVcesCodersFi[FILTCODERFREQ]=voices[0].coderFilterFreq;
    menuVcesCodersFi[FILTCODERFREQATT]=voices[0].coderFilterFreqAtt;    // (atténuateur de la valeur de l'input)      
    menuVcesCodersFi[FILTCODERLEVELATT]=voices[0].coderFilterLevAtt;
    menuVcesCodersFi[FILTCODERRES]=voices[0].coderFilterRes;
    menuVcesCodersFi[FILTCODERRESATT]=voices[0].coderFilterResAtt;    
        // ***  Adsr  ****
    adsrVar[ADSRATT-1]=adsrCoderAtt;            // adsrVar[0]
    adsrVar[ADSRDEC-1]=adsrCoderDec;            // adsrVar[1]
    adsrVar[ADSRSUS-1]=adsrCoderSus;            // adsrVar[2]
    adsrVar[ADSRREL-1]=adsrCoderRel;            // adsrVar[3]
    adsrVar[ADSRLEV-1]=adsrCoderLev;            // adsrVar[4]
    menuAdsrCoders[ADSRMENU]=0;                 // line 0 du menu
    menuAdsrCoders[ADSRATT]=adsrCoderAtt[0];
    menuAdsrCoders[ADSRDEC]=adsrCoderDec[0];
    menuAdsrCoders[ADSRSUS]=adsrCoderSus[0];
    menuAdsrCoders[ADSRREL]=adsrCoderRel[0];
    menuAdsrCoders[ADSRLEV]=adsrCoderLev[0];
            // ***  Echo  ****
    echoVar[ECHODUR-1]=echoCoderDur;
    echoVar[ECHODURATT-1]=echoCoderDurAtt;
    echoVar[ECHOINJ-1]=echoCoderInj;
    echoVar[ECHOINJATT-1]=echoCoderInjAtt;
    echoVar[ECHORET-1]=echoCoderRet;
    echoVar[ECHORETATT-1]=echoCoderRetAtt;
    menuEchoCoders[ECHOMENU]=0;                 // line 0 du menu
    menuEchoCoders[ECHODUR]=echoCoderDur[0];
    menuEchoCoders[ECHODURATT]=echoCoderDurAtt[0];    
    menuEchoCoders[ECHOINJ]=echoCoderInj[0];
    menuEchoCoders[ECHOINJATT]=echoCoderInjAtt[0];    
    menuEchoCoders[ECHORET]=echoCoderRet[0];
    menuEchoCoders[ECHORETATT]=echoCoderRetAtt[0];
            // ***  Reverb  ****
    revbVar[REVBDUR-1]=revbCoderDur;
    revbVar[REVBDURATT-1]=revbCoderDurAtt;
    revbVar[REVBSHI-1]=revbCoderShi;
    revbVar[REVBSHIATT-1]=revbCoderShiAtt;
    revbVar[REVBRET-1]=revbCoderRet;
    revbVar[REVBRETATT-1]=revbCoderRetAtt;
    menuRevbCoders[REVBMENU]=0;                 // line 0 du menu
    menuRevbCoders[REVBDUR]=revbCoderDur[0];
    menuRevbCoders[REVBDURATT]=revbCoderDurAtt[0];    
    menuRevbCoders[REVBSHI]=revbCoderShi[0];
    menuRevbCoders[REVBSHIATT]=revbCoderShiAtt[0];    
    menuRevbCoders[REVBRET]=revbCoderRet[0];
    menuRevbCoders[REVBRETATT]=revbCoderRetAtt[0];
    // ***  Lfm  ****     
    for(uint8_t c=0;c<CODER_NB;c++){menuLfmCoders[c]=0;}        
    for(uint8_t in=0;in<LFM_INPUTS_NB;in++){
        for(uint8_t l=0;l<MAX_LFM;l++){
            tempLfmCoders[in*2][l]=lfmCoder[in][l];         //>>(sizeof(lfmCoder[0][0])*8-MAX_CTL_ATT_SHIFT-1);
            tempLfmCoders[in*2+1][l]=lfmCoderAtt[in][l];
        }   
        lfmVar[in*2]=tempLfmCoders[in*2];            // inputs data ptr
        lfmVar[in*2+1]=tempLfmCoders[in*2+1];        // inputs data ptr        
        menuLfmCoders[in*2+1]=tempLfmCoders[in*2][0];    // level of input in, mux 0
        menuLfmCoders[in*2+2]=tempLfmCoders[in*2+1][0];  // attenuator of input in, mux 0
    }                         
    
    // ***  Sequencer  ****
    seqVar[SEQGLEV-1]=seqCoderGLev;                     // seqVar[0]
    seqVar[SEQGLEVATT-1]=seqCoderGLevAtt;               // seqVar[1]
    seqVar[SEQMODE-1]=seqCoderMode;
    seqVar[SEQSTEPSNB-1]=seqCoderStepsNb;
    menuSeqCoders[SEQMENU]=0;                           // line 0 du menu
    menuSeqCoders[SEQGLEV]=seqCoderGLev[0];
    menuSeqCoders[SEQGLEVATT]=seqCoderGLevAtt[0];
    menuSeqCoders[SEQMODE]=seqCoderMode[0];
    menuSeqCoders[SEQSTEPSNB]=seqCoderStepsNb[0];
    for(uint8_t c=0;c<SEQ_CHANNEL_NB;c++){
        for(uint8_t s=0;s<SEQ_STEP_NB;s++){
            menuSeqCoders[s+1]=seqCoderStepLev[0][c][s];
        }
    }

    //disp_lfm(255,(char*)"menu_Init");

    // *** tbut ***
    if(i2s_start){tbut[MUTE_TBUT]=true;}
    for(uint8_t b=0;b<MAX_TBUT;b++){
        oldTbut[b]=tbut[b];
    }

    // *** leds ***
    for(uint8_t l=0;l<TB_LEDS_NB;l++){
        tbLeds[l]=((oldTbut[l]*3)<<5)|WS_COL_GREEN;;
        tbLedsMask[l]=true;
    }

    setWsLeds(tbLeds,TB_LEDS_POS,TB_LEDS_NB,tbLedsMask);
        
    mappingCoders[0]=0; // ligne 0
    printf(" end\n"); 
}

// ****** display title ******
void title_dsp(const char* title,uint8_t item,uint8_t type,float v0, int32_t v1, int32_t v2){

    char onoff[2]={'O','I'};
    bool tb7=tbut[7];

    memset(buf,0x20,LINE_LEN);buf[LINE_LEN-1]=0x00;
    memset(buf2,0x20,LINE_LEN);buf2[LINE_LEN-1]=0x00;
    switch(type){
        case VOICES_FR:snprintf(buf,LINE_LEN,"%s:%u %+i %c%c",title,item,voices[item].coderCycleR-MAXCODER_RC/2,onoff[i2s_running],onoff[tb7]);break;
        case VOICES_AM:snprintf(buf,LINE_LEN,"%s:%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case VOICES_AT:snprintf(buf,LINE_LEN,"%s:%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case VOICES_FI:snprintf(buf,LINE_LEN,"%s %u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case LFOS_____:snprintf(buf,LINE_LEN,"%s:%u %u %+i %c%c",title,item,lfosCodersFreq[item],lfosCoderCycleR[item]-MAXCODER_RC/2,onoff[i2s_running],onoff[tb7]);
                       snprintf(buf2,LINE_LEN,"crAt:%i frAt:%i",lfosCoderCycleRAtt[item],lfosCodersFreqAtt[item]);break;        
        case ADSRL____:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);
                       snprintf(buf2,LINE_LEN,"%u %u %u %+u %u",adsrCoderAtt[item],adsrCoderDec[item],adsrCoderSus[item],adsrCoderRel[item],adsrCoderLev[item]);break;
        case ECHOs____:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case REVERb___:snprintf(buf,LINE_LEN,"%s%u %c%c",title,item,onoff[i2s_running],onoff[tb7]);break;
        case SEQ______:snprintf(buf,LINE_LEN,"%s:%u %u %u",title,item,seqCoderGLev[0],seqCoderGLevAtt[0]);break;       
        default:snprintf(buf,LINE_LEN,"%s %u %c%c   ",title,type,onoff[i2s_running],onoff[tb7]);break;
    }        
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
    memcpy(buf11x12+3+1+ln+1,&ctl_output_name[ctl_input_srce[inp]],8);    // +8 //IN_OUT_NAME_LEN);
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

            ws_show_3(30);
            ledblinkn(2);
            //if(!mode_scope){test_st7789_2();}       // animation balayage de lignes
            //debug_ticker();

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

            case VOICES_AM:          
                if(varChge){
                    switch(line){
                        //case WECHO:setVoiceEchoCoders(&voices[line], cc16, voices[line].coderEchoAtt);break;
                        //case WECHOATT:setVoiceEchoCoders(&voices[line], voices[line].coderEcho, cc16);break;
                        default:setVoiceAmplCoders(&voices[line],coder-1,cc,voiceAmplAtt(&voices[line],coder-1));     // coders 1-6: the waves ; the gain coder is in the frequency menu
                                dumpLine=line; dumpRequest=true;break;
                    }
                }
                              
                snprintf(buf+2,LINE_LEN-2,"%u %u %u %u %u %u ",voices[line].coderWaveAmpl[WSIN],voices[line].coderWaveAmpl[WTRI],voices[line].coderWaveAmpl[WSAW],
                    voices[line].coderWaveAmpl[WSQR],voices[line].coderWaveAmpl[WHIT],voices[line].coderWaveAmpl[PONK]);               
                break;                       

            case VOICES_AT:      
                if(varChge){
                    setVoiceAmplCoders(&voices[line],coder-1,voiceAmplCoder(&voices[line],coder-1),cc);
                }
           
                snprintf(buf+2,LINE_LEN-2,"%u %u %u %u %u %u ",voices[line].coderWaveAmplAtt[WSIN],voices[line].coderWaveAmplAtt[WTRI],voices[line].coderWaveAmplAtt[WSAW],
                    voices[line].coderWaveAmplAtt[WSQR],voices[line].coderWaveAmplAtt[WHIT],voices[line].coderWaveAmplAtt[PONK]);               
                break;
            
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
                        case ADSRLEV:setAdsrLevCoders(line,cc,adsrCoderLevAtt[line]);break;
                        default: break;
                    }
                }
                snprintf(buf+2,LINE_LEN-2,"%3u %3u %3u %3u %2u",adsrCoderAtt[line],adsrCoderDec[line],adsrCoderSus[line],adsrCoderRel[line],adsrCoderLev[line]);
                break;

            case LMUX_____:
                //printf("%c=%u:%u cc:%3u v:%3u la:%3u lc:%3u ",fl[varChge ? 1:0],line,coder-(varChge ? 1:0),cc16,lfmVar[coder-(varChge ? 1:0)][line],lfmCoderAtt[coder-(varChge ? 1:0)][line],lfmCoder[coder-(varChge ? 1:0)][line]); // varChge true uniquement avec coder>0
                if(varChge){
                // coder 0 : line ; 1:gen_level ; 2:genAtt ; 3:in1_level ; 4:in1_att ; 5:in2_level ; 6:in2_att ; 
                    switch(coder){
                        case 1:setLfmCoders(line,0,cc16,lfmCoderAtt[0][line]);break;
                        case 2:setLfmCoders(line,0,lfmCoder[0][line],cc16);break;
                        case 3:setLfmCoders(line,1,cc16,lfmCoderAtt[1][line]);break;
                        case 4:setLfmCoders(line,1,lfmCoder[1][line],cc16);break;
                        case 5:setLfmCoders(line,2,cc16,lfmCoderAtt[2][line]);break;
                        case 6:setLfmCoders(line,2,lfmCoder[2][line],cc16);break;
                        default:break;
                    }
                }
//disp_lfm(line);
//printf("c0:%u a0:%u c1:%u a1:%u c2:%u a2:%u out:%i\n",lfmCoder[0][line],lfmCoderAtt[0][line],lfmCoder[1][line],lfmCoderAtt[1][line],lfmCoder[2][line],lfmCoderAtt[2][line],lfmOutputValues[line]);
//printf(" lc:%6u iv:%i out:%i\n",lfmCoder[coder-(varChge ? 1:0)][line],intermediateOutputValues[line],lfmOutputValues[line]);                
                snprintf(buf+2,LINE_LEN-2,"%3u %3u %3u %3u %3u %3u",lfmCoder[0][line],lfmCoderAtt[0][line],lfmCoder[1][line],lfmCoderAtt[1][line],lfmCoder[2][line],lfmCoderAtt[2][line]);
                break;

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

            case SEQ______:
                if(varChge){

                    // !!!!! // first seq only for the moment ; line is channel
                    switch (coder){
                        case SEQMENU: break;
                        case SEQGLEV: break;
                        case SEQGLEVATT: break;
                        case SEQSTEPSNB: break;
                        case SEQCHAN_NB: break;
                        default: break;
                    }
                }
                //snprintf(buf+2,LINE_LEN-2,"%2u %3u ",seqCoderGLev[0],seqCoderGLevAtt[0]);
                for (uint8_t s=0;s<SEQ_STEP_NB;s++){
                    snprintf(buf+2+3*s,LINE_LEN-2,"%2u ",seqCoderStepLev[0][line][s]);  // first seq only for the moment
                }
                break;

            case SEQCHAN__:
                if(varChge){
                }
                break;              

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

bool tbChge(uint8_t t,const char* title,uint8_t line,uint8_t object_type){             // detect if button chge then toggle led (diplay (led value) title is no more needed and should be remove)
    if(__builtin_expect(tbut[t] != oldTbut[t],false)){
        oldTbut[t]=!oldTbut[t];
        *(tbLeds+t)=((oldTbut[t]*3)<<5)|WS_COL_GREEN;
        setWsLeds(tbLeds+t,TB_LEDS_POS+t,1,tbLedsMask);
        title_dsp(title,line,object_type);
        return true;
    }
    return false;
}


void fullMenuDsp(const char* title,const char* menu,uint8_t linesNb,uint8_t line_len,uint8_t currline,uint8_t type,uint8_t coder,uint32_t cc,bool mode_scope){

    first_row=begline;
    if(type==MENU0____){first_row=begline_menu0;}
    tft_fill_rect_blank(0,0,TFT_H,TFT_W);   // clear screen
    title_dsp(title,0,type);
    uint8_t bgl=0;                          // first line to display
    if(type==MENU0____){bgl=1;}             // skip unused MENU0___ entry

    for(uint8_t l=bgl;l<linesNb;l++){
        fillVoices();
        //printf("beg:%d m:%s l:%d len:%d cl:%d type:%d cod:%d\n",first_row,menu+line_len*l,l,line_len,currline==l,type,coder);//,cc,mode_scope,NO_VAR_CHANGE);
        menuLineDsp(menu,l,line_len,currline==l,type,coder,cc,mode_scope,NO_VAR_CHANGE);
    }
}

char pictos[SEQ_MODES_NB]={        
    (0x80+SEQM_UP_FR),
    (0x80+SEQM_UP_OW),
    (0x80+SEQM_DOWN_FR),
    (0x80+SEQM_DOWN_OW),
    (0x80+SEQM_UD_FR),
    (0x80+SEQM_UD_OW),
    (0x80+SEQM_RND_FR),
    (0x80+SEQM_RND_OW)
};

void fullSeqDsp()
{
    uint16_t fgc=COL_YELLOW;
    uint16_t bgc=0x0000;
    uint8_t lineLen=12;
    for(uint8_t s=0;s<MAX_SEQ;s++){
        snprintf(buf,lineLen,"%u %2u \x01%c %u ",s,seqCoderStepsNb[curSeq],pictos[seqMode[s]],curSeqChannel);
        if(seqCtl[s]){lnk_color(COL_RED, COL_BLACK);}
        else lnk_color(COL_GREEN, COL_BLACK);
        display(0,s*(12*1+6)+first_row,buf,fgc,bgc,1);
    }
}

void coders_for_sequencer(volatile int16_t* cTC,volatile bool* cTS,volatile bool* cTB,uint16_t* maxi,uint16_t** var,uint8_t varNb)
{
    coderSetup(cTC,cTS,cTB,maxi,1+16);

    printf("menu: sequencers");
    fullSeqDsp();

    while(1){
            //ws_show_3(30);
            ledblinkn(2);           
            if(debug_ticker()){
                //if(adsrStatus[0]==ADSR_OFF){adsrStatus[0]=ADSR_ATT;adsrCurrEch[0]=0;}
            }

            int s=tst_switchs_(CODER_NB);      // returns -1: nothing ; 0..n: number of the coder ; EMERGENCY_BUTTON = -100

            //if(s==EMERGENCY_BUTTON){i2s_start(!i2s_running);title_dsp(title,line,object_type);}           
            if(s==0){return;}    // switch du coder 0 ou capaTouch

            if(tbChge(MUTE_TBUT,"sequencers",curSeq,SEQ______)){i2s_start(!i2s_running);};
            tbChge(SEQ_TBUT,"sequencers",curSeq,SEQ______); 
    }
    
}

// ****** coders_for_menu() ****** affiche un menu avec ligne courante en reverse avec des saisies optionnelles ; 
// si les lignes ont un libellé, text pointe sur le tableau[lineNb,line_len] ; lineNb nombre de lignes du menu et line_len la longueur du libellé
// si aucune saisie/variables c'est le type 0 (cTC[0] contient la valeur courante du 1er coder et maxi le nombre de lignes à afficher-1) 
//          - utilisé pour afficher un menu de dispatch sans saisie : voir menu0
// s'il y a des variables à afficher c'est un type!=0 : créer l'enum du type et une ligne d'affichage dans menuLineDsp
// s'il y a des variables à saisir via coder, uint16_t* var[] contient les pointeurs sur les tableaux uint16_t[line] (valeur courante du coder correspondant) voir comments dans boumboum.cpp
// donc var[coder-1][line] permet d'accéder à ces valeurs de coder (traitement spécifique éventuel selon le type dans menuLineDsp (ou ailleurs)
// varNb est le nombre de variables 
// les traitements associés à la modif de variables sont appelés depuis menuLineDsp() ou l'affichage de la ligne est décrit
// switch : la sortie est déclenchée soit par le "return button" soit par l'appui du coder 0 ; la valeur retournée est le n° de ligne
// les autres switchs passent en mode scope si le type de menu le gère ; coderNb indique le nombre de coders valides (coder 0 inclu)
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

    coderSetup(cTC,cTS,cTB,maxi,linesNb);   // coderSetup initialise les variables du coder_handler avec cTC,cTS,cTB,maxi ; ignore lineNb

    printf("menu: %s ",title);
    fullMenuDsp(title,text,linesNb,line_len,line,object_type,0,0,false);

    while(1){
            
            fillVoices();        

            //ws_show_3(30);
            ledblinkn(2);           
            if(debug_ticker()){
                //if(adsrStatus[0]==ADSR_OFF){adsrStatus[0]=ADSR_ATT;adsrCurrEch[0]=0;}
            }
            
            int s=tst_switchs_(switchsNb);      // returns -1: nothing ; 0..n: number of the coder ; EMERGENCY_BUTTON (-100): unique button

            //if(s==EMERGENCY_BUTTON){i2s_start(!i2s_running);title_dsp(title,line,object_type);}           
            if(s==0){return line;}    // switch du coder 0 ou capaTouch
            if(s>0){                            // switch coders 1 à n
                mode_scope=true;firstScope=true;
                if((s-1)!=wave){type_scope=1;}
                else type_scope^=1;
                wave=s-1;
            }

            if(tbChge(MUTE_TBUT,title,line,object_type)){i2s_start(!i2s_running);};
            tbChge(SEQ_TBUT,title,line,object_type);   
            
            for(uint8_t coder=0;coder<varNb+1;coder++){     // varNb nbre d'items dans la ligne + 1 = nbre coders utilisés + coder de scroll

                uint32_t cc=cTC[coder];
                if(object_type==MENU0____ && cc==0){cc=1;}  // skip unused MENU0____ entry

                if(coder==0 && cc!=line){                   // coder 0 && line chge : scroll
                                  
                    menuLineDsp(text,line,line_len,false,object_type,coder,cc,mode_scope,NO_VAR_CHANGE);    // prev line no reverse display
                    line=cc;
                    for(uint8_t k=0;k<varNb;k++){           // rechargement de la valeur actuelle des coder(1 à n, le 0 est pour le depl vertical) pour la nouvelle ligne ()
                        if(var[k]!=nullptr){
                            cTC[k+1]=var[k][line];
                        }
                    }
                    menuLineDsp(text,line,line_len,true,object_type,coder,cc,mode_scope,NO_VAR_CHANGE);     // new line reverse display
                    title_dsp(title,line,object_type);          
                }

                if(varNb>0 && coder>0 && var[coder-1]!=nullptr){        // coder 1-n pour variables de l'objet ; (ex lfos : coder 1 freq, coder 2 rc)
                                                                        // var[coder-1] : current coder object var ptr (ex lfos : var[0] = lfosCodersFreq ; var[1] lfosCoderCr etc )   

                        if(var[coder-1][line]!=cc){                     // update coder value & display changes 
//printf("c=%u var:%u cc:%u\n",coder,var[coder-1][line],cc);    // coders 1-n pour var 0-(n-1)                          
                            var[coder-1][line]=cc;
                            menuLineDsp(text,line,line_len,true,object_type,coder,cc,mode_scope,VAR_CHANGE);  // values updates included 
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