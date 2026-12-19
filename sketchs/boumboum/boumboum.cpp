#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "const.h"
#include "coder.h"
#include "util.h"
#include "std_utils.h"
#include "bb_i2s.h"
#include "frequences.h"
#include "leds.h"
#include "menus.h"
#include "adsr.h"
#include "tests.h"
#include "screen.h"
#include "pictos.h"
#ifndef ST7789
#include "display_esp.h"
#endif

#ifdef ST7789
#include "st7789.h"
#endif

const char* version=VERSION;
uint8_t currVoice=0;

extern const uint8_t seqModePict[SEQ_PICTOS_NB][SEQ_PICTOS_BYTES];

extern volatile bool codersSw[];                   // coder it handler scans all physical coders
extern volatile bool codersTB[CODER_NB];

// RULE: the coder interrupt reads and writes the CODER_NB physical coders whatever the menu displayed:
// every table given to coderSetup() (current values and maxima) must have CODER_NB elements ; the maximum of an unused coder is 0

#define MENU0_CODER_NB 1
volatile int16_t menu0Coders[CODER_NB]={0};         // [0] curr input nb
uint16_t menu0MaxCoders[CODER_NB]={MENU0_NB-1};
uint16_t* menu0Var[CODER_NB];                           // every element nullptr, except the general level coders (set by coders_for_menu)

extern const char menu0_names[][MENU_NAME_LEN];

// xxxx noms des objets (vces,lfos,adsr)
// yyyy noms des fonctions attribuées aux coders pour un objet
// xxxxVar[CODER_NB] sont les pointeurs sur le tableau des valeurs des coders de chaque type d'objet dans coders_for_menu
// essentiellement utilisé pour permettre un peu de paramétrage dans coders_for_menu
// les tableaux des valeurs de coders sont de la forme xxxxCodersyyyy[nbre maxi d'objets] 
// voir les commentaires de coders_for_menu

#define VCE_VAR_F_NB (1+5)                              // voices frequencies menu
volatile int16_t menuVcesCodersF[CODER_NB];             // [0] curr input nb ; [1] freq ; [2] rc ; [3] freq att ; [4] rc att ; [5] gain coder
uint16_t menuMaxVcesCodersF[CODER_NB]={MAX_VOICES-1,VCES_MAX_FREQ_CODERS,MAXCODER_RC,MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,LEVEL_STEPS-1,0};
uint16_t* vcesVarF[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define VCE_VAR_M_NB (1+2*VCES_OUTPUTS_NB)              // voices ampl menu : 6 waves, a level and an attenuator each
volatile int16_t menuVcesCodersM[CODER_NB];             // [0] curr input nb ; [1] sin ; [2] sin att ; [3] tri ; [4] tri att etc (saw,sqr,wh,pnk) ; [13] [14] general level
uint16_t menuMaxVcesCodersM[CODER_NB]={MAX_VOICES-1,
                                    WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,
                                    WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,
                                    WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL};
uint16_t* vcesVarM[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr 
static_assert(2*VCES_OUTPUTS_NB < GLCODERATT, "the coders of the voices ampl menu must not reach the general level coders");

#define VCE_VAR_E_NB (1+6)                              // voices effects menu : echo + echo att + revb + revb att + gen + gen att
volatile int16_t menuVcesCodersE[CODER_NB];             // [0] curr input nb ; [1] echo ; [2] echo_att ; [3] revb ; [4] revbAtt ; [5] gen ; [6] gen_att
uint16_t menuMaxVcesCodersE[CODER_NB]={MAX_VOICES-1,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL};
uint16_t* vcesVarE[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr

#define VCE_VAR_FI_NB (1+5)                             // voices filter menu
volatile int16_t menuVcesCodersFi[CODER_NB];            // [0] curr input nb ; [1] freq ; [2] freq att ; [3] inp att ; [4] res ; [5] res att
uint16_t menuMaxVcesCodersFi[CODER_NB]={MAX_VOICES-1,VCES_MAX_FREQ_CODERS,MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,MAX_CODER_VAL,MAX_ATT_CODER_VAL,0,0};
uint16_t* vcesVarFi[CODER_NB];                          // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define LFO_VAR_NB (1+4)
volatile int16_t menuLfosCoders[CODER_NB];              // [0] curr input nb ; [1] freq ; [2] cr ; [3] att freq ; [4] att cr
uint16_t menuMaxLfosCoders[CODER_NB]={MAX_LFO-1,LFOS_MAX_FREQ_CODERS,MAXCODER_RC,MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,0,0,0};
uint16_t* lfosVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr                

#define ADSR_VAR_NB (1+16)
volatile int16_t menuAdsrCoders[CODER_NB];              // [0] curr input nb ; [1..4] A, D, S, R ; [5..8] their attenuators ; [9..12] shape, creux of D, R ; [13..14] general level ; [15..16] shape, creux of A ; [17] sustain level
uint16_t menuMaxAdsrCoders[CODER_NB]={MAX_ADSR-1,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,
    MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,MAX_ATT_CODER_VAL,
    ADSR_SHAPES_NB-1,ADSR_CREUX_CODER_MAX,ADSR_SHAPES_NB-1,ADSR_CREUX_CODER_MAX,
    0,0,                                                // general level: set by coders_for_menu
    ADSR_SHAPES_NB-1,ADSR_CREUX_CODER_MAX,ADSR_MAX_LEVEL_CODERS};
uint16_t* adsrVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define LFM_VAR_NB (1+4)                         
volatile int16_t menuLfmCoders[CODER_NB];               // [0] curr input nb ; [1] inp0 ; [2] inp0 att ; [3] inp1 ; [4] inp1 att
uint16_t menuMaxLfmCoders[CODER_NB]={MAX_LFM-1,MAX_CODER_VAL,MAX_ATT_CODER_VAL,MAX_CODER_VAL,MAX_ATT_CODER_VAL,MAX_CODER_VAL,MAX_ATT_CODER_VAL,MAX_CODER_VAL,MAX_ATT_CODER_VAL};
uint16_t* lfmVar[CODER_NB];                             // inits dans menu.cpp ; les éléments inutilisés sont nullptr

#define ECH_VAR_NB (1+6)
volatile int16_t menuEchoCoders[CODER_NB];              // [0] curr input nb ; [1] dur ; [2] dur ret ; [3] inj ; [4] inj ret ; [5] ret ; [6] att ret
uint16_t menuMaxEchoCoders[CODER_NB]={MAX_ECHO-1,DUR_ECH_NB-1,MAX_ATT_CODER_VAL,ECHO_INJ_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,0};
uint16_t* echoVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define REVB_VAR_NB (1+6)
volatile int16_t menuRevbCoders[CODER_NB];              // [0] curr input nb ; [1] dur ; [2] dur ret ; [3] inj ; [4] inj ret ; [5] ret ; [6] att ret
uint16_t menuMaxRevbCoders[CODER_NB]={MAX_REV-1,DUR_ECH_NB-1,MAX_ATT_CODER_VAL,REVB_SHI_STEPS-1,MAX_ATT_CODER_VAL,WAVE_LEVEL_STEPS-1,MAX_ATT_CODER_VAL,0};
uint16_t* revbVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define SEQ_VAR_NB (1+4)                                // sequencers menu (line = sequencer)
volatile int16_t menuSeqCoders[CODER_NB];               // [0] sequencer ; [1] level ; [2] level att ; [15] mode (its switch, SUB_MENU_SWITCH: channel menu) ; [16] steps number ; [13] [14] general level
uint16_t menuMaxSeqCoders[CODER_NB]={MAX_SEQ-1,MAX_CODER_VAL,MAX_ATT_CODER_VAL,0,0,0,0,0,0,0,0,0,0,0,0,SEQ_MODES_NB-1,SEQ_STEP_NB,0};
uint16_t* seqVar[CODER_NB];                             // inits dans menu.cpp ; les éléments inutilisés sont nullptr

#define CHAN_VAR_NB (1+SEQ_SEG_STEPS+1)                 // channel menu of a sequencer (line = channel)
volatile int16_t menuChanCoders[CODER_NB];              // [0] channel ; [1]-[8] levels of the steps of the current segment (their switches: gates) ; [15] segment ; [13] [14] general level
uint16_t menuMaxChanCoders[CODER_NB]={SEQ_CHANNEL_NB-1,
                                    MAX_CODER_VAL,MAX_CODER_VAL,MAX_CODER_VAL,MAX_CODER_VAL,
                                    MAX_CODER_VAL,MAX_CODER_VAL,MAX_CODER_VAL,MAX_CODER_VAL,
                                    0,0,0,0,0,0,SEQ_STEP_NB/SEQ_SEG_STEPS-1,0,0};
uint16_t* chanVar[CODER_NB];

#define MM_VAR_NB (1+3)                                 // mapping menu (line MM_IN_LINE: input, line MM_OUT_LINE: output)
volatile int16_t menuMappingCoders[CODER_NB];           // [0] line ; [MM_OBJ_CODER] type ; [MM_NUMOBJ_CODER] object ; [MM_NUMIO_CODER] input or output ; [13] [14] general level
uint16_t menuMaxMappingCoders[CODER_NB]={MM_LINES-1};   // the maxima of the 3 field coders depend on the line and on the type: set by menuLineDsp (menus.cpp)
uint16_t* mappingVar[CODER_NB];                         // inits dans menu.cpp ; les éléments inutilisés sont nullptr

int main() {

    stdio_init_all();
    sleep_ms(2000);
    printf("\n+boumboum %s\n",version);

    print_memory_report();

if (watchdog_caused_reboot()) {
    printf("RESET = WATCHDOG\n\n");
} else {
    printf("RESET = NORMAL\n\n");
}
    setup();
  
/*for (int i = 0; i < SEQ_PICTOS_NB; i++) { 
    lnk_icon_load(10 + i, SEQ_PICTOS_SIZE_W, SEQ_PICTOS_SIZE_H, seqModePict[i]); 
    lnk_icon_at(10 + i, 10, (SEQ_PICTOS_SIZE_H+4)*i);
}
while(1){}*/

    //cablage();

    menus_init();
    coderSetup(menu0Coders,codersSw,codersTB,menu0MaxCoders,MENU_NAME_LEN);
    testSetup();
    //test_ws();
    //testVoiceInit(3,0);

    i2s_start(true);                            // launch sound output
    muteLedUpdate();                            // mute LED: green

    //while(1){fillVoices();ws_show_3(30);};
    
    uint8_t menu=1;
   
    while(1){

        menu=coders_for_menu("boumboum ",(const char*)menu0_names,MENU0_NB,MENU_NAME_LEN,MENU0____,menu0Coders,codersSw,codersTB,menu0MaxCoders,menu0Var,0,MENU0_CODER_NB,menu,0);

        switch(menu){
            case VOICES_FR: coders_for_menu("V",(const char*)nullptr,MAX_VOICES,0,VOICES_FR,menuVcesCodersF,codersSw,codersTB,menuMaxVcesCodersF,vcesVarF,VCE_VAR_F_NB,CODER_NB,0,0);break;
            case VOICES_AM: coders_for_menu("V_AMP",(const char*)nullptr,MAX_VOICES,0,VOICES_AM,menuVcesCodersM,codersSw,codersTB,menuMaxVcesCodersM,vcesVarM,VCE_VAR_M_NB,CODER_NB,0,0);break;
            case VOICES_FI: coders_for_menu("V_FI",(const char*)nullptr,MAX_VOICES,0,VOICES_FI,menuVcesCodersFi,codersSw,codersTB,menuMaxVcesCodersFi,vcesVarFi,VCE_VAR_FI_NB,CODER_NB,0,0);break;
            case VOICES_EF: coders_for_menu("V_EFF",(const char*)nullptr,MAX_VOICES,0,VOICES_EF,menuVcesCodersE,codersSw,codersTB,menuMaxVcesCodersE,vcesVarE,VCE_VAR_E_NB,CODER_NB,0,0);break;
            //case WAVES_AMP: coders_for_wavesAmpl(currVoice);break;
            //case GEN_AMPL_: coders_for_genAmpl(currVoice);break;
            case LFOS_____: coders_for_menu("L",(const char*)nullptr,MAX_LFO,0,LFOS_____,menuLfosCoders,codersSw,codersTB,menuMaxLfosCoders,lfosVar,LFO_VAR_NB,CODER_NB,0,0);break;
            case ADSRL____: coders_for_menu("ADSR:",(const char*)nullptr,MAX_ADSR,0,ADSRL____,menuAdsrCoders,codersSw,codersTB,menuMaxAdsrCoders,adsrVar,ADSR_VAR_NB,CODER_NB,0,0);break;
            case LMUX_____: coders_for_menu("LM",(const char*)nullptr,MAX_LFM,0,LMUX_____,menuLfmCoders,codersSw,codersTB,menuMaxLfmCoders,lfmVar,LFM_VAR_NB,CODER_NB,0,0);break;            
            case ECHOs____: coders_for_menu("ECHOs",(const char*)nullptr,MAX_ECHO,0,ECHOs____,menuEchoCoders,codersSw,codersTB,menuMaxEchoCoders,echoVar,ECH_VAR_NB,CODER_NB,0,0);break;            
            case REVERb___: coders_for_menu("REVERb",(const char*)nullptr,MAX_REV,0,REVERb___,menuRevbCoders,codersSw,codersTB,menuMaxRevbCoders,revbVar,REVB_VAR_NB,CODER_NB,0,0);break;             
            case SEQ______: coders_for_menu("SEQ",(const char*)nullptr,MAX_SEQ,0,SEQ______,menuSeqCoders,codersSw,codersTB,menuMaxSeqCoders,seqVar,SEQ_VAR_NB,CODER_NB,0,0);break;
            case MAPPING__: coders_for_mapping();break;
            case MAPPING_2: coders_for_menu("Mapping",(const char*)nullptr,MM_LINES,0,MAPPING_2,menuMappingCoders,codersSw,codersTB,menuMaxMappingCoders,mappingVar,MM_VAR_NB,CODER_NB,MM_IN_LINE,0);break;     // opens on the input line

            default:break;
        }
    }
}
