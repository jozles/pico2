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

extern const char menu0_names[][MENU_NAME_LEN];

// xxxx noms des objets (vces,lfos,adsr)
// yyyy noms des fonctions attribuées aux coders pour un objet
// xxxxVar[CODER_NB] sont les pointeurs sur le tableau des valeurs des coders de chaque type d'objet dans coders_for_menu
// essentiellement utilisé pour permettre un peu de paramétrage dans coders_for_menu
// les tableaux des valeurs de coders sont de la forme xxxxCodersyyyy[nbre maxi d'objets] 
// voir les commentaires de coders_for_menu

#define VCE_VAR_F_NB (1+5)                              // voices frequencies menu
volatile int16_t menuVcesCodersF[CODER_NB];             // [0] curr input nb ; [1] freq ; [2] rc ; [3] freq att ; [4] rc att ; [5] gain coder
uint16_t menuMaxVcesCodersF[CODER_NB]={MAX_VOICES-1,VCES_MAX_FREQ_CODERS,MAXCODER_RC,MAX_CTL_ATT,MAX_CTL_ATT,MAX_16B_LINEAR_VALUE-1,0};
uint16_t* vcesVarF[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define VCE_VAR_M_NB (1+6)                              // voices ampl menu : 6 waves
volatile int16_t menuVcesCodersM[CODER_NB];             // [0] curr input nb ; [1] sin ; [2] tri etc (saw,sqr,wh,pnk)
uint16_t menuMaxVcesCodersM[CODER_NB]={MAX_VOICES-1,WAVE_LEVEL_STEPS-1,WAVE_LEVEL_STEPS-1,WAVE_LEVEL_STEPS-1,WAVE_LEVEL_STEPS-1,WAVE_LEVEL_STEPS-1,WAVE_LEVEL_STEPS-1};
uint16_t* vcesVarM[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define VCE_VAR_E_NB (1+6)                              // voices effects menu : echo + echo att + revb + revb att + gen + gen att
volatile int16_t menuVcesCodersE[CODER_NB];             // [0] curr input nb ; [1] echo ; [2] echo_att ; [3] revb ; [4] revbAtt ; [5] gen ; [6] gen_att
uint16_t menuMaxVcesCodersE[CODER_NB]={MAX_VOICES-1,WAVE_LEVEL_STEPS-1,MAX_CTL_ATT,WAVE_LEVEL_STEPS-1,MAX_CTL_ATT,WAVE_LEVEL_STEPS-1,MAX_CTL_ATT};
uint16_t* vcesVarE[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr

#define VCE_VAR_T_NB (1+6)                              // voices attenuators menu
volatile int16_t menuVcesCodersT[CODER_NB];             // [0] curr input nb ; [1] sin att ; [2] tri att etc (saw,sqr,wh,pnk)
uint16_t menuMaxVcesCodersT[CODER_NB]={MAX_VOICES-1,MAX_CTL_ATT,MAX_CTL_ATT,MAX_CTL_ATT,MAX_CTL_ATT,MAX_CTL_ATT,MAX_CTL_ATT,MAX_CTL_ATT};
uint16_t* vcesVarT[CODER_NB];                           // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define VCE_VAR_FI_NB (1+5)                             // voices filter menu
volatile int16_t menuVcesCodersFi[CODER_NB];            // [0] curr input nb ; [1] freq ; [2] freq att ; [3] inp att ; [4] res ; [5] res att
uint16_t menuMaxVcesCodersFi[CODER_NB]={MAX_VOICES-1,VCES_MAX_FREQ_CODERS,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,0,0};
uint16_t* vcesVarFi[CODER_NB];                          // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define LFO_VAR_NB (1+4)
volatile int16_t menuLfosCoders[CODER_NB];              // [0] curr input nb ; [1] freq ; [2] cr ; [3] att freq ; [4] att cr
uint16_t menuMaxLfosCoders[CODER_NB]={MAX_LFO-1,LFOS_MAX_FREQ_CODERS,MAXCODER_RC,MAX_CTL_ATT,MAX_CTL_ATT,0,0,0};
uint16_t* lfosVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr                

#define ADSR_VAR_NB (1+5)
volatile int16_t menuAdsrCoders[CODER_NB];              // [0] curr input nb ; [1] Att ; [2] Dec ; [3] Sus ; [4] Rel ; [5] Lev
uint16_t menuMaxAdsrCoders[CODER_NB]={MAX_ADSR-1,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,ADSR_MAX_TIME_CODERS,ADSR_MAX_LEVEL_CODERS,0,0};
uint16_t* adsrVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define LFM_VAR_NB (1+4)                         
volatile int16_t menuLfmCoders[CODER_NB];               // [0] curr input nb ; [1] inp0 ; [2] inp0 att ; [3] inp1 ; [4] inp1 att
uint16_t menuMaxLfmCoders[CODER_NB]={MAX_LFM-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1,MAX_CTL_ATT-1};
uint16_t* lfmVar[CODER_NB];                             // inits dans menu.cpp ; les éléments inutilisés sont nullptr

#define ECH_VAR_NB (1+6)
volatile int16_t menuEchoCoders[CODER_NB];              // [0] curr input nb ; [1] dur ; [2] dur ret ; [3] inj ; [4] inj ret ; [5] ret ; [6] att ret
uint16_t menuMaxEchoCoders[CODER_NB]={MAX_ECHO-1,DUR_ECH_NB-1,MAX_CTL_ATT,ECHO_INJ_STEPS-1,MAX_CTL_ATT,WAVE_LEVEL_STEPS-1,MAX_CTL_ATT-1,0};
uint16_t* echoVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define REVB_VAR_NB (1+6)
volatile int16_t menuRevbCoders[CODER_NB];              // [0] curr input nb ; [1] dur ; [2] dur ret ; [3] inj ; [4] inj ret ; [5] ret ; [6] att ret
uint16_t menuMaxRevbCoders[CODER_NB]={MAX_REV-1,DUR_ECH_NB-1,MAX_CTL_ATT,REVB_SHI_STEPS-1,MAX_CTL_ATT,WAVE_LEVEL_STEPS-1,MAX_CTL_ATT-1,0};
uint16_t* revbVar[CODER_NB];                            // inits dans menu.cpp ; les éléments inutilisés sont nullptr 

#define SEQ_VAR_NB (1+5+12)
volatile int16_t menuSeqCoders[CODER_NB];               // [0] curr input nb ; [13] GLevAtt ; [14] GLev ; [15] config ; [16] chanNb ; [17] stepNb
uint16_t menuMaxSeqCoders[CODER_NB]={MAX_SEQ-1,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    MAX_CTL_ATT-1,MAX_CTL_ATT-1,SEQ_MODES_NB-1,SEQ_CHANNEL_NB,SEQ_STEP_NB};
uint16_t* seqVar[CODER_NB];

#define CHAN_VAR_NB (1+4+12)
volatile int16_t menuChanCoders[CODER_NB];               // [0] curr input nb ; [13] GLevAtt ; [14] GLev ; [15] config ; [16] stepsNb ; [1]-[12] stepLev
uint16_t menuMaxChanCoders[CODER_NB]={MAX_SEQ-1,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,SEQ_MAX_LEVEL_CODERS,
                                    MAX_CTL_ATT-1,MAX_CTL_ATT-1};
uint16_t* chanVar[CODER_NB];

uint8_t recurs_menu(const char* t,const char* menu,uint8_t nb,uint8_t len,uint8_t type,volatile int16_t *menuCoders,volatile bool* codersSw,volatile bool* codersTb,uint16_t* menuMaxCoders,uint16_t** var,uint8_t varNb,uint8_t coderNb,uint8_t line0,uint8_t item){
    while (item>=0){
        coders_for_menu(t,(const char*)nullptr,nb,0,type,menuCoders,codersSw,codersTB,menuMaxCoders,var,varNb,coderNb,line0,item);
    }
    return item*=-1;
}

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
    
    uint8_t menu=1;
    int8_t seq_chan_num=0;
    int8_t seq_num=0;
   
    while(1){

        menu=coders_for_menu("boumboum ",(const char*)menu0_names,MENU0_NB,MENU_NAME_LEN,MENU0____,menu0Coders,codersSw,codersTB,menu0MaxCoders,nullptr,0,MENU0_CODER_NB,menu,0);

        switch(menu){
            case VOICES_FR: coders_for_menu("V",(const char*)nullptr,MAX_VOICES,0,VOICES_FR,menuVcesCodersF,codersSw,codersTB,menuMaxVcesCodersF,vcesVarF,VCE_VAR_F_NB,CODER_NB,0,0);break;
            case VOICES_AM: coders_for_menu("V_AMP",(const char*)nullptr,MAX_VOICES,0,VOICES_AM,menuVcesCodersM,codersSw,codersTB,menuMaxVcesCodersM,vcesVarM,VCE_VAR_M_NB,CODER_NB,0,0);break;
            case VOICES_AT: coders_for_menu("V_ATT",(const char*)nullptr,MAX_VOICES,0,VOICES_AT,menuVcesCodersT,codersSw,codersTB,menuMaxVcesCodersT,vcesVarT,VCE_VAR_T_NB,CODER_NB,0,0);break;
            case VOICES_FI: coders_for_menu("V_FI",(const char*)nullptr,MAX_VOICES,0,VOICES_FI,menuVcesCodersFi,codersSw,codersTB,menuMaxVcesCodersFi,vcesVarFi,VCE_VAR_FI_NB,CODER_NB,0,0);break;
            case VOICES_EF: coders_for_menu("V_EFF",(const char*)nullptr,MAX_VOICES,0,VOICES_EF,menuVcesCodersE,codersSw,codersTB,menuMaxVcesCodersE,vcesVarE,VCE_VAR_E_NB,CODER_NB,0,0);break;
            //case WAVES_AMP: coders_for_wavesAmpl(currVoice);break;
            //case GEN_AMPL_: coders_for_genAmpl(currVoice);break;
            case LFOS_____: coders_for_menu("L",(const char*)nullptr,MAX_LFO,0,LFOS_____,menuLfosCoders,codersSw,codersTB,menuMaxLfosCoders,lfosVar,LFO_VAR_NB,CODER_NB,0,0);break;
            case ADSRL____: coders_for_menu("ADSR:",(const char*)nullptr,MAX_ADSR,0,ADSRL____,menuAdsrCoders,codersSw,codersTB,menuMaxAdsrCoders,adsrVar,ADSR_VAR_NB,CODER_NB,0,0);break;
            case LMUX_____: coders_for_menu("LM",(const char*)nullptr,MAX_LFM,0,LMUX_____,menuLfmCoders,codersSw,codersTB,menuMaxLfmCoders,lfmVar,LFM_VAR_NB,CODER_NB,0,0);break;            
            case ECHOs____: coders_for_menu("ECHOs",(const char*)nullptr,MAX_ECHO,0,ECHOs____,menuEchoCoders,codersSw,codersTB,menuMaxEchoCoders,echoVar,ECH_VAR_NB,CODER_NB,0,0);break;            
            case REVERb___: coders_for_menu("REVERb",(const char*)nullptr,MAX_REV,0,REVERb___,menuRevbCoders,codersSw,codersTB,menuMaxRevbCoders,revbVar,REVB_VAR_NB,CODER_NB,0,0);break;             
            //case SEQ______: coders_for_sequencer(menuSeqCoders,codersSw,codersTB,menuMaxSeqCoders,seqVar,SEQ_VAR_NB);break;
            case SEQ______: {
                            recurs_menu("SEQUENCER",(const char*)nullptr,MAX_SEQ,0,SEQ______,menuSeqCoders,codersSw,codersTB,menuMaxSeqCoders,seqVar,SEQ_VAR_NB,CODER_NB,0,seq_num);
                            }
                            break;
            case MAPPING__: coders_for_mapping();break;

            default:break;
        }
    }
}
