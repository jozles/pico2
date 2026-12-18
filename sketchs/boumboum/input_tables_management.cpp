#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "const.h"
#include "frequences.h"
#include "miscControls.h"
#include "adsr.h"
#include "sequencer.h"
#include "input_tables_management.h"
#include "sound_level_management.h"
#include "util.h"
#include "std_utils.h"

#include "hardware/sync.h"
#ifdef TEST_SEQ
#include "tests.h"
#endif

extern int16_t   seq_ctl_input_id[][SEQ_INPUTS_NB];
extern int16_t   seq_ctl_output_id[MAX_SEQ][SEQ_OUTPUTS_NB];
extern uint8_t   seqStatus[MAX_SEQ];

extern uint8_t   adsrStatus[MAX_ADSR];
extern uint32_t  adsrCurrEch[MAX_ADSR];
extern int16_t   adsr_ctl_input_id[][ADSR_INPUTS_NB];
extern int16_t   adsr_ctl_output_id[][ADSR_OUTPUTS_NB];

extern int16_t   tbut_ctl_output_id[][TBUT_OUTPUTS_NB];

extern Voice voices[MAX_VOICES];

extern float     lfosFrequency[MAX_LFO]; 
extern uint16_t  lfosCodersFreq[MAX_LFO];
extern uint16_t  lfosCodersFreqAtt[MAX_LFO];
extern int16_t   lfo_ctl_input_id[][LFO_INPUTS_NB];
extern int16_t   lfo_ctl_output_id[][LFO_OUTPUTS_NB];
extern int16_t   lfosOutputsValues[MAX_LFO][LFO_OUTPUTS_NB]; 

extern uint16_t  lfmCoder[LFM_INPUTS_NB][MAX_LFM];
extern uint16_t  lfmCoderAtt[LFM_INPUTS_NB][MAX_LFM];
extern int16_t   lfm_ctl_input_id[LFM_INPUTS_NB][MAX_LFM];
extern int16_t   lfm_ctl_output_id[LFM_OUTPUTS_NB][MAX_LFM];
extern int16_t   intermediateOutputValues[MAX_LFM];
extern int32_t   lfmGenAttValue[MAX_LFM];
extern int16_t   lfmOutputValues[MAX_LFM];
extern uint8_t   lfmInputType[LFM_INPUTS_NB][MAX_LFM];

extern int16_t   rev_ctl_input_id[REVB_INPUTS_NB][MAX_REV];
extern int16_t   echo_ctl_input_id[ECHO_INPUTS_NB][MAX_ECHO];


/* ************            objets           ************ */

// les objets de l'application sont des boites munies d'entrées et de sorties (explications détaillées : ctl_values.h)
//
// il y a 2 types d'entrées : 
//      les signaux de controle
//      les signaux audio 
// chaque entrée a un coder de valeur manuelle (coder de base) + 1 coder d'atténuation pour la valeur "externe" (la sortie d'un autre objet)
// certains paramètres d'objets n'ont pas d'entrée externe donc juste un coder
// le nombre maxi d'entrées est fixe pour chaque type d'objet
// Donc, pour chaque entrée d'objet, il y a : valeur du coder de base, valeur du coder d'atténuation, valeur de l'entrée (ctl_input_val)
// (la "normalisation" par entrée est abandonnée : la mise à l'échelle se fait par le décalage d'entrée de chaque fonction setxxxxyyyy, via ctlCombine)
//
// Dynamique :
//      Lorsque quelque chose change, l'effet doit être reporté sur tout ce qui est concerné
//      Le changement d'un coder de base peut ne concerner que la caractéristique concernée (level des adsr), ou nécessiter un recalcul de l'entrée (freq de voice), ou nécessiter un recalcul global de la sortie (lfm)
//      Le changement d'un coder (base ou atténuation) ou d'une valeur d'entrée nécessite au moins le recalcul de l'entrée, 
//          et si c'est un objet de controle, la mise à jour de la sortie et de toutes les entrées chainées
//
// deux fonctions par paramètre d'objet (modèle : setVoiceFilter, setVoiceFreqCoders/setVoiceFrequency) :
//      setxxxxyyyyCoders(objet, coders...) range les coders dans les variables de l'objet (interruptions masquées) puis appelle setxxxxyyyy ;
//          elle est appelée dans les inits et dans les menus (menuLineDsp)
//      setxxxxyyyy(objet...) calcule seulement, à partir des coders rangés et de la valeur rangée de l'entrée ;
//          elle est appelée aussi par update_inputs quand la valeur d'une entrée change ; si une sortie de l'objet change, elle appelle update_inputs
// la mise à jour des entrées chainées sur une sortie se fait avec la fonction update_inputs(id,valeur) qui parcourt la chaine des id
// ainsi les paramètres utilisés dans la production des voices sont tenus à jour en temps réel (ils sont lus à chaque début de remplissage de buffer de son)
//
// Calcul standard d'une entrée : ctlCombine(coder, att, entrée, décalage, mini, maxi) = coder + ((entrée >> décalage) × att) >> MAX_ATT_CODER_SHIFT,
//      borné à [mini, maxi] (seul le résultat final est borné)
//      coder d'atténuation : 0..MAX_ATT_CODER_VAL (256 = l'entrée passe entière)
//      coder de base standard : 0..MAX_CODER_VAL (255), utilisé décalé de CODER_BASE_SHIFT (même échelle 16 bits que l'entrée atténuée)
//      décalage d'entrée d'une grandeur en pas : 15 - log2(nombre de pas) (ex. durées des adsr : 128 pas, décalage 8)
// Cas des fréquences et durées
//      le coder et l'entrée sont linéaires (fréquences : 768 pas par octave, décalage d'entrée 3) ; la somme est convertie à la fin de setxxxxyyyy
//      en un pas de lecture de table (vitesse de lecture), table lue dans le handler de l'objet (lfosHandler, adsrHandler, fillVoices etc) à sa propre fréquence d'échantillonnage
// Cas des amplitudes
//      le coder est d'abord converti en position (coder << LEVEL_POS_SHIFT), l'entrée atténuée s'y ajoute (décalage 0), puis levelLaw donne l'amplitude Q16 (lois LAW_VOL, LAW_FX)
//
// il y a 2 types de sorties :
//      les signaux audio
//          les signaux audios sont sommés voix par voix par fillVoices ; chaque onde et bruit a une entrée d'amplitude
//      les contrôles
//          les contrôles sont des sorties en 16 bits signés (lfos, adsr, lfm, touch buttons, séquenceurs) :
//              bipolaire -0x7fff..0x7fff, unipolaire 0..0x7fff, gate 0 ou 0x7fff (déclenchement au passage du seuil ctl_input_tlev)
//          la sortie arrive brute à l'entrée : c'est la fonction setxxxxyyyy de l'objet récepteur qui la recadre (décalage) et l'atténue
//          le nombre maxi de sorties est fixe pour chaque type d'objet
// 
// les variables décrivant les objets sont réparties entre
//      les objets (jeu de tables indicées sur le numéro d'objet)
//      les entrées de controle (jeu de tables indicées sur le numéro d'entrée)
//      les sorties de controle (jeu de tables indicées sur le numéro de sortie)
// le "cablage" entre entrées et sorties se fait au moyen de ces tables (voir description ci-après)
// 
// la production des valeurs de sortie de chaque objet est cadencée par l'interruption à 1 kHz (lfos, adsr...)
// 
// objets :
//      voices  =   oscillateurs à fréquences audio fournissant sinus, triangle, dent de scie, carré,
//                  l'ensemble à rapport cyclique réglable, bruit blanc et rose ; les 6 signaux mixés, puis filtre et envois vers l'écho et la réverbération
//      lfos    =   oscillateurs basses fréquences fournissant sinus, triangle, dent de scie, carré
//                  l'ensemble à rapport cyclique réglable
//      touch b =   touches du pupitre de commande (gate 0x7fff tant que la touche est touchée)
//      shapers =   séquences à 4 étapes (adsr) + niveau de sustain ; déclenchement selon trig et tlev 
//      lfm     =   mélangeurs de controles (entrée 0 = gain général, entrées 1-3 mélangées ; un coder de base et un atténuateur par entrée)
//      séquenceurs = MAX_SEQ séquenceurs de SEQ_CHANNEL_NB canaux de SEQ_STEP_NB pas ; par canal une sortie de valeur et une sortie de gate ;
//                  entrées : niveau général, start/stop, horloge
//      générateurs d'écho = délai, injection, niveau
//      générateurs de réverbération, durée, brillance, niveau
//
// Ajouter un objet nécessite plusieurs interventions :
//      créer sa description (structure comme voice ou tables comme lfo)
//      l'ajouter à la liste dans objects.def
//      créer les 2 fichiers *names.def pour décrire ses entrées et sorties
//      ajouter pour chaque entrée son type de mise à jour dans update_types.def (le case de update_inputs qui la calcule)
//      ajouter dans const.h
//              son TOTAL_xxx dans les lignes TOTAL_INPUTS_REAL et MAX_OUTPUTS_REAL
//              un paragraphe enum d'entrées et de sorties
//      ajouter ci-après
//              un paragraphe nom des entrées et des sorties 
//              un paragraphe d'init dans init_objects_inputs et init_objects_outputs 
//      ajouter le traitement d'update dans update_inputs
//      ajouter un case dans menuLineDsp (menus.cpp) qui gère la mise à jour des coders, et l'enum de ses coders dans menus.cpp
//      ajouter dans boumboum.cpp sa table de coders, sa table des maxima et sa table var, et son appel de coders_for_menu ; les tables var dans menus_init
//      ajouter dans le fichier qui le reçoit
//              la fonction d'init de ses variables
//              les fonctions setxxxxyyyyCoders et setxxxxyyyy vues plus haut
//              un handler
//      ajouter l'appel de son init dans setup()

/* ************ control inputs and outputs ************* */

// every control input of every object (including the unused inputs)
//    has a unique id which gives access to its parameters (value, source, trigger, name etc)
// every object type has an [object_type]_ctl_input_id table with [object#][input#] elements 
// (the ids of the inputs of every object of this type) ; lfm, echo and reverb use the other order: [input#][object#]
// object inputs are described in files [object_type]_inputs_names.def (ex: lfos_inputs_names.def)
// ex: lfo#3 input#1 has the id lfo_ctl_input_id[3][1], which is the index in the tables ctl_input_xxx[]
// or: lfo_ctl_input_id[3][LCR_]
// table ctl_input_id_chain[] links the inputs connected to the same output, for a fast update of all of them

int16_t ctl_input_val[TOTAL_INPUTS_ID_REAL];                       // current value of every input
int16_t ctl_input_prev_val[TOTAL_INPUTS_ID_REAL];                  // previous value of every input: detects the crossing of the trigger level
int16_t ctl_input_srce[TOTAL_INPUTS_ID_REAL];                      // source of every input: the output connected to it (used to disconnect it)
//uint8_t ctl_input_norm[TOTAL_INPUTS_ID_REAL]];                      // abandoned: the scaling is done by the input shift of every setxxxxyyyy (left here on purpose)
int16_t ctl_input_shft[TOTAL_INPUTS_ID_REAL];                      // shift type of every input (0 no shift ; 1 +0x8000): set by the mapping menu, not used by update_inputs yet
uint8_t ctl_input_trig[TOTAL_INPUTS_ID_REAL];                      // trigger mode of every input (Inputs_trig_modes: none, up, down, both)
int16_t ctl_input_tlev[TOTAL_INPUTS_ID_REAL];                      // trigger level of every input
char    ctl_input_name[TOTAL_INPUTS_ID_REAL][IN_OUT_NAME_LEN];     // name of every input
uint8_t ctl_input_update_type[TOTAL_INPUTS_ID_REAL];               // update type of every input (Update_types, update_types.def): the case of update_inputs that computes it
uint8_t ctl_input_object[TOTAL_INPUTS_ID_REAL];                    // number of the object of every input

int16_t ctl_input_id_chain[TOTAL_INPUTS_ID_REAL];                  // next input connected to the same output (NO_LINK if none)

// pour retrouver les id de toute input ou output, l'init d'icelles charge le numéro du premier id de chaque object

int16_t objects_first_input_id[OBJECT_TYPES_NB];
int16_t objects_first_output_id[OBJECT_TYPES_NB];

// every control output of every object has a unique id which gives access to the name of the output and to the chain of the inputs connected to it
// every object type has an [object_type]_ctl_output_id table with [object#][output#] elements (lfm: [output#][object#])
// (the ids of the outputs of every object of this type)
// object outputs are described in files [object_type]_outputs_names.def (ex: lfos_outputs_names.def)
// ex: lfo#2 output#3 has the id lfo_ctl_output_id[2][3], which is the index in the tables ctl_output_xxx[] 
// or: lfo_ctl_output_id[2][LSAW]
// table ctl_output_id_chain[] (one element per output) holds the first input connected to the output (NO_LINK if none) ;
// the next ones follow through ctl_input_id_chain[]

/* ************** fichiers *.def des enum *************** */

// les objects sont listés dans le fichier objects.def
// chaque objet a une liste de ses entrées (0-n) avec un mnémo associé pour l'utilitaire de cablage [objet]_inputs_names.def
// pareil pour ses sorties [objet]_outputs_names.def
// une autre liste concerne les procédures de mise à jour des valeurs des entrées

char      ctl_output_name[MAX_OUTPUTS_REAL][IN_OUT_NAME_LEN];    // name of every output
int16_t   ctl_output_id_chain[MAX_OUTPUTS_REAL];                 // first input connected to every output (NO_LINK if none)
uint8_t   ctl_output_objects_nb[OBJECT_TYPES_NB];

// ***** objets ***** (extern: names also read by the mapping menu, menus.cpp)

extern const char objects_names[][OBJECTS_NAME_LEN]={         
    #define Z(name,text) text,
    #include "objects.def"   
    #undef Z   
};

// ***** noms des entrées/sorties des objets *****

extern const char lfo_inputs_names[][OBJ_IO_NAME_LEN]={         
    #define X(name,text) text,
    #include "lfos_inputs_names.def"   
    #undef X   
};

extern const char voices_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "vces_inputs_names.def"   
    #undef X   
};

extern const char adsr_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "adsr_inputs_names.def"   
    #undef X   
};

extern const char lfm_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "lfm_inputs_names.def"   
    #undef X   
};

extern const char rev_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "rev_inputs_names.def"   
    #undef X   
};

extern const char echo_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "echo_inputs_names.def"   
    #undef X   
};

extern const char seq_inputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "sequencer_inputs_names.def"
    #undef X
};

extern const char lfo_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "lfos_outputs_names.def"   
    #undef X   
};

extern const char vces_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "vces_outputs_names.def"   
    #undef X   
};

extern const char adsr_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "adsr_outputs_names.def"   
    #undef X   
};

extern const char tbut_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "tbut_outputs_names.def"   
    #undef X   
};

extern const char lfm_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "lfm_outputs_names.def"   
    #undef X   
};

extern const char seq_outputs_names[][OBJ_IO_NAME_LEN]={
    #define X(name,text) text,
    #include "sequencer_outputs_names.def"
    #undef X
};


bool init_objects_outputs(void)
{
    memset(ctl_output_name,'-',MAX_OUTPUTS_REAL*IN_OUT_NAME_LEN);
    int16_t curr_output=1;            // output 0 is null

    objects_first_output_id[LFO______]=curr_output;
    for (uint8_t lfo=0;lfo<MAX_LFO;lfo++)
    {
        for(uint8_t outs=0;outs<LFO_OUTPUTS_NB;outs++)
        {
            if(curr_output>=MAX_OUTPUTS_REAL){                                 // checked before any write: curr_output must be a valid index
                printf("1-curr_output:%i max:%i\n",curr_output,MAX_OUTPUTS_REAL);
                return false;}
            ctl_output_id_chain[curr_output]=NO_LINK;
            lfo_ctl_output_id[lfo][outs]=curr_output;
            if(outs<LFO_OUTPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'L','F','O','S'};
                convIntToString(buf+4,lfo,2);
                memcpy(buf+6,&lfo_outputs_names[outs],OBJ_IO_NAME_LEN-1);
                memcpy(ctl_output_name[curr_output],buf,IN_OUT_NAME_LEN);
            }
            curr_output++;
        }
    }

    objects_first_output_id[ADSR_____]=curr_output;    
    for (uint8_t adsr=0;adsr<MAX_ADSR;adsr++)
    {
        for(uint8_t outs=0;outs<ADSR_OUTPUTS_NB;outs++)
        {        
            if(curr_output>=MAX_OUTPUTS_REAL){                                 // checked before any write: curr_output must be a valid index
                printf("2-curr_output:%i max:%i\n",curr_output,MAX_OUTPUTS_REAL);
                return false;}
            ctl_output_id_chain[curr_output]=NO_LINK;
            adsr_ctl_output_id[adsr][outs]=curr_output;
            if(outs<ADSR_OUTPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'A','D','S','R'};
                convIntToString(buf+4,adsr,2);
                memcpy(buf+6,&adsr_outputs_names[outs],OBJ_IO_NAME_LEN-1);
                memcpy(ctl_output_name[curr_output],buf,IN_OUT_NAME_LEN);
            }       
            curr_output++;
        }        
    }

    objects_first_output_id[TBUTTON__]=curr_output;    
    for (uint8_t tbut=0;tbut<MAX_TBUT;tbut++)
    {
        for(uint8_t outs=0;outs<TBUT_OUTPUTS_NB;outs++)
        {        
            if(curr_output>=MAX_OUTPUTS_REAL){                                 // checked before any write: curr_output must be a valid index
                printf("3-curr_output:%i max:%i\n",curr_output,MAX_OUTPUTS_REAL);
                return false;}
            ctl_output_id_chain[curr_output]=NO_LINK;
            tbut_ctl_output_id[tbut][outs]=curr_output;
            if(outs<TBUT_OUTPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'T','B','U','T'};
                convIntToString(buf+4,tbut,2);
                memcpy(buf+6,&tbut_outputs_names[outs],OBJ_IO_NAME_LEN-1);
                memcpy(ctl_output_name[curr_output],buf,IN_OUT_NAME_LEN);
            }       
            curr_output++;
        }        
    }

    objects_first_output_id[LF_MUX___]=curr_output;    
    for (uint8_t outs=0;outs<LFM_OUTPUTS_NB;outs++)
    {
        for(uint8_t lfm=0;lfm<MAX_LFM;lfm++)
        {        
            if(curr_output>=MAX_OUTPUTS_REAL){                                 // checked before any write: curr_output must be a valid index
                printf("4-curr_output:%i max:%i\n",curr_output,MAX_OUTPUTS_REAL);
                return false;}
            ctl_output_id_chain[curr_output]=NO_LINK;
            lfm_ctl_output_id[outs][lfm]=curr_output;
            if(outs<LFM_OUTPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'L','F','M','_'};
                convIntToString(buf+4,lfm,2);
                memcpy(buf+6,&lfm_outputs_names[outs],OBJ_IO_NAME_LEN-1);
                memcpy(ctl_output_name[curr_output],buf,IN_OUT_NAME_LEN);
            }
            curr_output++;
        }        
    }

    objects_first_output_id[SEQUENCER]=curr_output;
    for (uint16_t outs=0;outs<SEQ_OUTPUTS_NB;outs++)
    {
        // order of the outputs (const.h, SEQ_OUT_xxx): the value of every channel, the gate of every channel, then one output for every other name
        uint8_t name;
        int8_t  chan;
        if(outs<SEQ_CHANNEL_NB)        {name=SEQ_CH_VALUE;chan=(int8_t)outs;}
        else if(outs<2*SEQ_CHANNEL_NB) {name=SEQ_GEN_GATE;chan=(int8_t)(outs-SEQ_CHANNEL_NB);}
        else                           {name=(uint8_t)(SEQ_COUNTER_RESET+outs-2*SEQ_CHANNEL_NB);chan=-1;}

        for(uint8_t seq=0;seq<MAX_SEQ;seq++)
        {        
            if(curr_output>=MAX_OUTPUTS_REAL){                                 // checked before any write: curr_output must be a valid index
                printf("5-curr_output:%i max:%i\n",curr_output,MAX_OUTPUTS_REAL);
                return false;}
            ctl_output_id_chain[curr_output]=NO_LINK;
            seq_ctl_output_id[seq][outs]=curr_output;
            char buf[IN_OUT_NAME_LEN]={'S','E','Q'};                // "SEQ" + sequencer + name (4 characters) + channel: SEQ0SCHV2 ; without a channel: SEQ0SCNT
            buf[3]=(char)('0'+seq);
            memcpy(buf+4,&seq_outputs_names[name],OBJ_IO_NAME_LEN-1);
            if(chan>=0){buf[8]=(char)('0'+chan);}
            memcpy(ctl_output_name[curr_output],buf,IN_OUT_NAME_LEN);
            curr_output++;
        }        
    }


// ajouter ici d'autres générateurs lents (kbd etc) ; les voices n'ont pas de sorties de contrôle

    printf("init_objects_outputs(%u)\n",curr_output-1);

    return true;
}

uint8_t init_objects_inputs(void)
{
    uint8_t inputNum=3;
    uint8_t objName=3;
    uint8_t objNum=2;
    uint8_t objOutType=3;
    uint8_t lenInpName=objName+objNum+objOutType;

    memset(ctl_input_name,0x00,sizeof(ctl_input_name));
    memset(ctl_input_srce,0x00,sizeof(ctl_input_srce));
    memset(ctl_input_shft,0x00,sizeof(ctl_input_shft));
    memset(ctl_input_trig,0x00,sizeof(ctl_input_trig));
    //memset(ctl_input_tlev,0x00,sizeof(ctl_input_tlev));
    
    for (uint16_t i=0;i<TOTAL_INPUTS_ID_REAL;i++){
        ctl_input_id_chain[i]=NO_LINK;
        ctl_input_val[i]=0;
        ctl_input_tlev[i]=1;
    }

    memset(ctl_input_name[0],'-',objName);
    int16_t curr_input=1;

    objects_first_input_id[LFO______]=curr_input;
    for (uint8_t lfo=0;lfo<MAX_LFO;lfo++)
    {
        for(uint8_t ins=0;ins<LFO_INPUTS_NB;ins++)
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){return 1;}             // checked before any write: curr_input must be a valid index
            lfo_ctl_input_id[lfo][ins]=curr_input;
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=lfo;
            switch(ins){
                case LFRQ:ctl_input_update_type[curr_input]=LFO_FREQ;break;
                case LCR_:ctl_input_update_type[curr_input]=LFO_CRA;break;
            }
            
            //if(ins<LFO_INPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'L','F','O','S'};    // see objName value
                convIntToString(buf+objName,lfo,objNum);
                memcpy(buf+objName+objNum,&lfo_inputs_names[ins],objOutType);  //OBJ_IO_NAME_LEN-1);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    }
    //printf(" lfo_curr_input  :%u %u\n",objects_first_input_id[LFO______],curr_input-1);

    objects_first_input_id[ADSR_____]=curr_input;
    for (uint8_t adsr=0;adsr<MAX_ADSR;adsr++)
    {
        for(uint8_t ins=0;ins<ADSR_INPUTS_NB;ins++) 
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){return 2;}             // checked before any write
            adsr_ctl_input_id[adsr][ins]=curr_input;
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=adsr;
            switch(ins){
                case ATTK:ctl_input_update_type[curr_input]=A_ATTACK;break;
                case DECA:ctl_input_update_type[curr_input]=A_DECAY ;break;
                case SUST:ctl_input_update_type[curr_input]=A_SUST  ;break;
                case RELE:ctl_input_update_type[curr_input]=A_RELEAS;break;
                case LEVE:ctl_input_update_type[curr_input]=A_LEVEL ;break;
                case STAR:ctl_input_update_type[curr_input]=A_START ;
                          ctl_input_trig[curr_input]=INP_UP_TRIG;
                          ctl_input_tlev[curr_input]=ADSR_START_TLEV;
                          //printf("id:%u adsr_input_trig:%u:%u t:%u l:%u \n",curr_input,adsr,ins,ctl_input_trig[curr_input],ctl_input_tlev[curr_input]);
                          break;
                default: break;
            }           
            //if(ins<ADSR_INPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'A','D','S','R'};    // see objName value
                convIntToString(buf+objName,adsr,objNum);
                memcpy(buf+objName+objNum,&adsr_inputs_names[ins],objOutType);    //OBJ_IO_NAME_LEN-1);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    }
    //printf(" adsr_curr_input :%u %u\n",objects_first_input_id[ADSR_____],curr_input-1);

    objects_first_input_id[VOICE____]=curr_input;
    for (uint8_t vce=0;vce<MAX_VOICES;vce++)
    {
        for(uint8_t ins=0;ins<VOICES_INPUTS_NB;ins++)
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){return 3;}             // checked before any write
            voices[vce].voice_ctl_input_id[ins]=curr_input;
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=vce;
            switch(ins){
                case VFRQ:ctl_input_update_type[curr_input]=VCE_FREQ;break;
                case VCR_:ctl_input_update_type[curr_input]=VCE_CRA;break;
                case VSPW:ctl_input_update_type[curr_input]=VCE_WSIN;break;
                case VTPW:ctl_input_update_type[curr_input]=VCE_WTRI;break;
                case VAPW:ctl_input_update_type[curr_input]=VCE_WSAW;break;
                case VQPW:ctl_input_update_type[curr_input]=VCE_WSQR;break;
                case VWPW:ctl_input_update_type[curr_input]=VCE_WHIT;break;
                case VKPW:ctl_input_update_type[curr_input]=VCE_WPNK;break;
                case VGPW:ctl_input_update_type[curr_input]=VCE_GENA;break;
                case VFIL:ctl_input_update_type[curr_input]=VCE_FILT;break;
                case VRES:ctl_input_update_type[curr_input]=VCE_RES;break;
                case VREV:ctl_input_update_type[curr_input]=REV_V__;break;
                case VECH:ctl_input_update_type[curr_input]=ECHO_V_;break;
                default:break;
            }
            //if(ins<VOICES_INPUTS_NB){
                char buf[IN_OUT_NAME_LEN]={'V','C','E','S'};    // see objName value
                convIntToString(buf+objName,(uint32_t)vce,objNum);
                memcpy(buf+objName+objNum,&voices_inputs_names[ins],objOutType);  //OBJ_IO_NAME_LEN-1);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    }
    //printf(" voice_curr_input:%u %u\n",objects_first_input_id[VOICE____],curr_input-1);

    objects_first_input_id[LF_MUX___]=curr_input;
    for (uint8_t ins=0;ins<LFM_INPUTS_NB;ins++)
    {
        for(uint8_t lfm=0;lfm<MAX_LFM;lfm++)
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){return 4;}             // checked before any write
            lfm_ctl_input_id[ins][lfm]=curr_input;           
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=lfm;
            ctl_input_update_type[curr_input]=LFM____;
            //ctl_input_val[curr_input]=0;  déjà fait
            
            //if(ins<MAX_LFM_INPUTS){
                char buf[IN_OUT_NAME_LEN]={'L','F','M','_'};    // see objName value
                convIntToString(buf+objName,lfm,objNum);
                *(buf+objName+objNum)='_';
                convIntToString(buf+objName+objNum+1,ins,2);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    }

    objects_first_input_id[REVERB___]=curr_input;
    for (uint8_t ins=0;ins<REVB_INPUTS_NB;ins++) 
    {
        for(uint8_t rev=0;rev<MAX_REV;rev++)
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){return 5;}             // checked before any write
            rev_ctl_input_id[ins][rev]=curr_input;           
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=rev;
            switch(ins){
                case REVD:ctl_input_update_type[curr_input]=REV_D__;break;
                case REVS:ctl_input_update_type[curr_input]=REV_S__;break;
                case REVR:ctl_input_update_type[curr_input]=REV_R__;break;
            }
            //ctl_input_val[curr_input]=0;  déjà fait
            
            //if(ins<MAX_REV_INPUTS){
                char buf[IN_OUT_NAME_LEN]={'R','E','V','_'};    // see objName value
                convIntToString(buf+objName,rev,objNum);
                *(buf+objName+objNum)='_';
                convIntToString(buf+objName+objNum+1,ins,2);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    }    
        
    objects_first_input_id[ECHOS____]=curr_input;
    for (uint8_t ins=0;ins<ECHO_INPUTS_NB;ins++)
    {
        for(uint8_t echo=0;echo<MAX_ECHO;echo++)
        {
            if(curr_input>=TOTAL_INPUTS_ID_REAL){                         // checked before any write
                printf("%u>=%u\n",curr_input,TOTAL_INPUTS_ID_REAL);
                return 6;}
            echo_ctl_input_id[ins][echo]=curr_input;           
            ctl_input_id_chain[curr_input]=NO_LINK;
            ctl_input_object[curr_input]=echo;
            switch(ins){
                case ECHD:ctl_input_update_type[curr_input]=ECHO_D_;break;
                case ECHI:ctl_input_update_type[curr_input]=ECHO_I_;break;
                case ECHR:ctl_input_update_type[curr_input]=ECHO_R_;break;
            }
            //ctl_input_val[curr_input]=0;  déjà fait
            
            //if(ins<MAX_ECHO_INPUTS){
                char buf[IN_OUT_NAME_LEN]={'E','C','H','_'};    // see objName value
                convIntToString(buf+objName,echo,objNum);
                *(buf+objName+objNum)='_';
                convIntToString(buf+objName+objNum+1,ins,2);
                memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);
            //}
            curr_input++;
        }
    } 

    objects_first_input_id[SEQUENCER]=curr_input;
    for (uint8_t seq=0;seq<MAX_SEQ;seq++)
    {

            for(uint8_t ins=0;ins<SEQ_INPUTS_NB;ins++)              // one sequencer all inputs
            {

                    if(curr_input>=TOTAL_INPUTS_ID_REAL){return 7;}             // checked before any write
                    seq_ctl_input_id[seq][ins]=curr_input;
                    ctl_input_id_chain[curr_input]=NO_LINK;
                    ctl_input_object[curr_input]=seq;
                    switch(ins){
                        case SEQ_LV:ctl_input_update_type[curr_input]=SEQ_LEV ;break;
                        //case SEQ_CL:ctl_input_update_type[curr_input]=SEQ_C_L ;break;
                        case SEQ_ST:ctl_input_update_type[curr_input]=SEQ_ST_ ;
                                    ctl_input_trig[curr_input]=INP_UP_TRIG;
                                    ctl_input_tlev[curr_input]=SEQ_TRIG_TLEV;
                                    break;
                        case SEQ_CK:ctl_input_update_type[curr_input]=SEQ_CK_ ;
                                    ctl_input_trig[curr_input]=INP_UP_TRIG;
                                    ctl_input_tlev[curr_input]=SEQ_TRIG_TLEV;
                                    break;
                        default: break;
                    }          
                        char buf[IN_OUT_NAME_LEN]={'S','E','Q','_'};    // see objName value
                        convIntToString(buf+objName,seq,objNum);
                        memcpy(buf+objName+objNum,&seq_inputs_names[ins],objOutType);    //OBJ_IO_NAME_LEN-1);
                        memcpy(ctl_input_name[curr_input],buf,lenInpName);   //IN_OUT_NAME_LEN);

                    curr_input++;

            }
        
    }

    printf("init_objects_inputs(%u)\n",curr_input-1);

    // ajouter ici les entrées d'autres objets
    
    if(curr_input!=TOTAL_INPUTS_ID_REAL){system_error("input count",curr_input);}      // short message: it is drawn on the display

    return 0;
}  

static spin_lock_t *inputs_id__lock;

void objects_table_init()
{
    inputs_id__lock = spin_lock_init(CTL_INPUTS_LOCK);

    uint8_t e=init_objects_inputs();
    if(e!=0){system_error("_init_objects_inputs",e);}
    if(!init_objects_outputs()){system_error("_init_objects_outputs");}
}

void __not_in_flash_func(connect_input)(uint16_t input_id, uint16_t output_id)     // adds input_id at the end of the chain of output_id and sets ctl_input_srce[input_id] to output_id
{
    uint32_t f = spin_lock_blocking(inputs_id__lock);

    // the link only: shift, trigger mode and trigger level are set by the mapping menu
    // the chain ends with this input
    printf("\nctl_output_id_chain[%u]=%i ",output_id,ctl_output_id_chain[output_id]);
    ctl_input_id_chain[input_id] = NO_LINK;

    int16_t next_id = ctl_output_id_chain[output_id];

    if(next_id==NO_LINK)
        {ctl_output_id_chain[output_id]=input_id;
        ctl_input_srce[input_id]=output_id;
        //printf("->%u\n",input_id);
        } // end of update

    else {
        int16_t prev=next_id;                   // first id of the chain from ctl_output_id_chain

        while (next_id != NO_LINK) {            // end of chain ? 
            prev=next_id;
            next_id=ctl_input_id_chain[prev];
            //printf(" ciic[%i]=%i ",prev,next_id);
            if(next_id>TOTAL_INPUTS_REAL || next_id<NO_LINK){
                spin_unlock(inputs_id__lock, f);
                system_error("input_id overflow c",next_id);}
        }        
        ctl_input_id_chain[prev]=input_id;      // update end of chain
        ctl_input_srce[input_id]=output_id;     // update output_id of the last input of the chain
        //printf(" ciic[%i]->%i \n",prev,ctl_input_id_chain[prev]);
    }        

    spin_unlock(inputs_id__lock, f);

    printf("out#:%d in_id:%d out_id_chain:%i inp_id_chain:%i\n",output_id,input_id,ctl_output_id_chain[output_id],ctl_input_id_chain[input_id]);
}

void __not_in_flash_func(disconnect_input)(uint16_t input_id, uint16_t output_id)
{
    if(output_id==0 || output_id>=MAX_OUTPUTS_REAL){return;}

    uint32_t f = spin_lock_blocking(inputs_id__lock);
    int16_t first = ctl_output_id_chain[output_id];

    // chaîne vide → rien à faire
    if (first == NO_LINK) {
        ctl_input_id_chain[input_id] = NO_LINK;
        ctl_input_srce[input_id] = NO_LINK;
        spin_unlock(inputs_id__lock, f);
        return;
    }
    // cas 1 : le maillon à retirer est en tête
    if (first == input_id) {
        ctl_output_id_chain[output_id] = ctl_input_id_chain[input_id];   // nouveau head = suivant
        ctl_input_id_chain[input_id] = NO_LINK;
        ctl_input_srce[input_id] = NO_LINK;                  
        spin_unlock(inputs_id__lock, f);
        return;
    }

    // cas 2 : maillon au milieu / fin
    int16_t prev = first;
    int16_t curr = ctl_input_id_chain[first];
   
    if(prev>TOTAL_INPUTS_REAL || prev<NO_LINK || curr>TOTAL_INPUTS_REAL || curr<NO_LINK){
        spin_unlock(inputs_id__lock, f);
        system_error("input_id overflow d1");}

    while (curr != NO_LINK && curr != input_id) {
        prev = curr;
        curr = ctl_input_id_chain[curr];
        
        if(curr>TOTAL_INPUTS_REAL || curr<NO_LINK){
            spin_unlock(inputs_id__lock, f);
            system_error("input_id overflow d2");}
    }

    if (curr == input_id) {
        // on saute le maillon courant
        ctl_input_id_chain[prev] = ctl_input_id_chain[curr];
        ctl_input_id_chain[curr] = NO_LINK;
        ctl_input_srce[curr] = NO_LINK;  
    }

    spin_unlock(inputs_id__lock, f);
}

void __not_in_flash_func(update_inputs)(int16_t id,int16_t valeur)  // met à jour toutes les entrées connectées à une même sortie, avec valeur (la sortie de l'objet)
                                                                    // valeur arrive brute (16 bits signés) : le recadrage (décalage) et l'atténuation sont faits par la fonction setxxxxyyyy de l'objet
                                                                    // id : la première entrée de la chaine (ctl_output_id_chain[sortie]) ; pour chaque entrée :
                                                                    //  la valeur est rangée dans ctl_input_val (la précédente sert à détecter le passage du seuil de déclenchement)
                                                                    //  ctl_input_update_type choisit le calcul (case) ; ctl_input_object donne le numéro de l'objet
                                                                    //  ctl_input_id_chain donne l'entrée suivante connectée à la même sortie
{
//uint32_t ints = save_and_disable_interrupts();gpio_put(TST_PIN,1);

        int16_t tlev;

        while(id!=NO_LINK){

            int16_t prev = ctl_input_val[id];
            ctl_input_val[id] = valeur;
            uint8_t object=ctl_input_object[id];

            switch(ctl_input_update_type[id]){
                case NOTHING_:  break;
                case VCE_FREQ:  setVoiceFrequency(&voices[object]);break;
                case VCE_CRA :  setVoiceCycleR(&voices[object]);break;
                case VCE_WSIN:  setVoiceAmpl(&voices[object],WSIN);break;
                case VCE_WTRI:  setVoiceAmpl(&voices[object],WTRI);break;
                case VCE_WSAW:  setVoiceAmpl(&voices[object],WSAW);break;
                case VCE_WSQR:  setVoiceAmpl(&voices[object],WSQR);break;
                case VCE_WHIT:  setVoiceAmpl(&voices[object],WHIT);break;
                case VCE_WPNK:  setVoiceAmpl(&voices[object],PONK);break;
                case VCE_GENA:  setVoiceAmpl(&voices[object],BASIC_WAVES_NB);break;
                case VCE_FILT:  setVoiceFilterFrequency(&voices[object]);break;         // cutoff code = coder + attenuated input (shift 3, as every frequency input).                      
                case VCE_RES :  setVoiceFilterRes(&voices[object]);break;
                case ECHO_V_ :  setVoiceEcho(&voices[object]);break;                    // echo send level of the voice
                case ECHO_D_ :                                                          // delay, feedback, return: setEcho computes all three
                case ECHO_I_ :
                case ECHO_R_ :  setEcho(object);break;           
                case REV_V__ :  setVoiceRevb(&voices[object]);break;                    // reverb send level of the voice
                case REV_D__ :                                                          // decay time, brightness, return: setRevb computes all three
                case REV_S__ :
                case REV_R__ :  setRevb(object);break;                     
                case LFO_FREQ:  setLfosFrequency(object);break;                         // code 0..LFOS_MAX_FREQ_CODERS ; att 0..MAX_ATT_CODER_VAL
                case LFO_CRA :  setLfosCycleR(object); break;
                case A_ATTACK:  setAdsrDur(object,ADSR_ATT);break;
                case A_DECAY :  setAdsrDur(object,ADSR_DEC);break;
                case A_SUST  :  setAdsrDur(object,ADSR_SUS);break;
                case A_RELEAS:  setAdsrDur(object,ADSR_REL);break;
                case A_LEVEL :  setAdsrLev(object);break;                       
                case A_START :  ctl_input_prev_val[id]=prev;                            // start adsr
                                tlev=ctl_input_tlev[id];
                                switch(ctl_input_trig[id]){
                                    case INP_NO_TRIG:break;
                                    case INP_UP_TRIG:
                                        if(valeur>=tlev && prev<tlev){
                                            adsrStatus[object]=ADSR_ATT;
                                            adsrCurrEch[object]=0;
                                            //printf("adsr:%u start\n",object);
                                        }break;
                                    case INP_DOWN_TRIG:
                                        if(valeur<=tlev && prev>tlev){
                                            adsrStatus[object]=ADSR_ATT;
                                            adsrCurrEch[object]=0;
                                        }break;
                                    case INP_U_D_TRIG:
                                        if((valeur>=tlev && prev<tlev) || (valeur<=tlev && prev>tlev)){
                                            adsrStatus[object]=ADSR_ATT;
                                            adsrCurrEch[object]=0;
                                        }break;
                                    default:break;
                                }break;
                case LFM____ :  {                                // lfm #
                                setLfm(object);
                                }break;
                case SEQ_LEV :  setSeqGain(object);break;                               // general gain of the sequencer
                case SEQ_C_L :  break;                                                  // channel level inputs (SEQ_CL): set aside (see SEQ_INPUTS_NB, const.h)
                case SEQ_ST_ :  ctl_input_prev_val[id]=prev;                            // sequencer start/stop: every trigger toggles the run bit
                                tlev=ctl_input_tlev[id];
                                switch(ctl_input_trig[id]){
                                    case INP_NO_TRIG:break;
                                    case INP_UP_TRIG:
                                        if(valeur>=tlev && prev<tlev){seqStartStop(object);}
                                        break;
                                    case INP_DOWN_TRIG:
                                        if(valeur<=tlev && prev>tlev){seqStartStop(object);}
                                        break;
                                    case INP_U_D_TRIG:
                                        if((valeur>=tlev && prev<tlev) || (valeur<=tlev && prev>tlev)){seqStartStop(object);}
                                        break;
                                    default:break;
                                }break;
                case SEQ_CK_ :  {                                                       // sequencer clock: the active edge plays the next step (while running), the opposite edge drops the gates
                                    ctl_input_prev_val[id]=prev;
                                    tlev=ctl_input_tlev[id];
                                    const bool up=(valeur>=tlev && prev<tlev);
                                    const bool down=(valeur<=tlev && prev>tlev);
                                    const bool running=((seqStatus[object] & SEQ_S_RUN_BIT)==SEQ_S_RUNNING);
#ifdef TEST_SEQ
                                    testSeqCk(object,up,down);
#endif
                                    switch(ctl_input_trig[id]){
                                        case INP_NO_TRIG:break;
                                        case INP_UP_TRIG:
                                            if(up && running){seqUpdate(object);}
                                            else if(down){seqClockOff(object);}
                                            break;
                                        case INP_DOWN_TRIG:
                                            if(down && running){seqUpdate(object);}
                                            else if(up){seqClockOff(object);}
                                            break;
                                        case INP_U_D_TRIG:                                  // both edges active: seqUpdate drops the gates before raising them
                                            if((up || down) && running){seqUpdate(object);}
                                            break;
                                        default:break;
                                    }
                                }break;
                default: break;
            }
            id = ctl_input_id_chain[id];
        }
}        
