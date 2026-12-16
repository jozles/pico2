#ifndef CODER_H_
#define CODER_H_

#include <stdint.h>

/*  ********* architecture des codeurs *********

    la cinématique est locale à coder.cpp avec la structure Coders
    le tableau Coders c[] stocke les données de gestion de chaque codeur

    le pointeur volatile int16_t* coderTimerCount est valorisé via la fonction coderSetup()
    il pointe les valeurs courantes des coders
    C'est l'utilisateur qui attribue l'usage des coders

    Le paramètre CODER_NB indique le nombre de coders multiplexés
    Le paramètre CODER_BANK_NB le nombre de codeurs dans le panneau de config

    configuration physique (types de coders, câblage des switchs, ordre) : coders_cpld.def ou coders_4051.def
    codersSw[] (coderSetup) : ON_SWITCH quand le switch est appuyé, quel que soit son câblage (colonne sw de la table)
*/

struct Coders{
    uint8_t coderItStatus;            // unused since the switch to state decoding
    bool coderClock;                  // current physical coder clock value
    bool coderClock0;                 // previous physical coder clock value
    bool coderData;                   // current physical coder data value
    bool coderData0;                  // previous physical coder data value
    uint8_t coderState;               // last state of CK and DT: 0 = 11, 1 = 01, 2 = 00, 3 = 10 (clockwise order)
    int8_t coderAcc;                  // changes of state counted since the last detent
    int8_t coderDir;                  // direction of the last move: +1 or -1 ; 0 after a pause ; 2 after a skip from rest (full-cycle coders)
    uint32_t coderMoveTime;           // time of the last change of state
    uint32_t coderDetentTime;         // time of the last detent (acceleration)
    int8_t coderDetentDir;            // direction of the last detent: +1 or -1 ; 0 before the first one (acceleration)
    bool coderSwitch;                 // current physical coder switch value
    uint32_t coderSwitchTime;         // time of the last switch change
    bool touchButton;                 // current physical touchButton value
    uint32_t touchButtonTime;         // time of the last touch button change
};

struct CoderPhys{                     // one line of coders_cpld.def or coders_4051.def: one position of the scan
    uint8_t coder;                    // logical number of the coder read at this position
    uint8_t touch;                    // logical number of the touch button read at this position
    uint8_t type;                     // CT_NONE, CT_HALF or CT_FULL
    uint8_t sw;                       // SW_LOW or SW_HIGH: level given by a pressed switch
    uint8_t dir;                      // DIR_NORM or DIR_REV
};

struct CoderLogEntry{                 // coder test (TEST_CODERS): one change of CK, DT or SW read by the handler
    uint32_t time;                    // millisCounter
    uint8_t pos;                      // position of the scan
    uint8_t raw;                      // CK, DT, SW read: bits 2, 1, 0
    int8_t detent;                    // detent counted on this change: +1, -1 or 0
    int16_t value;                    // value of the coder after this change (-1: coderSetup not done yet)
};

void coderInit(uint8_t ck,uint8_t data,uint8_t sw,uint8_t nb,uint16_t ctpi,uint8_t cstn);

bool coderTimerHandler();

void slow_coder_test(uint32_t ms);

void test_cpld();                      // TEST_CPLD: soldering test of the PCB and the CPLD (never returns)

void coderSetup(volatile int16_t* cTC,volatile bool* cTS,volatile bool* cTB,uint16_t* maxi,uint8_t nb);



#endif /* CODER_H_ */