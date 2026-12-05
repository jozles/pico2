#ifndef _MENUS_H_
#define _MENUS_H_

#include <stdint.h>

void inputsInit();
void menus_init();
void muteLedUpdate();                                  // LED of the mute touch button: red while the sound is off, green while it runs


uint8_t coders_for_mapping();
uint8_t coders_for_menu(const char* title,const char* menu,uint8_t linesNb,uint8_t line_len,uint8_t type,volatile int16_t* cTC, volatile bool* cTS, volatile bool *ccTB,uint16_t *maxi,uint16_t** var,uint8_t varNb,uint8_t coderNb,uint8_t line0,int8_t item);

#ifdef __cplusplus
extern "C" {
#endif

extern const char menu0_names[][MENU_NAME_LEN];

#ifdef __cplusplus
}
#endif
#endif // _MENUS_H_
