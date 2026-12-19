#ifndef _CONST_H_
#define _CONST_H_

#include <stdint.h>
#include "pico/stdlib.h"
#include "util.h"

#include "rc_33tables.h"

#define VERSION "v1.5d"

#define PROTO

#define PI 3.14159265359

#define BB_TEST_MODE

#define TST_PIN 0
#define TST_PIN2 1

#define GP_ANAL_PIN 6   // pwm gpio analog output 

#define BUT_VCC_PIN 28
#define BUTTON_PIN  27
#define EMERGENCY_BUTTON -100

/* slices */

#define PWM_IRQ_SLICE 0

/* spin_locks */

#define DMA_LOCK 5
#define WS_LOCK  3
#define CTL_INPUTS_LOCK 7

/* coders */

/*  ******************** Coders: hardware and configuration ********************

    Reading
      With CPLD defined, the coders are read through the CPLD (ATF1508AS). At each poll, the Pico
      pulses CLR (the CPLD counter goes to position 0), then for each position it reads the result
      lines and pulses CLK to move to the next position. Lines read at each position: CK (OCK),
      DT (ODT), SW (OSW) and the touch button of that position (OTB).
      Without CPLD, the coders are read through 4051 multiplexers (former boards).
      Polling: every CODER_TIMER_POLLING_INTERVAL_MS (1 ms). A scan of the 18 positions took 11 us
      before the overlapped reading of coder.cpp (to be measured again).

    Physical configuration: one table per board, coders_cpld.def or coders_4051.def
      For each position: logical numbers of the coder and of the touch button, type of coder,
      level given by a pressed switch, direction. Coder types and switch wirings can be mixed.

    Coder types
      - Blue coders, bare, 20 detents: one full cycle of CK and DT per detent, rest at 11: CT_FULL.
      - Green coders, bare, 30 detents, and green coders on black modules (Keyes): half a cycle
        per detent, rest alternately at 11 and 00: CT_HALF.
      Each detent gives +1 or -1 on the value of the coder.
      Decoding (coder.cpp): from the state of CK and DT. A detent is made of 4 changes of state
      (CT_FULL) or 2 (CT_HALF); no debouncing is needed, since a contact bounce (up to 100 us)
      gives a change then its reverse. A state skipped between two polls is taken in the direction
      of the last move. Limits simulated at 1 ms polling, with 100 us bounces: about 280 detents/s
      for the blue coders (fastest gesture measured: 233 detents/s), about 450 detents/s for the
      green ones (symmetric model, to be checked by measurement).
      Direction: CK falls first when turning clockwise, and the value goes up.

    Switches
      codersSw (set by coderSetup) holds ON_SWITCH when the switch is pressed and !ON_SWITCH when it
      is released, whatever its wiring: the sw column of the table gives the level of a pressed switch.

    Wiring
      The CPLD has no internal pull-up or pull-down resistors: every coder line needs one (10 kohm).
      All pull-ups go to 3.3 V (VCCIO of the CPLD), never to 5 V.
      - Printed board: the same wiring for every bare coder (no modules): all the contacts to ground,
        CK, DT and SW pulled up to 3.3 V: SW_LOW for every coder.
      - Proto board, bare coders: common pin (middle of the 3-pin side) to ground, CK and DT pulled
        up to 3.3 V; switch between SW and 3.3 V, SW pulled down to ground: SW_HIGH.
      - Modules: they carry the pull-ups of CK and DT; their "+" pin goes to 3.3 V. Their switch goes
        to ground, so SW needs a pull-up to 3.3 V (often missing on the module): SW_LOW.
      - Unused coder and touch button inputs of the CPLD: to ground, without any resistor.

    *****************************************************************************/

#define CPLD                               // coders read through the CPLD (comment out for the 4051 multiplexers)

// columns of coders_cpld.def and coders_4051.def
#define CT_NONE                 0          // type: no coder at this position
#define CT_HALF                 2          // type: half a cycle per detent (green coders); value = changes of state per detent
#define CT_FULL                 4          // type: one full cycle per detent (blue coders); value = changes of state per detent
#define SW_LOW                  0          // a pressed switch gives a low level
#define SW_HIGH                 1          // a pressed switch gives a high level
#define DIR_NORM                0          // CK falls first clockwise
#define DIR_REV                 1          // CK and DT swapped

#define CODER_IS_REST(st,q)     (((st)&((q)-1))==0)    // rest positions: 11 (q = 4), 11 and 00 (q = 2)
#define CODER_DIR_SKIP          2          // coderDir: full-cycle coder, one state skipped from rest, direction not known yet
#define CODER_DIR_HOLD_MS       5          // direction of the last move kept this long (used when a state is skipped)

#define CODER_TIMER_POLLING_INTERVAL_MS 1  // timer polling interval in milliseconds
#define CODER_STROBE_NUMBER     3          // unused since the switch to state decoding (still passed to coderInit)
#define CODER_SW_STROBE_MS      50         // minimum delay between two valid switch changes (debouncing)
#define ON_SWITCH               1          // value of codersSw for a pressed switch, whatever its wiring

// acceleration (coderStep in coder.cpp): factor given by the time since the previous detent
#define CODER_ACC_T1            80         // ms: more than this since the previous detent: x1
#define CODER_ACC_T2            30         // ms: from T2 to T1: x4
#define CODER_ACC_T3            15         // ms: from T3 to T2: x16 ; T3 or less: x CODER_ACC_MAX
#define CODER_ACC_MAX           64         // highest factor (power of 2) ; the factor of a coder never exceeds its maxi/64

// coarse step of the frequency coders: while the coarse touch button is held, each detent of a frequency coder
// adds one semitone (no acceleration) ; the touch button has no effect on the other coders
#define CODER_COARSE_TOUCH      0          // logical number of the coarse touch button
#define CODER_COARSE_PITCH      64         // one semitone: 768 steps per octave / 12
#define CODER_PITCH_MIN_MAXI    1024       // a coder whose maximum reaches this is a frequency coder (VCES_MAX_FREQ_CODERS, LFOS_MAX_FREQ_CODERS)

// unused if CPLD

#ifndef CPLD

#define CODER_GPIO_VCC         22
#define CODER_PIO_SEL0          2       // CODER_SEL_NB consecutive pins
#define CODER_SEL_NB            4       // selection bits

#define MUXED_TOUCH_PIN        26

#define CODER_GPIO_CLOCK       10          
#define CODER_GPIO_DATA        11          
#define CODER_GPIO_SW          12

#define CODER_NB                8
#define CODER_BANK_NB           6

#endif  // !CPLD

#ifdef CPLD

#define CODER_GPIO_CLOCK       12       // CPLD 81       
#define CODER_GPIO_DATA        11       // 83
#define CODER_GPIO_SW          10       // 85

#define CODER_NB               18
#define CODER_CLR_CNT_PIN       8       // 89
#define CODER_CLK_CNT_PIN       9       // 87

#define MUXED_TOUCH_PIN         7       // 93

#endif  // CPLD

// *** coders actions ***

#define CODER_FREQUENCY         0       // voice frequency coder in all functions 

#define LOW 0
#define OFF 0
#define HIGH 1
#define ON 1

/* Menus */

#define MENU_NAME_LEN 12
typedef enum {
#define Z(name,text) name,    
#include "menu.def"
        MENU0_NB
#undef Z
}  Menu;

#define GLCODER 14                      // general level of the synth: the same coder in every menu
#define GLCODERATT 13                   // attenuator of the general level input: the same coder in every menu
#define GL_CODER_INIT (LEVEL_STEPS-1)        // start-up value of the general level coder (0..LEVEL_STEPS-1): unity gain
#define SUB_MENU_SWITCH 15              // in every first-level menu, the switch of this coder opens the sub-menu of the line (sequencers: channel menu)
#define SEQ_START_STOP_SW 16            // sequencers menu: start / stop of the sequencer of the line
#define SEQ_RESET_SW 17                 // sequencers menu: reset of the counter of the sequencer of the line

// mapping menu (MAPPING_2): line MM_IN_LINE describes an input, line MM_OUT_LINE an output ; 3 fields per line
// screen: the input in a frame under the title, the triangle (the output feeds the input), the output in a frame,
// then the list of the inputs connected to the output (font 0)
#define MM_LINES        2
#define MM_IN_LINE      0               // the input on top ; the cursor is on it when the menu opens
#define MM_OUT_LINE     1               // the output below
#define MM_OBJ_CODER    15              // type of object (objects.def) ; its switch connects / disconnects
#define MM_NUMOBJ_CODER 16              // number of the object
#define MM_NUMIO_CODER  17              // number of the input (line MM_IN_LINE) or of the output (line MM_OUT_LINE)
#define MM_EMPTY        0xFF            // empty field
#define MM_FONT         2               // font of the lines (16 x 32)
#define MM_TYPE_CHARS   (OBJECTS_NAME_LEN-2)    // field widths, in characters: name of the type (6)
#define MM_NUM_CHARS    2                       // number of the object
#define MM_IO_CHARS     OBJ_IO_NAME_LEN         // name of the input or output (4 characters, 5 with the channel of a sequencer)
#define MM_TEXT_CHARS   (MM_TYPE_CHARS+1+MM_NUM_CHARS+1+MM_IO_CHARS)     // the 3 fields and their spaces (15)
#define MM_FRAME_Y0     32              // top of the frame of line 0, under the title
#define MM_FRAME_H      (2+LNK_FONT32_H+2)      // 1 pixel of frame, 1 black pixel, the text, 1 black pixel, 1 pixel of frame (36)
#define MM_FRAME_GAP    (MM_UP_PICTO_H+2)       // between the 2 frames: the triangle and 1 pixel on each side (10)
#define MM_FRAME_Y(l)   (MM_FRAME_Y0+(l)*(MM_FRAME_H+MM_FRAME_GAP))      // top of the frame of line l
#define MM_LIST_Y       (MM_FRAME_Y(1)+MM_FRAME_H+2)                     // first line of the list of the connected inputs (116)
#define MM_LIST_LINE_H  LNK_FONT6_H                                      // font 0: 10 pixels per line
#define MM_LIST_LINES   ((TFT_H-MM_LIST_Y)/MM_LIST_LINE_H)               // lines of the list (12) ; when there are more inputs, the last one is "..."
#define MM_COL_TEXT     COL_GREEN       // text of the lines (reversed on the line of the cursor)
#define MM_COL_FREE     COL_GREEN       // frame: no connection
#define MM_COL_LINKED   LNK_RGB_SKY_BLUE        // frame: at least one connection
#define MM_COL_OTHER    COL_GREEN       // list: an input connected to the output
#define MM_COL_SELF     COL_YELLOW      // list: the input of line 0, when it is connected to the output

#define MAX_STEP_FRA 65536  // décimales ratio sampleFreq/currFreq/adsr


#define WAVE_LEVEL_STEPS 64                         // number of steps of the wave amplitude coders (0 = off)

// level laws (plan 54): a level coder and its attenuated input are added as a position 0..LEVEL_POS_MAX (coder << LEVEL_POS_SHIFT + input),
// then levelLaw() (sound_level_management.cpp) turns the position into an amplitude, Q16 (LEVEL_UNITY_Q16 = unity gain, at the top step)
// the dB curve of a law is a cubic (Hermite) curve set by its range and by the size of its first and of its last step
#define LEVEL_STEPS       WAVE_LEVEL_STEPS                  // steps of every level coder (0 = off, LEVEL_STEPS-1 = unity gain)
#define LEVEL_POS_SHIFT   (15 - __builtin_ctz(LEVEL_STEPS))  // coder -> position (9: 512 positions per step)
static_assert(LEVEL_STEPS == (1 << (15 - LEVEL_POS_SHIFT)), "LEVEL_STEPS must be a power of 2");
#define LEVEL_POS_MAX     0x7fff                            // highest position (limit of the signed 16-bit inputs)
#define LEVEL_UNITY_Q16   (0x7fff << 16)                    // amplitude of unity gain, Q16 (the old 0x7fff, with 16 fractional bits)
#define VOL_RANGE_DB      69.0f                             // law LAW_VOL (waves, voice gain, general level): step 1 is VOL_RANGE_DB below the top step
#define VOL_STEP_LOW_DB   0.5f                              // size of the first step (fine steps at the bottom: slow fade-out by hand)
#define VOL_STEP_HIGH_DB  0.8f                              // size of the last step
#define FX_RANGE_DB       30.0f                             // law LAW_FX (echo and reverb sends and returns)
#define FX_STEP_LOW_DB    0.8f
#define FX_STEP_HIGH_DB   0.2f                              // fine steps at the top
enum Level_laws { LAW_VOL, LAW_FX, LEVEL_LAWS_NB };

// soft clips (plan 54): above the threshold the signal bends (quadratic knee), it reaches full scale at twice the distance threshold -> full scale
#define VOICE_CLIP_DB     (-6.0f)                           // threshold of the voice clip, dB below a full-scale voice (2^23 - 1)
#define SYNTH_CLIP_DB     (-9.0f)                           // threshold of the general clip, dB below the full scale of the mix (2^31 - 1)


/* Voices */

#define MAX_VOICES 8 
#define VCES_MAX_FREQ_CODERS 8447         // 11 octaves of 768 steps, minus 1 (= FREQ_CODE_MAX)
#define VCES_MIN_FREQ_CODERS 47           // 17.1 Hz
#define VCES_MAX_AMPL_CODERS LEVEL_STEPS
#define GAIN_REDUC 8                    // gain reduction shift in fillVoices

/* lfos */

#define MAX_LFO 8
#define LFOS_SAMPLE_RATE 100                // lfos computed every 10 ms: 10 points per period at 10 Hz
#define LFOS_MAX_FREQ_CODERS 9983         // 13 octaves of 768 steps, minus 1 (= LFO_FREQ_CODE_MAX): 0.002 Hz (8.3 min) to 16.3 Hz
#define LFOS_MIN_FREQ_CODERS 0          // the slowest: 0.002 Hz (8.3 min)
#define LFOS_INIT_FREQ_CODER 5623       // 0.32 Hz (3.1 s): start-up value of every lfo
#define OSC_SCOPE_BUFFER_LEN 256        // SAMPLE_BUFFER_SIZE         // OSC_SCOPE
#define VOICE_FREQ_DIVIDER  8192        // lfo frequency = calcFreq(code) / VOICE_FREQ_DIVIDER: 13 octaves below the voices (power of 2: exact octaves)

/* Adsrl */

#define MAX_ADSR 16
#define ADSR_SAMPLE_RATE 500
#define DUR_ECH_NB 128                  // puissance de 2 !!! définit le pas dans les tables d'échantillons 
#define ADSR_MAX_TIME_CODERS (DUR_ECH_NB-1)       // valeur maxi saisie par les coders      
#define ADSR_MAX_LEVEL_CODERS (LEVEL_STEPS-1)      // sustain level: law LAW_VOL, as the other level coders
#define ADSR_CREUX_UNIT 10      // creux coder: detents for a creux of 1 (creux = (coder - ADSR_CREUX_SIDE) / ADSR_CREUX_UNIT)
#define ADSR_CREUX_SIDE 15      // detents on each side of the straight line: creux -1.5 .. +1.5
#define ADSR_CREUX_CODER_MAX (2*ADSR_CREUX_SIDE)
#define ADSR_SHAPE_TAB_LEN 256  // segments of the table of a shape (ADSR_SHAPE_TAB_LEN+1 points, read with a linear interpolation ; adsr_shape_tables.cpp)
#define ADSR_SCOPE_BUFFER_LEN TFT_W
#define ADSR_START_TLEV 1       // trigger level of the start input: 0 -> positive (touch buttons, gates) and negative -> positive (lfos) both trigger

/* touch buttons */

#define MAX_TBUT CODER_NB       // use coder polling so MAX_TBUT *MUST* be CODER_NB

#define SEQ_TBUT        7
#define MUTE_TBUT       6

/* lf mixers */

#define MAX_LFM 4
//#define MAX_LFM_INPUTS 3      // 0: gen ; 1,2 individual
#define LFM_SCOPE_BUFFER_LEN TFT_W
#define LFM_SAMPLE_PERIOD_MS 25 // ms
#define LFM_MAX_DEPTH 4         // max nesting of setLfm through update_inputs

/* led */

#define LEDBLINK  if((millisCounter-ledBlinker)>durOffOn[led]){ledBlinker=millisCounter;led=!led;gpio_put(LED,led);}
#define LEDBLINK_ERROR      durOffOn[0]=2*durOffOn[1];LEDBLINK
#define LEDBLINK_ERROR_DMA  durOffOn[0]=2*durOffOn[1];while(1){gpio_put(LED,led);sleep_ms(durOffOn[led]);gpio_put(LED,!led);sleep_ms(durOffOn[!led]);}
#define LEDONDUR 60
#define LEDOFFDUR 1000

#define LED 25              // pico2 built-in LED
#define LED_PIN LED

/* dma */

#define GLOBAL_DMA_IRQ_HANDLER

/* Ws2812 */

#define PICO_WS2812_PIO 1
#define ws2812_pio __CONCAT(pio, PICO_WS2812_PIO)
#define WS2812_LED_PIN  22  // up to 4 WS2812 led chains on pico2 with the same pio 
                            // each one using a different state machine (return from ledsWs2812Setup())
                            // voir commentaire dans main
#define WS2812_DREQ_PIO __CONCAT(DREQ_PIO,PICO_WS2812_PIO)
#define WS2812_DREQ_PIO_TX0 __CONCAT(WS2812_DREQ_PIO,_TX0)

#define NB_CORES_USED   1           // bb_buf protection in leds.cpp assumes a single core
#define COLNB           32          // colours in colPal
//#define DIM_COEFS       {8, 13, 22, 36, 59, 97, 159, 256}  // brightness levels 0..7, factor /256
#define DIM_COEFS       {0, 2, 6, 16, 32, 64, 128, 256}  // brightness levels 0..7, factor /256
#define WS_LATCH_US     600         // min time between end of ws DMA and next transfer (PIO FIFO + LED latch)

#define NBLEDS          (SEQ_FIRST_LED+MAX_SEQ*SEQ_WS_2SHOW)   // LEDs on the strip: ADSR, LFO, touch buttons, then the sequencers
#define SPEC            16          // ws_show_3: width of the moving light spot
#define MINCOL          2           // ws_show_3: first colour of the cycle (skips off and white)
#define COLCYCLENB      2           // ws_show_3: strip turns before changing colour

#define WS_REFRESH_MS   10

// ws_show_3: brightness factor /256 of each zone of the moving light spot
#define WS3_K_CENTER    59
#define WS3_K_NEAR      36
#define WS3_K_MID       22
#define WS3_K_EDGE      13
#define WS3_K_BACK      3           // outside the spot

// colours of the WS2812 LEDs: the numbers of the palette of protocole_serie_esp.h (the same list for the LEDs and the screen ; LED values in colPal, leds.cpp)
#define WS_COL_OFF           LNK_PAL_OFF
#define WS_COL_WHITE         LNK_PAL_WHITE
#define WS_COL_RED           LNK_PAL_RED
#define WS_COL_ORANGE_RED    LNK_PAL_ORANGE_RED
#define WS_COL_ORANGE        LNK_PAL_ORANGE
#define WS_COL_AMBER         LNK_PAL_AMBER
#define WS_COL_YELLOW        LNK_PAL_YELLOW
#define WS_COL_LIME          LNK_PAL_LIME
#define WS_COL_GREEN         LNK_PAL_GREEN
#define WS_COL_SPRING_GREEN  LNK_PAL_SPRING_GREEN
#define WS_COL_AQUAMARINE    LNK_PAL_AQUAMARINE
#define WS_COL_CYAN          LNK_PAL_CYAN
#define WS_COL_SKY_BLUE      LNK_PAL_SKY_BLUE
#define WS_COL_AZURE         LNK_PAL_AZURE
#define WS_COL_BLUE          LNK_PAL_BLUE
#define WS_COL_VIOLET        LNK_PAL_VIOLET
#define WS_COL_PURPLE        LNK_PAL_PURPLE
#define WS_COL_MAGENTA       LNK_PAL_MAGENTA
#define WS_COL_FUCHSIA       LNK_PAL_FUCHSIA
#define WS_COL_DEEP_PINK     LNK_PAL_DEEP_PINK
#define WS_COL_SALMON        LNK_PAL_SALMON
#define WS_COL_PEACH         LNK_PAL_PEACH
#define WS_COL_PALE_YELLOW   LNK_PAL_PALE_YELLOW
#define WS_COL_PALE_LIME     LNK_PAL_PALE_LIME
#define WS_COL_MINT          LNK_PAL_MINT
#define WS_COL_PALE_CYAN     LNK_PAL_PALE_CYAN
#define WS_COL_PALE_SKY      LNK_PAL_PALE_SKY
#define WS_COL_PALE_BLUE     LNK_PAL_PALE_BLUE
#define WS_COL_LAVENDER      LNK_PAL_LAVENDER
#define WS_COL_PALE_MAGENTA  LNK_PAL_PALE_MAGENTA
#define WS_COL_PINK          LNK_PAL_PINK
#define WS_COL_WARM_WHITE    LNK_PAL_WARM_WHITE

#define WSLEDON 0x60
#define WSLEDOFF 0x20
#define ADSR_WS_COL WS_COL_RED
#define LFO_WS_COL WS_COL_BLUE
// LEDs of the strip, one block after the other: xxx_WS_2SHOW objects shown, from xxx_FIRST_LED
#define ADSR_WS_2SHOW   5                                   // ADSR 0..4
#define ADSR_FIRST_LED  0
#define LFOS_WS_2SHOW   6                                   // LFO 0..5
#define LFOS_FIRST_LED  (ADSR_FIRST_LED+ADSR_WS_2SHOW)
#define TB_WS_2SHOW     8                                   // touch buttons 0..7
#define TB_FIRST_LED    (LFOS_FIRST_LED+LFOS_WS_2SHOW)
#define SEQ_WS_2SHOW    SEQ_STEP_NB                         // LEDs per sequencer: one per step
#define SEQ_FIRST_LED   (TB_FIRST_LED+TB_WS_2SHOW)          // sequencer s: from SEQ_FIRST_LED + s * SEQ_WS_2SHOW
#define TB_LED_STRONG 3             // brightness (0..7) of a lit touch button LED ; mute LED: red while the sound is off, green while it runs
#define TB_LED_WEAK   0             // brightness of an unlit touch button LED
#define SEQ_LED_COL     WS_COL_BLUE                        // LEDs of the steps of a sequencer: the steps of the window, the step played brighter
#define SEQ_LED_STRONG  4                                   // brightness (0..7) of the step played
#define SEQ_LED_WEAK    0                                   // brightness of the other steps of the window (the steps outside the window are off)

/* I2S */

#define PICO_I2S_PIO 0
#define _i2s_pio __CONCAT(pio, PICO_I2S_PIO)   
#define PICO_AUDIO_I2S_DATA_PIN 19                      // 3 consecutive gpios    !!!!! proto 0 : 13
#ifdef ST7789
#error "Pins 19-21 are used by the ST7789 interface"
#endif
#define SAMPLE_RATE 44100

/* frequencies/voices */

#define SAMPLE_F SAMPLE_RATE                            // fréquence d'échantillonnage audio   
#define SAMPLE_PER ((float)1/SAMPLE_F)

#define SAMPLES_PER_BUFFER 512                          // nombre d'échantillons (L+R) par buffer (1024 trop lent) 
static_assert((SAMPLES_PER_BUFFER % 4) == 0, "the unrolled index loop writes 4 samples per pass"); 

#define RC_TABLES_LEN RC_N_SAMPLES                      // ***** POWER OF 2 *****  nombre d'échantillons dans les 1/2 tables d'ondes
#define RC_TABLES_NB RC_N_TABLES                        // nombre de tables RC (33, rc_33tables.h) ; nombre de crans du coder : voir MAXCODER_RC
#define CODER_CR_OFFSET RC_TABLES_NB
#define MAXCODER_RC ((RC_TABLES_NB-1)*2)                // 33 tables -> 64 rapports cycliques (crans 0 à 63, les crans 33 à 63 relisent les tables 31 à 1 à l'envers) ; le cran MAXCODER_RC (64) sonne comme le cran 0
#define RC_MASK (MAXCODER_RC-1) // rapports cycliques 0..MAXCODER_RC-1 : la valeur est lue & RC_MASK
#define RC_MID (MAXCODER_RC/2) // cran du milieu = dernière table (symétrique)
#define RC_INPUT_SHIFT (15 - __builtin_ctz(MAXCODER_RC)) // décalage d'entrée : une entrée à pleine échelle fait un tour complet des rapports cycliques (9 pour 64)
#define MINCODER_RC 0
static_assert((MAXCODER_RC & RC_MASK) == 0, "fillVoiceBuffer_mono and lfosHandler read cycleR & 63");

#define BASIC_WAVE_TABLE_LEN (RC_TABLES_LEN*2)          // ***** POWER OF 2 *****  nombre d'échantillons dans les tables d'ondes
#define BASIC_WAVE_TABLE_POW 11                         // ***** POWER OF 2 *****  nombre d'échantillons dans les tables d'ondes
static_assert((1u << BASIC_WAVE_TABLE_POW) == BASIC_WAVE_TABLE_LEN, "BASIC_WAVE_TABLE_POW and BASIC_WAVE_TABLE_LEN are inconsistent");

/* ECHO */

#define MAX_ECHO 1
#define ECHO_BUF_LEN 22050
#define ECHO_STEPS (SAMPLES_PER_BUFFER/2)     // echo steps per audio buffer (22050 Hz)

// the echo runs at 22050 Hz: one step = one pair of samples of the audio buffer
#define ECHO_STEPS_SHIFT  8                                     // log2(ECHO_STEPS)
static_assert((1 << ECHO_STEPS_SHIFT) == ECHO_STEPS, "ECHO_STEPS_SHIFT must be log2(ECHO_STEPS)");
static_assert(((ECHO_BUF_LEN * 2) % 4) == 0, "the DMA clears bufEcho with 32-bit words");

#define ECHO_MIN_DELAY    1438                                  // 65 ms at 22050 Hz: delay of coder step 0 (shorter delays saturate)
#define ECHO_FB_STEP1_DB  30.0f                                 // loss per repetition at feedback step 1 (the top step loses what ECHO_FB_MAX_Q15 gives)
#define ECHO_DUR_SHIFT    8                                     // input shift for the 128 steps of the duration (whole range with a full-scale input)
#define ECHO_INJ_STEPS    64                                    // steps of the feedback coder
#define ECHO_INJ_SHIFT    9                                     // input shift for the 64 steps of the feedback
#define ECHO_FB_MAX_Q15   29491                                 // highest feedback: 0.9 (Q15); 1.0 or more would grow until saturation
#define ECHO_FADE_SHIFT   10                                    // crossfade between the old and the new delay: 1024 steps = 46 ms
#define ECHO_FADE_LEN     (1 << ECHO_FADE_SHIFT)
#define ECHO_SILENCE      4                                     // about -72 dB below a full-scale voice (16384 in bufEcho)

/* REVERB */

#define MAX_REV 1
#define REV_BUF_LEN 5418 // 22050 Hz, int32: the 10 lines of the reverb ;

#define REVB_FDN          8                                     // coupled delay lines of the network
#define REVB_ALLPASS      2                                     // input allpass filters in series
#define REVB_LINES        (REVB_FDN + REVB_ALLPASS)
#define REVB_MAX_LINE     887                                   // longest line, in steps
#define REVB_DIFF_Q15     19661                                 // gain of the input allpass filters: 0.6 (Q15)
#define REVB_RT60_MIN     0.3f                                  // decay time (-60 dB) of duration step 0, in s
#define REVB_RT60_MAX     5.0f                                  // decay time of the top duration step, in s
#define REVB_DUR_SHIFT    8                                     // input shift for the 128 steps of the duration
#define REVB_SHI_STEPS    64                                    // steps of the brightness coder
#define REVB_SHI_SHIFT    9                                     // input shift for the 64 steps of the brightness
#define REVB_DAMP_MAX_Q15 22938                                 // damping at brightness 0: 0.7 (Q15)
#define REVB_IN_SHIFT     8                                     // bus to line input: a full-scale voice gives 2^22, about 30 dB of headroom left in the int32 lines
#define REVB_OUT_RSHIFT   9                                     // output gain: one unit = 6 dB ; a loud voice at a long decay can reach full scale: lower the return.
#define REVB_SILENCE      1024                                  // output below this (about -72 dB below a full-scale voice): the reverb stops

/* tests: a defined TEST_xxx runs its test at start-up (testSetup, tests.cpp) */
//#define TEST_REVERB                                             // reverb test: test_reverb()
//#define REVB_TEST_LOG_LEN 700                                   // reverb test: buffers logged (700 x 11.6 ms = 8.1 s)
#define OLD_TEST
//#define TEST_WSLEDS
//#define TEST_PING
//#define TEST_A
//#define TEST_CPLD                                               // soldering test of the PCB and the CPLD: test_cpld() (coder.cpp), in setup, never returns
//#define TEST_CODERS                                             // coder test: test_coders(), log of the states read by the coder handler
//#define CODER_LOG_LEN     256                                   // coder test: entries of the log (power of 2)
//#define TEST_SYNTH_LEVEL                                        // general level test: test_synth_level(), touch button tb (7) starts every step
//#define TEST_SEQ                                                // sequencer test: every second, the console shows what the clock input of SEQ0 receives (testSeqPrint, tests.cpp)
//#define TEST_IRQ_PROF                                         // interrupt profile: mean and longest time of each handler of pwm_irq_handler (util.cpp), printed every IRQ_PROF_PRINT_MS (testIrqProfPrint, tests.cpp)
#define IRQ_PROF_PRINT_MS 1000                                  // TEST_IRQ_PROF: interval between two console lines (ms)
enum Irq_prof_ids { IRQP_CODER, IRQP_LFO, IRQP_ADSR, IRQP_LFMSCOPE, IRQP_AMPGLIDE, IRQP_FILTGLIDE, IRQP_LEDS, IRQP_TOTAL, IRQ_PROF_NB };
#ifdef TEST_IRQ_PROF
#define IRQ_PROF_ADD(id,d)  do{ irqProfSum[id]+=(d); if((d)>irqProfMax[id]){irqProfMax[id]=(d);} }while(0)
#define IRQ_PROF(id,call)   do{ const uint32_t t0_=time_us_32(); call; const uint32_t d_=time_us_32()-t0_; IRQ_PROF_ADD(id,d_); }while(0)
#define ADSR_PROF_LED    1              // flags of the slowest pass of adsrHandler (miscControls.cpp): the LED of the envelope was set
#define ADSR_PROF_LEVEL  2              // update_inputs of ADSR_SHAPE
#define ADSR_PROF_GATE   4              // update_inputs of ADSR_GATE
#define ADSR_PROF_SCOPE  8              // end of curve: the scope buffer was cleared
#else
#define IRQ_PROF(id,call)   call
#endif

/* sequencer */

#define MAX_SEQ         2
#define SEQ_CHANNEL_NB  4
enum Seq_modes {
        SEQM_UP_FR,
        SEQM_DOWN_FR, 
        SEQM_UD_FR,               
        SEQM_UP_OW,
        SEQM_DOWN_OW,
        SEQM_UD_OW,
        SEQM_DU_OW,
        SEQM_RND_FR,
        SEQM_RND_OW,
        SEQ_MODES_NB
};
// status word of a sequencer (seqStatus, sequencer.cpp): one bit per state ; test: (seqStatus[s] & SEQ_S_xxx_BIT) == SEQ_S_yyy
#define SEQ_S_RUN_BIT   0x01                    // run bit: toggled by the start/stop switch and the start/stop input, cleared at the end of a one-way course
#define SEQ_S_HALTED    0x00
#define SEQ_S_RUNNING   0x01
#define SEQ_S_DIR_BIT   0x02                    // direction of the counter (round-trip modes ; set at the start of every course)
#define SEQ_S_UP        0x00
#define SEQ_S_DOWN      0x02
#define SEQ_TRIG_TLEV   1                       // trigger level of the start/stop and clock inputs (same as ADSR_START_TLEV)
#define SEQ_SEG_STEPS   8                       // steps of a segment: one step coder each in the channel menu
#define SEQ_SEG_NB      4                       // segments of a sequencer
#define SEQ_STEP_NB     (SEQ_SEG_NB*SEQ_SEG_STEPS)
#define SEQ_STEP_SHIFT  __builtin_ctz(SEQ_STEP_NB)              // counter output: step << (15 - SEQ_STEP_SHIFT)
static_assert(SEQ_STEP_NB == (1 << SEQ_STEP_SHIFT), "SEQ_STEP_NB must be a power of 2 (counter output)");
static_assert(SEQ_STEP_NB <= 32, "the RND modes keep the steps of a window in a 32-bit mask (seqRndLeft)");
#define SEQ_CNT_IDLE    0xFF                                    // seqCount before the first step of a course (after a reset or the end of a one-way course)
static_assert(SEQ_STEP_NB < SEQ_CNT_IDLE, "SEQ_CNT_IDLE must not be a count of steps");

#define SEQ_PICTOS_SIZE_W       32
#define SEQ_PICTOS_SIZE_H       16
#define SEQ_PICTOS_BYTES        (((SEQ_PICTOS_SIZE_W) + 7) / 8 * (SEQ_PICTOS_SIZE_H))     // 64
#define SEQ_PICTOS_NB           9
#define SEQ_PICTO_FIRST         10                              // the pictogram of mode m is loaded in the ESP as number SEQ_PICTO_FIRST + m
static_assert(SEQ_PICTOS_NB == SEQ_MODES_NB, "one pictogram per sequencer mode (seqModePict, pictos.cpp, in the order of Seq_modes)");
#define GATE_PICTO              20                              // pictogram of an active gate (gatePict, pictos.cpp), loaded in the ESP with this number
#define GATE_PICTO_W            6
#define GATE_PICTO_H            6
#define GATE_PICTO_BYTES        (((GATE_PICTO_W) + 7) / 8 * (GATE_PICTO_H))     // 6
static_assert(GATE_PICTO >= SEQ_PICTO_FIRST + SEQ_PICTOS_NB, "the gate pictogram must not take the number of a mode pictogram");
#define RUN_PICTO               21                              // pictogram of a running sequencer (runPict, pictos.cpp): a triangle the height of an O of font 1
#define RUN_PICTO_W             8                               // one character cell of font 1 wide: the text after it does not move
#define RUN_PICTO_H             9
#define RUN_PICTO_BYTES         (((RUN_PICTO_W) + 7) / 8 * (RUN_PICTO_H))       // 9
#define MM_UP_PICTO             22                              // mapping menu: triangle pointing up, between the 2 frames (mmUpPict, pictos.cpp)
#define MM_UP_PICTO_W           15                              // base 15, height 8: 2 pixels more on every row
#define MM_UP_PICTO_H           8
#define MM_UP_PICTO_BYTES       (((MM_UP_PICTO_W) + 7) / 8 * (MM_UP_PICTO_H))   // 16
static_assert(MM_UP_PICTO > RUN_PICTO, "the pictogram of the mapping menu must have a number of its own");

/* inputs/outputs */

#define MAX_OUTPUT_OBJ          (MAX_VOICES+MAX_LFO+MAX_ADSR+MAX_TBUT+MAX_LFM+MAX_SEQ)
//#define MAX_OUTPUTS_PER_OBJ     8
//#define MAX_OUTPUTS             (MAX_OUTPUT_OBJ*MAX_OUTPUTS_PER_OBJ)
#define MAX_OUTPUTS_REAL        (TOTAL_VOICES_OUTPUTS_NB+TOTAL_LFO_OUTPUTS_NB+TOTAL_ADSR_OUTPUTS_NB+TOTAL_TBUT_OUTPUTS_NB+TOTAL_LFM_OUTPUTS_NB+TOTAL_SEQ_OUTPUTS_NB)
#define MAX_INPUT_OBJ           (MAX_VOICES+MAX_LFO+MAX_ADSR+MAX_TBUT+MAX_LFM+MAX_REV+MAX_ECHO)

#define TOTAL_INPUTS_REAL       (TOTAL_VOICES_INPUTS_NB+TOTAL_LFO_INPUTS_NB+TOTAL_ADSR_INPUTS_NB+TOTAL_LFM_INPUTS_NB+TOTAL_REV_INPUTS_NB+TOTAL_ECHO_INPUTS_NB+TOTAL_SEQ_INPUTS_NB)
#define TOTAL_INPUTS_ID_REAL    (TOTAL_INPUTS_REAL+1)
#define NO_LINK                 (-1)
#define OBJ_IO_NAME_LEN         5
#define IN_OUT_NAME_LEN         10

#define MAX_ATT_CODER_VAL       256                                 // attenuator coder: 0..256 ; at 256 the input goes through whole (power of 2: the product is shifted)
#define MAX_ATT_CODER_SHIFT     __builtin_ctz(MAX_ATT_CODER_VAL)    // input * attenuator >> MAX_ATT_CODER_SHIFT
static_assert(MAX_ATT_CODER_VAL == (1 << MAX_ATT_CODER_SHIFT), "MAX_ATT_CODER_VAL must be a power of 2");
#define MAX_CODER_VAL           (MAX_ATT_CODER_VAL-1)               // standard base coder: 0..255, used shifted by CODER_BASE_SHIFT
#define CODER_BASE_SHIFT (15 - MAX_ATT_CODER_SHIFT)   // maps an N-bit base coder onto the same signed 16-bit scale as the attenuated term
static_assert(CODER_BASE_SHIFT > 0 && CODER_BASE_SHIFT < 15, "MAX_ATT_CODER_SHIFT out of the range CODER_BASE_SHIFT can handle");

#define NO_ATTENUATION_SHIFT    15
//#define NO_ATTENUATION_VALUE    0x7fff
#define FULL_ATTENUATION_VALUE  0x0000

#define BASIC_WAVES_NB 6

/* Objects */

typedef enum {
#define Z(name,text) name,    
#include "objects.def"
        OBJECT_TYPES_NB
#undef Z
}  objects;

#define OBJECTS_NAME_LEN 8

// ****** inputs ******

typedef enum {
#define X(name,text) name,    
#include "vces_inputs_names.def"
        VOICES_INPUTS_NB
#define TOTAL_VOICES_INPUTS_NB (VOICES_INPUTS_NB*MAX_VOICES)
#undef X
}  Vces_inputs_names;

typedef enum {
#define X(name,text) name,    
#include "lfos_inputs_names.def"
        LFO_INPUTS_NB
#define TOTAL_LFO_INPUTS_NB (LFO_INPUTS_NB*MAX_LFO)          
#undef X
}  Lfo_inputs_names;

typedef enum {
#define X(name,text) name,    
#include "adsr_inputs_names.def"
        ADSR_INPUTS_NB 
#define TOTAL_ADSR_INPUTS_NB (ADSR_INPUTS_NB*MAX_ADSR)         
#undef X
}  Adsr_inputs_names;

typedef enum {                  // update type of a control input: the case of update_inputs that computes it (ctl_input_update_type)
#define X(name,text) name,    
#include "update_types.def"
        UPDATE_TYPES_NB          
#undef X
}  Update_types;

typedef enum {
#define X(name,text) name,    
#include "lfm_inputs_names.def"
        LFM_INPUTS_NB
#define TOTAL_LFM_INPUTS_NB (LFM_INPUTS_NB*MAX_LFM)          
#undef X
}  Lfm_inputs_names;

typedef enum {
#define X(name,text) name,    
#include "rev_inputs_names.def"
        REVB_INPUTS_NB 
#define TOTAL_REV_INPUTS_NB (REVB_INPUTS_NB*MAX_REV)         
#undef X
}  Rev_inputs_names;

typedef enum {
#define X(name,text) name,    
#include "echo_inputs_names.def"
        ECHO_INPUTS_NB
#define TOTAL_ECHO_INPUTS_NB (ECHO_INPUTS_NB*MAX_ECHO)          
#undef X
}  Echo_inputs_names;

typedef enum{
#define X(name,text) name,
#include "sequencer_inputs_names.def"
        SEQ_I_NB
#define SEQ_INPUTS_NB SEQ_I_NB                          // one input per name ; becomes (SEQ_I_NB-1+SEQ_CHANNEL_NB) when the channel level inputs (SEQ_CL) come back
#define TOTAL_SEQ_INPUTS_NB (SEQ_INPUTS_NB*MAX_SEQ)
#undef X
} Seq_inputs_names;

// ****** outputs ******

typedef enum {
#define X(name,text) name,    
#include "lfos_outputs_names.def"
        LFO_OUTPUTS_NB
#define TOTAL_LFO_OUTPUTS_NB (LFO_OUTPUTS_NB*MAX_LFO)          
#undef X
}  Lfo_outputs_names;

typedef enum {
#define X(name,text) name,    
#include "adsr_outputs_names.def"
        ADSR_OUTPUTS_NB
#define TOTAL_ADSR_OUTPUTS_NB (ADSR_OUTPUTS_NB*MAX_ADSR)          
#undef X
}  Adsr_outputs_names;

typedef enum {
#define X(name,text) name,    
#include "vces_outputs_names.def"
        VCES_OUTPUTS_NB 
#define TOTAL_VOICES_OUTPUTS_NB (VCES_OUTPUTS_NB*MAX_VOICES)         
#undef X
}  Vces_outputs_names;

typedef enum {
#define X(name,text) name,    
#include "tbut_outputs_names.def"
        TBUT_OUTPUTS_NB
#define TOTAL_TBUT_OUTPUTS_NB (TBUT_OUTPUTS_NB*MAX_TBUT)         
#undef X
}  Tbut_outputs_names;

typedef enum {
#define X(name,text) name,    
#include "lfm_outputs_names.def"
        LFM_OUTPUTS_NB 
#define TOTAL_LFM_OUTPUTS_NB (LFM_OUTPUTS_NB*MAX_LFM)         
#undef X
}  Lfm_outputs_names;

typedef enum {
#define X(name,text) name,
#include "sequencer_outputs_names.def"
        SEQ_O_NB
#define SEQ_OUTPUTS_NB (SEQ_O_NB-2+SEQ_CHANNEL_NB*2)    // SEQ_CH_VALUE and SEQ_GEN_GATE: one output per channel ; the other names: one output each
#define TOTAL_SEQ_OUTPUTS_NB (SEQ_OUTPUTS_NB*MAX_SEQ)
#undef X
}  Seq_outputs_names;

// order of the outputs of a sequencer (index in seq_ctl_output_id[seq][]): the values of the channels, the gates of the channels, then the other outputs
#define SEQ_OUT_VALUE(ch)   (ch)                                    // SEQ_CH_VALUE of channel ch
#define SEQ_OUT_GATE(ch)    (SEQ_CHANNEL_NB+(ch))                   // SEQ_GEN_GATE of channel ch
#define SEQ_OUT_MISC(e)     (2*SEQ_CHANNEL_NB+(e)-SEQ_COUNTER_RESET)  // e: SEQ_COUNTER_RESET and the names after it
static_assert(SEQ_CH_VALUE==0 && SEQ_GEN_GATE==1 && SEQ_COUNTER_RESET==2, "SEQ_OUT_xxx assume this order in sequencer_outputs_names.def");
static_assert(MAX_SEQ<=10 && SEQ_CHANNEL_NB<=10, "the names of the sequencer outputs hold one digit for the sequencer and one for the channel");


// ****** basics waves codes ******

#define FIRST_WAVE W_SINUS
#define LAST_WAVE W_SQUARE 

#define PIN_DCDC_PSM_CTRL 23        // to set the DCDC in PSM mode for less audio noise

/* display */

// link to the ESP32 display: packets, orders, codes in the texts, fonts, palette, RGB565() and COL_xxx colours
// are in protocole_serie_esp.h, shared with the ESP32 program (folder of the ESP32 project, see CMakeLists.txt)
#include "protocole_serie_esp.h"
static_assert(COLNB == LNK_PAL_NB, "the LED colours (colPal) and the palette of the screen have the same numbers");

//#define ST7789

#define TFT_W 320
#define TFT_H 240

#ifdef ST7789

#define DISP_PIN_SCK   18
#define DISP_PIN_MOSI  19
#define DISP_PIN_CS    17
#define DISP_SPEED     ST7789_SPI_SPEED

#define CHAR_W  12      // ST7789 font 12x12: character cell width (pixels, size 1)
#define CHAR_H  12      // ST7789 font 12x12: character cell height

// le dma utilise l'irq1 ; l'irq 0 est utilisée par le dma de l'i2s

#define ST7789_PIN_DC    16
#define ST7789_PIN_RST   20
#define ST7789_PIN_BL    21

#endif  // ST7789

#ifndef ST7789

// Câblage : Pico GP16 vers P3 IO35, P3 IO22 vers Pico GP18, et GND vers GND (protocole_serie_esp.h, section 1)

#define DISP_UART      uart0
#define DISP_PIN_TX    16       // to the ESP32 IO35 (its UART RX)
#define DISP_PIN_CTS   18       // from the ESP32 IO22 (high: ESP32 cannot receive)
#define DISP_PIN_RX    17       // reserved: data from the ESP32 (config reads), not wired yet
#define DISP_SPEED     LNK_UART_BAUD

#define CHAR_W  LNK_FONT16_W    // ESP32 font 1 (8 x 16): character cell width (pixels)
#define CHAR_H  LNK_FONT16_H    // ESP32 font 1: character cell height

// Buffer sizes of the Pico (whole packets: header + orders + sum)
#define LNK_SMALL_BUF_SIZE  (LNK_PKT_HDR + 4 * LNK_HDR_SIZE + 4 + 1 + 4 + LNK_TEXT_MAX + 1)                // K+P+A+T: 185
#define LNK_GRAPH_BUF_SIZE  (LNK_PKT_HDR + LNK_HDR_SIZE + LNK_GRAPH_MAX_PIX * LNK_GRAPH_PIX_SIZE + 1)      // 1927
#define LNK_NB_SMALL_BUF    3     // one being sent, one waiting, one being filled

#define LNK_ICON_BUF_SIZE   (LNK_PKT_HDR + LNK_HDR_SIZE + 3 + LNK_ICON_MAX_BYTES + 1)                      // 522

// Timing of the Pico
#define LNK_WAIT_TIMEOUT_US 100000    // ESP silent this long: packets dropped until it is ready again
#define LNK_POLL_US         100       // polling step while waiting (sound kept running)

#endif  //  ndef ST7789

#define LINE_SIZE           (TFT_W/CHAR_W)      // characters per line at size 1

// LEDs of the strip (WS2812): every block must hold its objects, and the whole strip NBLEDS
static_assert(ADSR_WS_2SHOW <= MAX_ADSR && LFOS_WS_2SHOW <= MAX_LFO && TB_WS_2SHOW <= MAX_TBUT, "more LEDs than objects");
static_assert(MUTE_TBUT < TB_WS_2SHOW && SEQ_TBUT < TB_WS_2SHOW, "the mute and sequencer touch buttons must have a LED");
//static_assert(SEQ_FIRST_LED + MAX_SEQ*SEQ_WS_2SHOW <= NBLEDS, "the LEDs of the sequencers go beyond NBLEDS");
#if ((SEQ_FIRST_LED + MAX_SEQ*SEQ_WS_2SHOW) > NBLEDS)
#warning "the LEDs of the sequencers go beyond NBLEDS"
#endif

#endif  // _CONST_H_
