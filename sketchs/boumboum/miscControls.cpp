#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "pico/stdlib.h"
#include "const.h"
#include "util.h"
#include "miscControls.h"
#include "input_tables_management.h"
#include "frequences.h"
#include "sound_level_management.h"
#include "hardware/sync.h"
#include "hardware/dma.h"
#include <math.h>

// clear of n 32-bit words in RAM, called by echoProcess and revbProcess (fillVoices)
// memset is in flash: the volatile pointer keeps the compiler from turning this loop into a call to memset
static void __not_in_flash_func(ramClear32)(int32_t* p,uint32_t n)
{
    volatile int32_t* w=p;
    for(uint32_t i=0;i<n;i++){w[i]=0;}
}





/* ******* touchButtons ******* */

extern volatile bool* coderTouchB;
volatile bool tbut[MAX_TBUT];

int16_t  tbut_ctl_output_id[MAX_TBUT][TBUT_OUTPUTS_NB];

/* *******  lf_mixers  ******** */

uint16_t lfmCoder[LFM_INPUTS_NB][MAX_LFM];                  // 8 bits basic coder value before 16 bits extension
uint16_t lfmCoderAtt[LFM_INPUTS_NB][MAX_LFM];               // 8 bits input attenuator value
int16_t  intermediateOutputValues[MAX_LFM];                 // outputValue before genAtt Attenuation
int32_t  lfmGenAttValue[MAX_LFM];                           // outputValue Attenuation
int16_t  lfmOutputValues[MAX_LFM];
uint8_t  lfmInputType[LFM_INPUTS_NB][MAX_LFM];
int16_t  lfm_ctl_input_id[LFM_INPUTS_NB][MAX_LFM];
int16_t  lfm_ctl_output_id[LFM_OUTPUTS_NB][MAX_LFM];
uint8_t  lfmCh[]={'_','\\','/'};
int32_t  lfmScopeBufReal[MAX_LFM*LFM_SCOPE_BUFFER_LEN];
uint16_t lfmScopeBufPtr[MAX_LFM];
bool     lfmScopeDisp[MAX_LFM];

uint32_t    lfmTime=0;                     
uint32_t    lfmScopeTimingInterval=1000/LFM_SAMPLE_PERIOD_MS;

extern uint16_t* lfmVar[];

static_assert(sizeof(lfmCoder[0][0]) == 2, "CODER_BASE_SHIFT assumes lfmCoder is 16-bit; update the shift if the type changes or create a new parameter");

// ************************* echo ****************************

uint16_t echoCoderDur[MAX_ECHO];                                // retard entre son et répétition 0=20ms 127=1s
uint16_t echoCoderInj[MAX_ECHO];                                // part ré-injectée 0=1 répétition 63=plein
uint16_t echoCoderRet[MAX_ECHO];                                // volume d'écho dans la sortie (0=off env 1.1dB/cran max 63)
uint16_t echoCoderDurAtt[MAX_ECHO];
uint16_t echoCoderInjAtt[MAX_ECHO];
uint16_t echoCoderRetAtt[MAX_ECHO];
        
int16_t echo_ctl_input_id[ECHO_INPUTS_NB][MAX_ECHO];

int16_t       bufEcho[MAX_ECHO][ECHO_BUF_LEN] __attribute__((aligned(4)));    // delay line: the last second of the echo input, at 22050 Hz
int32_t       echoBus[MAX_ECHO][ECHO_STEPS];                    // sum of the voices sent to the echo during the current audio buffer, at 22050 Hz
volatile bool echoBusUsed[MAX_ECHO];                            // set by fillVoiceBuffer_mono when a voice has sent something

// values computed by setEcho (menu or 1 kHz interrupt), read once per audio buffer by echoProcess
static volatile int32_t echoDelay[MAX_ECHO];                    // delay in steps (22050 Hz)
static volatile int32_t echoFb[MAX_ECHO];                       // feedback, Q15
static volatile int32_t echoRet[MAX_ECHO];                      // return level, 0..32767

static EchoState echoSt[MAX_ECHO];
static int       echoDmaChan = -1;
static uint32_t  echoZero = 0;                                  // source of the DMA clear: static, it must outlive the transfer

// ************************** reverb *************************

uint16_t revbCoderDur[MAX_REV];
uint16_t revbCoderShi[MAX_REV];
uint16_t revbCoderRet[MAX_REV];
uint16_t revbCoderDurAtt[MAX_REV];
uint16_t revbCoderShiAtt[MAX_REV];
uint16_t revbCoderRetAtt[MAX_REV];

int16_t rev_ctl_input_id[REVB_INPUTS_NB][MAX_REV];

int32_t       bufReverb[MAX_REV][REV_BUF_LEN];                  // the 10 lines of the reverb (int32: no clipping inside the lines), each in its own slice, at 22050 Hz
int32_t       revbBus[MAX_REV][ECHO_STEPS];                     // sum of the voices sent to the reverb during the current audio buffer, at 22050 Hz
volatile bool revbBusUsed[MAX_REV];                             // set by fillVoiceBuffer_mono when a voice has sent something

/* *******  extern  ******** */

extern volatile uint32_t millisCounter;
extern bool             setupComplete;
extern int16_t          ctl_input_val[TOTAL_INPUTS_ID_REAL];
extern int16_t          ctl_output_id_chain[];
//extern uint16_t         waveLevel[];
extern const uint32_t   yTableQ16[];
extern Voice            voices[MAX_VOICES];


extern const uint32_t yTableQ16[DUR_ECH_NB] = {
//1,2,3,4,5,7,8,10,11,13,15,18,21,24,27,31,35,39,44,49,55,62,69,76,84,93,103,114,125,137,151,165,181,197,215,235,256,278,302,328,356,
//386,418,452,488,527,569,614,661,712,766,824,886,952,1021,1096,1175,1259,1348,1443,1544,1651,1765,1886,2014,2149,2293,2445,2606,2777,
//2957,3148,3350,3564,3790,4028,4281,4547,4828,5124,5438,5768,6116,6483,6871,7279,7709,8162,8639,9141,9669,10226,10811,11427,12074,
//12755,13471,14223,15014,15845,16717,17634,18596,19606,20666,21778,22946,24170,25454,26801,28213,29693,31245,32870,34574,36358,
//38227,40184,42233,44379,46624,48974,51434,54007,56698,59514,62458,65532
1,2,2,3,4,4,5,6,7,8,9,10,11,12,14,15,17,18,20,22,24,26,29,31,34,36,39,42,46,49,53,57,61,66,
71,76,81,86,92,98,105,112,119,127,135,143,152,162,172,182,193,204,216,229,242,256,271,286,302,318,336,354,373,394,414,436,459,483,508,535,
562,591,620,652,684,718,753,790,829,869,911,954,999,1047,1096,1147,1201,1256,1314,1374,1437,1502,1570,1640,1713,1789,1868,1951,2036,2125,
2217,2313,2412,2515,2622,2734,2849,2969,3093,3222,3356,3495,3638,3788,3942,4103,4269,4441,4620,4804,4996,5195,5400,5613,5834,6062,6298,6543
};


/* ******** irq buttons ******** */

void irq_button_init(uint8_t pin)
{
    gpio_init(pin);gpio_set_function(pin, GPIO_FUNC_SIO);gpio_set_dir(pin,GPIO_IN);
    gpio_init(BUT_VCC_PIN);gpio_set_function(BUT_VCC_PIN, GPIO_FUNC_SIO);gpio_set_dir(BUT_VCC_PIN,GPIO_OUT);
    gpio_put(BUT_VCC_PIN,LOW);sleep_ms(100);gpio_put(BUT_VCC_PIN,HIGH);
    gpio_irq_init(pin);  // après  init_global_dma_irq();
}

void emergency_button_init(uint8_t pin)
{
    gpio_init(pin);gpio_set_function(pin, GPIO_FUNC_SIO);gpio_set_dir(pin,GPIO_IN);
}

/* ******** polled with coders buttons ******** */

void __not_in_flash_func(touch_button_handler)(uint8_t touchButtonNb,bool* touchButtonValue,volatile bool* coderTouchB)
{
            *touchButtonValue=!(*touchButtonValue);
            if(*touchButtonValue) tbut[touchButtonNb]=!tbut[touchButtonNb];   // toggled at every touch (not at the release)
            int16_t in_bool_id=ctl_output_id_chain[tbut_ctl_output_id[touchButtonNb][0]];
            //printf("c:%u csw:%u id:%i\n",touchButtonNb,*touchButtonValue,in_bool_id);
            
            if (__builtin_expect(in_bool_id != NO_LINK, 0)){     
                update_inputs(in_bool_id,(*touchButtonValue) ? 0x7fff : 0);     // gate: 0x7fff while touched, 0 when released (same format as ADSR_GATE)
            }
        
            if(coderTouchB!=nullptr){
                coderTouchB[touchButtonNb]=*touchButtonValue;
            }
}

void touch_buttons_init(){
    for(uint8_t t=0;t<MAX_TBUT;t++){
        tbut[t]=false;
    }
}


/* ******  lf mixers  ****** */
//
// every change of a coder goes through setLfmCoders ; every change of an input value goes through setLfm (called by update_inputs)
// 
//
// current features : input 0 gen level ; 1,2,3 mixed inputs 
//                  every input has 1 level coder (captured as 0-255 ; extended to 16 bits)
//                  every input has 1 att coder (captured as 0-255 ; stored unchanged)
//                  all inputs are int16_t                 
//                  every input with a type : 0 lin , 1 log , 2 inv log (code for log to be added)
// log mode to be discussed (currently lin only - use 2 tables to convert lin to log or ilog ; where should the conversion be done? )
// 
// 
//

void lf_mixer_init()
{
    printf("%u lfm init\n",MAX_LFM);
    for(uint8_t lfm=0;lfm<MAX_LFM;lfm++){
        for(uint8_t inp=0;inp<LFM_INPUTS_NB;inp++){   
            lfmCoder[inp][lfm]=0;
            lfmCoderAtt[inp][lfm]=0;
            lfmInputType[inp][lfm]=0;
        }
        intermediateOutputValues[lfm]=0;
        lfmGenAttValue[lfm]=0;
        lfmOutputValues[lfm]=0;
        lfmScopeBufPtr[lfm]=0;
    }
}

static_assert(LFM_INPUTS_NB>=4,"setLfm needs 4 inputs (0 to 3)");

static volatile uint8_t lfmDepth=0;
#define LFM_LEV_PROD_SHIFT  31      // product of 2 amplitudes Q16 (unity 0x7fff << 16): >> 16 back to Q16, >> 15 for the unity 0x7fff
// compute only: from the stored coders and the stored values of the inputs
void __not_in_flash_func(setLfm)(uint8_t lfm)
{
    if(++lfmDepth>LFM_MAX_DEPTH){lfmDepth--;printf("setLfm recursion lfm:%u\n",lfm);return;}

    // ---- general gain: base coder + attenuated input 0 ----
    lfmGenAttValue[lfm] =                                                   // lfmGen int32 ; lfmCoder uint16 ; input value int16 ; lfmCoderAtt uint16
        (lfmCoder[0][lfm]<<CODER_BASE_SHIFT) +
        ((ctl_input_val[lfm_ctl_input_id[0][lfm]] * lfmCoderAtt[0][lfm]) >> MAX_ATT_CODER_SHIFT);

    // ---- base coders sum of the inputs 1-3 ----
    // (worst case 3 * 0xff << 7 = 0x017e80)
    int32_t v0 = (lfmCoder[1][lfm] + lfmCoder[2][lfm] + lfmCoder[3][lfm])
                 << (CODER_BASE_SHIFT);

    // ---- attenuated inputs sum ----
    // (worst case: 3 * 0x7fff * 0xff = 0x017e7d03, it fits in 32 bits)
    int32_t v1 = ((int32_t)ctl_input_val[lfm_ctl_input_id[1][lfm]] * lfmCoderAtt[1][lfm]
                + (int32_t)ctl_input_val[lfm_ctl_input_id[2][lfm]] * lfmCoderAtt[2][lfm]
                + (int32_t)ctl_input_val[lfm_ctl_input_id[3][lfm]] * lfmCoderAtt[3][lfm]) >> MAX_ATT_CODER_SHIFT;

    // ---- intermediate value, clipped to 16 bits ----
    int32_t iv = v0 + v1;
    if (iv > INT16_MAX) iv = INT16_MAX;
    if (iv < INT16_MIN) iv = INT16_MIN;
    intermediateOutputValues[lfm] = (int16_t)iv;

    // ---- apply the general gain ----
    iv = (iv * lfmGenAttValue[lfm]) >> 15;

    // ---- high ovf (+32767) ----
    uint32_t carry_hi = (iv <= 0x7FFF);
    iv = (iv & -carry_hi) | (0x7FFF & ~(-carry_hi));

    // ---- low ovf (-32768) ----
    uint32_t carry_lo = (iv >= -0x8000);
    iv = (iv & -carry_lo) | (-0x8000 & ~(-carry_lo));

    lfmOutputValues[lfm] = (int16_t)iv;

    update_inputs(ctl_output_id_chain[lfm_ctl_output_id[LMUXO][lfm]],lfmOutputValues[lfm]);

    // ---- level output (LMUXL): mix and gain read as level positions, the gain multiplies their amplitudes (law LAW_VOL) ----
    // a product of amplitudes is a sum in dB: the depth of a modulation in dB does not depend on the gain (an ADSR on input 0: a VCA)
    // computed only when an input is connected to it
    const int16_t levChain=ctl_output_id_chain[lfm_ctl_output_id[LMUXL][lfm]];
    if(levChain!=NO_LINK){
        const int64_t p=(int64_t)levelLaw(LAW_VOL,intermediateOutputValues[lfm])*levelLaw(LAW_VOL,lfmGenAttValue[lfm]);   // Q16 x Q16, unity LEVEL_UNITY_Q16 each (levelLaw clips the positions)
        update_inputs(levChain,(int16_t)levelPosQ16(LAW_VOL,(int32_t)(p>>LFM_LEV_PROD_SHIFT)));
    }

    lfmDepth--;
}

// load the coders of an input (0 = general gain, 1-3 = mixed inputs), then compute the output
void __not_in_flash_func(setLfmCoders)(uint8_t lfm,uint8_t inp,uint16_t coder,uint16_t coderAtt)
{
    const uint32_t irq=save_and_disable_interrupts();                       // the interrupt that updates the inputs computes the same output: no interleaving
    lfmCoder[inp][lfm]    = coder;
    lfmCoderAtt[inp][lfm] = coderAtt;
    setLfm(lfm);
    restore_interrupts(irq);
}

void __not_in_flash_func(lfmScopeHandler)()
{
    if((millisCounter-lfmTime)>lfmScopeTimingInterval && setupComplete){
        lfmTime=millisCounter;
        for(uint8_t l=0;l<MAX_LFM;l++){
            uint16_t* lp=&lfmScopeBufPtr[l];
            lfmScopeBufReal[l*LFM_SCOPE_BUFFER_LEN+*lp]=lfmOutputValues[l];
            //printf(" %l",lfmOutputValues[l]);
            (*lp)++;
            if(__builtin_expect(*lp>=LFM_SCOPE_BUFFER_LEN,0)){*lp=0;lfmScopeDisp[l]=true;}
        }
        //uint8_t l=1;printf("l:%u %i\n",l,lfmOutputValues[l]);
    }
    //printf("\n");
}

void disp_lfm(uint8_t lfm,char* t)
{
    if(t!=nullptr){printf("%s",t);}
    uint8_t maxLfm=lfm;
    uint8_t minLfm=lfm;
    if(lfm>MAX_LFM){
        maxLfm=MAX_LFM-1;
        minLfm=0;
    } 

    printf("\nlf_mux   c0   ca0  (id)    c1   ca1  (id)    c2   ca2  (id)   iov (id)\n");
    for(uint8_t i=minLfm;i<=maxLfm;i++){
        printf("m%i:  ",i);
        for(uint8_t j=0;j<LFM_INPUTS_NB;j++){
            printf(" %5i",lfmVar[j*2][i]);
            printf(" %5i(%4i)",lfmVar[j*2+1][i],lfm_ctl_input_id[j][i]);
        }
        printf(" %-5i %i\n",intermediateOutputValues[i],lfm_ctl_output_id[0][i]);
    }
    if(lfm>MAX_LFM){printf("\n");}
}

void disp_lfm(uint8_t lfm){
    disp_lfm(lfm,nullptr);
}

/* ****** reverb/echo ****** */

// table of the echo, built once by fillEchoTables (the send and return levels follow the law LAW_FX: levelLaw, sound_level_management.cpp):
// echoFbTab:    feedback (Q15), on a log scale of the loss per repetition: from ECHO_FB_STEP1_DB at step 1 down to the loss of ECHO_FB_MAX_Q15 at the top step,
//               so every step multiplies the number of audible repetitions by the same ratio
static int16_t  echoFbTab[ECHO_INJ_STEPS];

static void fillEchoTables()
{
    const float lossMin = -20.0f * log10f((float)ECHO_FB_MAX_Q15 / 32768.0f);                      // loss per repetition at the top step (0.9 dB for 0.9)
    echoFbTab[0] = 0;                                                                               // step 0: no feedback, a single repetition
    for (uint8_t k = 1; k < ECHO_INJ_STEPS; k++) {
        const float loss = ECHO_FB_STEP1_DB * powf(lossMin / ECHO_FB_STEP1_DB, (float)(k - 1) / (float)(ECHO_INJ_STEPS - 2));
        echoFbTab[k] = (int16_t)roundf(32768.0f * powf(10.0f, -loss / 20.0f));
    }
}

// ************************* reverb ****************************
// 2 allpass filters in series spread the input (they blur the arrival times without changing the level of any frequency), then a
// network of 8 coupled delay lines: the outputs of the 8 lines are mixed together before they go back in (each line receives its own
// output minus a quarter of the sum of the 8), so every line feeds the 7 others; all at 22050 Hz, the 10 lines share bufReverb (int32: no clipping inside the lines), each in its own slice

static const uint16_t revbLen[REVB_LINES] = {
    397, 461, 547, 613, 683, 739, 811, 887,                     // network lines (prime numbers: no common resonance)
    113, 167                                                    // input allpass filters
};
static uint16_t revbOff[REVB_LINES];                            // start of the slice of every line in bufReverb, set by effects_init

// values computed by setRevb (menu or 1 kHz interrupt), read once per audio buffer by revbProcess
static volatile int32_t revbDurStep[MAX_REV];                   // duration step 0..DUR_ECH_NB-1: revbProcess turns it into the 8 feedbacks
static volatile int32_t revbDamp[MAX_REV];                      // damping of the network lines, Q15 (0 = bright)
static volatile int32_t revbRet[MAX_REV];                       // return level, 0..32767

enum { REVB_IDLE, REVB_RUNNING };

struct RevbState {
    uint8_t  state;                                             // REVB_IDLE: bufReverb is clean, nothing computed
    int32_t  durStep;                                           // duration step for which g[] was computed (-1: none)
    uint16_t idx[REVB_LINES];                                   // read/write position of every line in its slice
    int32_t  f[REVB_FDN];                                       // state of the damping low-pass of every network line
    int32_t  g[REVB_FDN];                                       // feedback of every network line, Q15
    int32_t  retLast;                                           // return level reached at the end of the previous buffer
    int32_t  yLast;                                             // last output step, for the interpolation back to 44100 Hz
    int32_t  silent;                                            // steps of output below REVB_SILENCE since the last send
};
static RevbState revbSt[MAX_REV];

// p / 32768 rounded toward 0: a plain >> 15 rounds toward minus infinity, so small negative values never reach 0
// and a delay line would keep a permanent small residue (used by the echo)
static inline int32_t q15ToZero(int32_t p)
{
    return (p + ((p >> 31) & 32767)) >> 15;
}

// init of the effects: coders at 0, delay lines and states cleared, values computed
// to call after the tables (fillDur, fillAmplIncr) and the inputs (objects_table_init): the input ids are not touched here
void effects_init()
{
    fillEchoTables();                                           // before setEcho, setRevb and the voice sends, which read them

    uint16_t off = 0;
    for (uint8_t l = 0; l < REVB_LINES; l++) { revbOff[l] = off; off += revbLen[l]; }
    if (off > REV_BUF_LEN) { system_error("revb buf len", off); }          // short message: it is drawn on the display

    for (uint8_t r = 0; r < MAX_REV; r++) {
        revbCoderDur[r]    = 0;
        revbCoderShi[r]    = 0;
        revbCoderRet[r]    = 0;
        revbCoderDurAtt[r] = 0;
        revbCoderShiAtt[r] = 0;
        revbCoderRetAtt[r] = 0;
        memset(&revbSt[r], 0, sizeof(RevbState));
        revbSt[r].state   = REVB_IDLE;                          // bufReverb is cleared below
        revbSt[r].durStep = -1;
        revbBusUsed[r]    = false;
        setRevb(r);
    }
    memset(bufReverb, 0x00, sizeof(bufReverb));
    memset(revbBus, 0x00, sizeof(revbBus));

    if (echoDmaChan < 0) { echoDmaChan = dma_claim_unused_channel(true); }
    for (uint8_t e = 0; e < MAX_ECHO; e++) {
        echoCoderDur[e]    = 0;
        echoCoderInj[e]    = 0;
        echoCoderRet[e]    = 0;
        echoCoderDurAtt[e] = 0;
        echoCoderInjAtt[e] = 0;
        echoCoderRetAtt[e] = 0;
        memset(&echoSt[e], 0, sizeof(EchoState));
        echoSt[e].state   = ECHO_IDLE;                          // bufEcho is cleared below
        echoSt[e].fadePos = ECHO_FADE_LEN;
        echoBusUsed[e]    = false;
        setEcho(e);
    }
    memset(bufEcho, 0x00, sizeof(bufEcho));
    memset(echoBus, 0x00, sizeof(echoBus));

    for (uint8_t v = 0; v < MAX_VOICES; v++) { setVoiceEcho(&voices[v]); setVoiceRevb(&voices[v]); }
    printf("effects_init: %u echo, delay %ld steps (%ld ms), dma %d ; %u reverb, %u of %u steps used\n",
           (unsigned)MAX_ECHO, (long)echoDelay[0], (long)(echoDelay[0] * 1000 / 22050), echoDmaChan, (unsigned)MAX_REV, (unsigned)off, (unsigned)REV_BUF_LEN);
}

static inline int32_t sat32(int64_t x)
{
    return (x > INT32_MAX) ? INT32_MAX : ((x < INT32_MIN) ? INT32_MIN : (int32_t)x);
}

// level of a send or return, 0..0x7fff: position of the coder + attenuated input, then the law LAW_FX (as the wave levels of setVoiceAmpl)
static inline int32_t echoLevel(int32_t coder, int32_t att, int16_t input)
{
    if (coder < 0) coder = 0;
    if (coder > LEVEL_STEPS - 1) coder = LEVEL_STEPS - 1;
    const int32_t pos = ctlCombine(coder << LEVEL_POS_SHIFT, att, input, 0, 0, LEVEL_POS_MAX);   // the input is added to the position
    return levelLaw(LAW_FX, pos) >> 16;                                 // the sends and returns stay on the 0..0x7fff scale
}
// compute: delay, feedback and return of an echo, from the stored coders and the stored values of its inputs
void __not_in_flash_func(setEcho)(uint8_t echo)
{
    if (echo >= MAX_ECHO) return;

    const int32_t n = ctlCombine(echoCoderDur[echo], echoCoderDurAtt[echo], ctl_input_val[echo_ctl_input_id[ECHD][echo]], ECHO_DUR_SHIFT, 0, DUR_ECH_NB - 1);
    int32_t d = ECHO_MIN_DELAY + (int32_t)(((uint32_t)yTableQ16[n] * (uint32_t)(ECHO_BUF_LEN - ECHO_MIN_DELAY)) / yTableQ16[DUR_ECH_NB - 1]);
    if (d > ECHO_BUF_LEN - 1) d = ECHO_BUF_LEN - 1;             // the read index must never be the write index
    echoDelay[echo] = d;

    const int32_t i = ctlCombine(echoCoderInj[echo], echoCoderInjAtt[echo], ctl_input_val[echo_ctl_input_id[ECHI][echo]], ECHO_INJ_SHIFT, 0, ECHO_INJ_STEPS - 1);
    echoFb[echo] = echoFbTab[i];

    echoRet[echo] = echoLevel(echoCoderRet[echo], echoCoderRetAtt[echo], ctl_input_val[echo_ctl_input_id[ECHR][echo]]);
}

// load the coders of an echo, then compute it (same model as setVoiceAmplCoders)
void __not_in_flash_func(setEchoCoder)(uint8_t echo, uint16_t coderDur, uint16_t coderDurA,  uint16_t coderInj, uint16_t coderInjA, uint16_t coderRet,uint16_t coderRetA)
{
    if (echo >= MAX_ECHO) return;
    const uint32_t irq = save_and_disable_interrupts();         // the interrupt that updates the inputs computes the same values: no interleaving
    echoCoderDur[echo]    = coderDur;
    echoCoderInj[echo]    = coderInj;
    echoCoderRet[echo]    = coderRet;
    echoCoderDurAtt[echo] = coderDurA;
    echoCoderInjAtt[echo] = coderInjA;
    echoCoderRetAtt[echo] = coderRetA;
    setEcho(echo);
    restore_interrupts(irq);
}

// compute: the echo send level of a voice, from its stored coders and the stored value of its input
void __not_in_flash_func(setVoiceEcho)(Voice* v)
{
    v->echoLevel = (int16_t)echoLevel(v->coderEcho, v->coderEchoAtt, ctl_input_val[v->voice_ctl_input_id[VECH]]);
}

// load the echo send coders of a voice, then compute its send level
void __not_in_flash_func(setVoiceEchoCoders)(Voice* v, uint16_t coder, uint16_t coderAtt)
{
    const uint32_t irq = save_and_disable_interrupts();
    v->coderEcho    = (int16_t)coder;
    v->coderEchoAtt = (int16_t)coderAtt;
    setVoiceEcho(v);
    restore_interrupts(irq);
}

// clear of bufEcho by DMA, the CPU does not wait: returns true once bufEcho is clean (the echo is then ECHO_IDLE)
static bool __not_in_flash_func(echoClearService)(uint8_t echo)
{
    EchoState& s = echoSt[echo];
    if (!s.clearStarted) {
        if (dma_channel_is_busy(echoDmaChan)) return false;     // channel still clearing another echo: retry at the next buffer
        dma_channel_config c = dma_channel_get_default_config(echoDmaChan);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
        channel_config_set_read_increment(&c, false);           // always the same zero word
        channel_config_set_write_increment(&c, true);
        dma_channel_configure(echoDmaChan, &c, bufEcho[echo], &echoZero, (ECHO_BUF_LEN * 2) / 4, true);
        s.clearStarted = true;
        return false;
    }
    if (dma_channel_is_busy(echoDmaChan)) return false;
    s.state = ECHO_IDLE;
    return true;
}

// echo of every echo object, added to the audio buffer (left = right); nothing is computed for an echo that is idle and receives nothing
void __not_in_flash_func(echoProcess)(int32_t* vBuffer)
{
    for (uint8_t e = 0; e < MAX_ECHO; e++) {
        EchoState& s = echoSt[e];
        const bool used = echoBusUsed[e];
        echoBusUsed[e] = false;

        if (s.state == ECHO_CLEARING) {
            if (!used) { echoClearService(e); continue; }
            while (!echoClearService(e)) {}                     // a voice sends again before the end of the clear: wait (tens of us, rare)
        }
        if (s.state == ECHO_IDLE) {
            if (!used) continue;
            s.state   = ECHO_RUNNING;                           // start: bufEcho is clean, the settings are taken as they are
            s.silent  = 0;
            s.yLast   = 0;
            s.fbLast  = echoFb[e];
            s.retLast = echoRet[e];
            s.dCur    = echoDelay[e];
            s.dOld    = s.dCur;
            s.fadePos = ECHO_FADE_LEN;
        }

        // a new delay starts a crossfade, only once the previous one is over: a delay that keeps moving is followed by steps of 46 ms
        const int32_t dTarget = echoDelay[e];
        if (s.fadePos >= ECHO_FADE_LEN && dTarget != s.dCur) {
            s.dOld    = s.dCur;
            s.dCur    = dTarget;
            s.fadePos = 0;
        }

        // feedback and return ramp over the buffer, from their value at the end of the previous buffer
        const int32_t fbEnd  = echoFb[e];
        const int32_t retEnd = echoRet[e];
        int32_t       fbAcc  = s.fbLast << ECHO_STEPS_SHIFT;
        const int32_t fbInc  = fbEnd - s.fbLast;
        int32_t       retAcc = s.retLast << ECHO_STEPS_SHIFT;
        const int32_t retInc = retEnd - s.retLast;

        int16_t*      buf     = bufEcho[e];
        int32_t*      bus     = echoBus[e];
        int32_t       w       = s.w;
        const int32_t dCur    = s.dCur;
        const int32_t dOld    = s.dOld;
        int32_t       fadePos = s.fadePos;
        int32_t       yPrev   = s.yLast;
        int32_t       peak    = 0;
        int32_t*      vb      = vBuffer;

        for (uint32_t k = 0; k < ECHO_STEPS; k++) {
            int32_t r = w - dCur;
            if (r < 0) r += ECHO_BUF_LEN;
            int32_t y = buf[r];                                 // the input of dCur steps ago
            if (fadePos < ECHO_FADE_LEN) {
                int32_t ro = w - dOld;
                if (ro < 0) ro += ECHO_BUF_LEN;
                const int32_t yo = buf[ro];
                y = yo + (((y - yo) * fadePos) >> ECHO_FADE_SHIFT);    // linear crossfade from the old delay to the new one
                fadePos++;
            }

            fbAcc  += fbInc;
            retAcc += retInc;

            int32_t x = (bus[k] >> 16) + q15ToZero(y * (fbAcc >> ECHO_STEPS_SHIFT));   // input + feedback, rounded toward 0 (else a residue of -1..-9 circulates for ever) ; a full-scale voice gives 16384: 6 dB of headroom
            if (x >  32767) x =  32767;
            if (x < -32768) x = -32768;
            buf[w] = (int16_t)x;

            const int32_t ret = retAcc >> ECHO_STEPS_SHIFT;
            const int32_t o0  = sat32(((int64_t)(yPrev + y) * ret) << 1);   // back to 44100 Hz: the mean of two steps, then the step itself
            const int32_t o1  = sat32(((int64_t)y * ret) << 2);             // 16384 * 32767 * 4 = full scale of a voice
            vb[0] = sat32((int64_t)vb[0] + o0);                 // limited sums: beyond full scale the mix stays at the limit instead of jumping to the opposite one
            vb[1] = sat32((int64_t)vb[1] + o0);
            vb[2] = sat32((int64_t)vb[2] + o1);
            vb[3] = sat32((int64_t)vb[3] + o1);
            vb += 4;

            const int32_t ay = (y < 0) ? -y : y;
            if (ay > peak) peak = ay;
            yPrev = y;
            if (++w >= ECHO_BUF_LEN) w = 0;
        }

        s.w       = w;
        s.fadePos = fadePos;
        s.yLast   = yPrev;
        s.fbLast  = fbEnd;
        s.retLast = retEnd;

        if (used) {
            ramClear32(bus, ECHO_STEPS);                        // ready for the next buffer
            s.silent = 0;
        }
        else {
            // stop once the output has stayed below ECHO_SILENCE during a whole delay: what is left in bufEcho is then below it too
            s.silent = (peak < ECHO_SILENCE) ? (s.silent + ECHO_STEPS) : 0;
            const int32_t span = ((dCur > dOld) ? dCur : dOld) + ECHO_STEPS;
            if (s.silent >= span && fadePos >= ECHO_FADE_LEN) {
                s.state        = ECHO_CLEARING;                 // clear bufEcho, otherwise its residue would come back when a voice sends again
                s.clearStarted = false;
                echoClearService(e);
            }
        }
    }
}

// compute: duration step, damping and return of a reverb, from the stored coders and the stored values of its inputs
void __not_in_flash_func(setRevb)(uint8_t rev)
{
    if (rev >= MAX_REV) return;

    revbDurStep[rev] = ctlCombine(revbCoderDur[rev], revbCoderDurAtt[rev], ctl_input_val[rev_ctl_input_id[REVD][rev]], REVB_DUR_SHIFT, 0, DUR_ECH_NB - 1);

    const int32_t shi = ctlCombine(revbCoderShi[rev], revbCoderShiAtt[rev], ctl_input_val[rev_ctl_input_id[REVS][rev]], REVB_SHI_SHIFT, 0, REVB_SHI_STEPS - 1);
    revbDamp[rev] = ((REVB_SHI_STEPS - 1 - shi) * REVB_DAMP_MAX_Q15) / (REVB_SHI_STEPS - 1);              // top step: no damping, the brightest

    revbRet[rev] = echoLevel(revbCoderRet[rev], revbCoderRetAtt[rev], ctl_input_val[rev_ctl_input_id[REVR][rev]]);
}

// load the coders of a reverb, then compute it (same model as setEchoCoder)
void __not_in_flash_func(setRevbCoder)(uint8_t rev, uint16_t coderDur, uint16_t coderDurA, uint16_t coderShi, uint16_t coderShiA, uint16_t coderRet, uint16_t coderRetA)
{
    if (rev >= MAX_REV) return;
    const uint32_t irq = save_and_disable_interrupts();         // the interrupt that updates the inputs computes the same values: no interleaving
    revbCoderDur[rev]    = coderDur;
    revbCoderShi[rev]    = coderShi;
    revbCoderRet[rev]    = coderRet;
    revbCoderDurAtt[rev] = coderDurA;
    revbCoderShiAtt[rev] = coderShiA;
    revbCoderRetAtt[rev] = coderRetA;
    setRevb(rev);
    restore_interrupts(irq);
}

// compute: the reverb send level of a voice, from its stored coders and the stored value of its input
void __not_in_flash_func(setVoiceRevb)(Voice* v)
{
    v->revbLevel = (int16_t)echoLevel(v->coderReverb, v->coderReverbAtt, ctl_input_val[v->voice_ctl_input_id[VREV]]);
}

// load the reverb send coders of a voice, then compute its send level
void __not_in_flash_func(setVoiceRevbCoders)(Voice* v, uint16_t coder, uint16_t coderAtt)
{
    const uint32_t irq = save_and_disable_interrupts();
    v->coderReverb    = (int16_t)coder;
    v->coderReverbAtt = (int16_t)coderAtt;
    setVoiceRevb(v);
    restore_interrupts(irq);
}

#ifdef TEST_REVERB
// reverb test (tests.cpp, test_reverb): filled by revbProcess, read and reset by the test
uint16_t          revbTestLog[REVB_TEST_LOG_LEN];               // peak of the reverb output of every buffer, >> 16 (32767 = full scale)
volatile uint16_t revbTestN       = 0;                          // entries used in revbTestLog
volatile uint32_t revbTestTimeSum = 0;                          // total time spent in the reverb computation, us
volatile uint32_t revbTestTimeMax = 0;                          // longest computation of one buffer, us
volatile uint32_t revbTestCalls   = 0;                          // buffers computed
volatile uint32_t revbTestClip    = 0;                          // samples where the mix + reverb went beyond full scale
#endif

// DSP instructions of the Cortex-M33 (one cycle each) ; plain C versions for the PC harness
#if defined(__ARM_ARCH)
static inline __attribute__((always_inline)) int32_t revbQadd(int32_t a, int32_t b)    // a + b limited to the int32 range
{
    int32_t r;
    asm("qadd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline __attribute__((always_inline)) int32_t revbSmulwb(int32_t a, int32_t b)  // (a * low 16 bits of b, signed) >> 16
{
    int32_t r;
    asm("smulwb %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static inline __attribute__((always_inline)) int32_t revbSsat25(int32_t x)             // x limited to +-2^24
{
    int32_t r;
    asm("ssat %0, #25, %1" : "=r"(r) : "r"(x));
    return r;
}
#else
static inline int32_t revbQadd(int32_t a, int32_t b)   { return sat32((int64_t)a + b); }
static inline int32_t revbSmulwb(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * (int16_t)b) >> 16); }
static inline int32_t revbSsat25(int32_t x)            { return (x > 16777215) ? 16777215 : ((x < -16777216) ? -16777216 : x); }
#endif

// x * c / 32768 for a Q15 coefficient c (0..32767): one SMULWB, the lowest bit is lost
static inline int32_t mulQ15(int32_t x, int32_t c)
{
    return revbSmulwb(x, c) << 1;
}

// reverb of every reverb object, added to the audio buffer (left = right); nothing is computed for a reverb that is idle and receives nothing
void __not_in_flash_func(revbProcess)(int32_t* vBuffer)
{
    for (uint8_t r = 0; r < MAX_REV; r++) {
        RevbState& s = revbSt[r];
        const bool used = revbBusUsed[r];
        revbBusUsed[r] = false;

        if (s.state == REVB_IDLE) {
            if (!used) continue;
            s.state   = REVB_RUNNING;                           // start: bufReverb is clean
            s.silent  = 0;
            s.yLast   = 0;
            s.retLast = revbRet[r];
        }

#ifdef TEST_REVERB
        const uint32_t testT0   = time_us_32();
        int32_t        testPeak = 0;
#endif

        // feedbacks of the 8 network lines, recomputed only when the duration has changed: each one loses 60 dB in the same time (RT60)
        const int32_t n = revbDurStep[r];
        if (n != s.durStep) {
            const float rt = REVB_RT60_MIN + (REVB_RT60_MAX - REVB_RT60_MIN) * (float)yTableQ16[n] / (float)yTableQ16[DUR_ECH_NB - 1];
            for (uint8_t c = 0; c < REVB_FDN; c++) {
                s.g[c] = (int32_t)roundf(32768.0f * powf(10.0f, -3.0f * (float)revbLen[c] / (rt * 22050.0f)));
            }
            s.durStep = n;
        }

        int32_t* buf = bufReverb[r];
        int32_t* x   = revbBus[r];                              // the bus becomes the input of the network, in place

        // 1) input: scaling, then the 2 allpass filters in series, each one over the whole buffer (short loops, one line at a time)
        for (uint32_t k = 0; k < ECHO_STEPS; k++) { x[k] >>= REVB_IN_SHIFT; }      // a full-scale voice sent at the top level gives 2^22
        for (uint8_t l = REVB_FDN; l < REVB_LINES; l++) {
            int32_t*       p   = buf + revbOff[l] + s.idx[l];
            int32_t* const beg = buf + revbOff[l];
            int32_t* const end = beg + revbLen[l];
            for (uint32_t k = 0; k < ECHO_STEPS; k++) {
                const int32_t b = *p;
                *p   = x[k] + mulQ15(b, REVB_DIFF_Q15);
                x[k] = b - mulQ15(x[k], REVB_DIFF_Q15);
                if (++p == end) p = beg;
            }
            s.idx[l] = (uint16_t)(p - beg);
        }

        // 2) network: local copies of the positions, damping states and feedbacks, so that nothing is reloaded after each write
        int32_t* p[REVB_FDN];
        int32_t* beg[REVB_FDN];
        int32_t* end[REVB_FDN];
        int32_t  f[REVB_FDN];
        int32_t  g[REVB_FDN];
        for (uint8_t c = 0; c < REVB_FDN; c++) {
            beg[c] = buf + revbOff[c];
            end[c] = beg[c] + revbLen[c];
            p[c]   = beg[c] + s.idx[c];
            f[c]   = s.f[c];
            g[c]   = s.g[c];
        }

        const int32_t a      = revbDamp[r];                     // damping, Q15
        const int32_t retEnd = revbRet[r];
        int32_t       retAcc = s.retLast << ECHO_STEPS_SHIFT;   // the return ramps over the buffer
        const int32_t retInc = retEnd - s.retLast;
        int32_t       oPrev  = s.yLast;                         // last output step (scaled), for the interpolation
        int32_t       peak   = 0;
        int32_t*      vb     = vBuffer;

        for (uint32_t k = 0; k < ECHO_STEPS; k++) {
            int32_t y[REVB_FDN];
            int32_t sum = 0;
            for (uint8_t c = 0; c < REVB_FDN; c++) { y[c] = *p[c]; sum += y[c]; }  // outputs: the values written revbLen[c] steps ago
            const int32_t h  = sum >> 2;                        // mixing: each line gets its own output minus 2/8 of the sum
            const int32_t xk = x[k];

            int32_t sg = 0;
            for (uint8_t c = 0; c < REVB_FDN; c++) {
                const int32_t u = y[c] - h;
                f[c] = u + mulQ15(f[c] - u, a);                 // damping: one-pole low-pass in the loop, the high frequencies die first
                *p[c] = xk + mulQ15(f[c], g[c]);
                sg += (c & 1) ? -y[c] : y[c];                   // output: the 8 lines with alternate signs
                if (++p[c] == end[c]) p[c] = beg[c];
            }

            retAcc += retInc;
            const int32_t ret = retAcc >> ECHO_STEPS_SHIFT;
            const int32_t o1  = revbSsat25(revbSmulwb(sg, ret)) << (16 - REVB_OUT_RSHIFT);   // sg * ret >> REVB_OUT_RSHIFT, limited to the int32 range
            const int32_t o0  = (oPrev >> 1) + (o1 >> 1);       // back to 44100 Hz: the mean of two steps, then the step itself
#ifdef TEST_REVERB
            {
                const int32_t ao = (o1 < 0) ? -o1 : o1;
                if (ao > testPeak) testPeak = ao;
                const int64_t t = (int64_t)vb[2] + o1;
                if (t > INT32_MAX || t < INT32_MIN) revbTestClip++;
            }
#endif
            vb[0] = revbQadd(vb[0], o0);                        // limited sums: beyond full scale the mix stays at the limit instead of jumping to the opposite one
            vb[1] = revbQadd(vb[1], o0);
            vb[2] = revbQadd(vb[2], o1);
            vb[3] = revbQadd(vb[3], o1);
            vb += 4;
            oPrev = o1;

            const int32_t ay = (sg < 0) ? -sg : sg;
            if (ay > peak) peak = ay;
        }

        for (uint8_t c = 0; c < REVB_FDN; c++) {
            s.idx[c] = (uint16_t)(p[c] - beg[c]);
            s.f[c]   = f[c];
        }
        s.yLast   = oPrev;
        s.retLast = retEnd;

#ifdef TEST_REVERB
        {
            const uint32_t dt = time_us_32() - testT0;
            revbTestTimeSum += dt;
            if (dt > revbTestTimeMax) revbTestTimeMax = dt;
            revbTestCalls++;
            if (revbTestN < REVB_TEST_LOG_LEN) { revbTestLog[revbTestN++] = (uint16_t)(testPeak >> 16); }
        }
#endif

        if (used) {
            ramClear32(x, ECHO_STEPS);                          // ready for the next buffer
            s.silent = 0;
        }
        else {
            // stop once the output has stayed below REVB_SILENCE for longer than the longest line, then clear the lines
            s.silent = (peak < REVB_SILENCE) ? (s.silent + ECHO_STEPS) : 0;
            if (s.silent >= REVB_MAX_LINE + ECHO_STEPS) {
                ramClear32(buf, REV_BUF_LEN);                   // once
                ramClear32(s.f, REVB_FDN);
                s.state = REVB_IDLE;
            }
        }
    }
}
 

// debug: state of the effects and send levels of the voices ; call it about once per second from the main loop, remove when done
void effectsReport()
{
    for (uint8_t e = 0; e < MAX_ECHO; e++) {
        const char* st = (echoSt[e].state == ECHO_RUNNING) ? "running" : ((echoSt[e].state == ECHO_CLEARING) ? "clearing" : "idle");
        printf("echo %u: %s, delay %ld ms, feedback %ld, return %ld\n", e, st, (long)(echoDelay[e] * 1000 / 22050), (long)echoFb[e], (long)echoRet[e]);
    }
    for (uint8_t r = 0; r < MAX_REV; r++) {
        const char* st = (revbSt[r].state == REVB_RUNNING) ? "running" : "idle";
        printf("revb %u: %s, duration step %ld, damping %ld, return %ld\n", r, st, (long)revbDurStep[r], (long)revbDamp[r], (long)revbRet[r]);
    }
    for (uint8_t v = 0; v < MAX_VOICES; v++) {
        const Voice* vc = &voices[v];
        printf("voice %u: echo send %d (coder %d att %d input %d) ; revb send %d (coder %d att %d input %d)\n", v,
               vc->echoLevel, vc->coderEcho, vc->coderEchoAtt, ctl_input_val[vc->voice_ctl_input_id[VECH]],
               vc->revbLevel, vc->coderReverb, vc->coderReverbAtt, ctl_input_val[vc->voice_ctl_input_id[VREV]]);
    }
}
