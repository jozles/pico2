#include <cstdio>
#include <cstdint>
#include <cmath>
#define __not_in_flash_func(f) f
#define LEVEL_STEPS 64
#define LEVEL_POS_SHIFT (15 - __builtin_ctz(LEVEL_STEPS))
#define LEVEL_POS_MAX 0x7fff
#define LEVEL_UNITY_Q16 (0x7fff << 16)
enum Level_laws { LAW_VOL, LAW_FX, LEVEL_LAWS_NB };
static int32_t levelTab[LEVEL_LAWS_NB][LEVEL_STEPS+1];
#include "ext_level.inc"
#define LEVEL_POS_DIV_SHIFT (32 - 1 - LEVEL_POS_SHIFT)   // numerator << LEVEL_POS_SHIFT must fit in 31 bits
static int32_t p64(uint8_t law,int32_t a){ if(a<=0)return 0; const int32_t* t=levelTab[law]; if(a>=t[LEVEL_STEPS-1])return (LEVEL_STEPS-1)<<LEVEL_POS_SHIFT;
  int32_t lo=0,hi=LEVEL_STEPS-1; while(hi-lo>1){int32_t m=(lo+hi)>>1; if(t[m]<=a)lo=m; else hi=m;}
  return (lo<<LEVEL_POS_SHIFT)+(int32_t)((((int64_t)(a-t[lo]))<<LEVEL_POS_SHIFT)/(t[hi]-t[lo]));}
static int32_t p32(uint8_t law,int32_t a){ if(a<=0)return 0; const int32_t* t=levelTab[law]; if(a>=t[LEVEL_STEPS-1])return (LEVEL_STEPS-1)<<LEVEL_POS_SHIFT;
  int32_t lo=0,hi=LEVEL_STEPS-1; while(hi-lo>1){int32_t m=(lo+hi)>>1; if(t[m]<=a)lo=m; else hi=m;}
  uint32_t num=(uint32_t)(a-t[lo]), den=(uint32_t)(t[hi]-t[lo]);
  const int sh=(den>>LEVEL_POS_DIV_SHIFT)?(32-__builtin_clz(den>>LEVEL_POS_DIV_SHIFT)):0;   // scale both so that num << LEVEL_POS_SHIFT fits
  return (lo<<LEVEL_POS_SHIFT)+(int32_t)(((num>>sh)<<LEVEL_POS_SHIFT)/(den>>sh));}
int main(){
  fillLevelTab(levelTab[LAW_VOL],69,0.5,0.8); fillLevelTab(levelTab[LAW_FX],30,0.8,0.2);
  for(int law=0;law<2;law++){ int mx=0; long n=0; int64_t worstA=0;
    for(int64_t a=1;a<=(int64_t)LEVEL_UNITY_Q16;a+=97){ int d=abs(p32(law,(int32_t)a)-p64(law,(int32_t)a)); if(d>mx){mx=d;worstA=a;} n++; }
    printf("law %s: 32-bit division vs 64-bit: at most %d position(s) of difference over %ld amplitudes (1 step = %d positions)\n",law?"LAW_FX":"LAW_VOL",mx,n,1<<LEVEL_POS_SHIFT);}
}
