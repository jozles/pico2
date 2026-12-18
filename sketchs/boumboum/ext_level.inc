static float levelDb(uint8_t k,float rangeDb,float lowDb,float highDb){
    const float n=(float)(LEVEL_STEPS-2);                                               // steps from step 1 to the top step
    const float x=(float)(k-1)/n;                                                       // 0 at step 1, 1 at the top step
    const float x2=x*x, x3=x2*x;
    return -rangeDb*(2.0f*x3-3.0f*x2+1.0f)+lowDb*n*(x3-2.0f*x2+x)+highDb*n*(x3-x2);
}
static void fillLevelTab(int32_t* t,float rangeDb,float lowDb,float highDb){
    t[0]=0;                                                                             // step 0: off
    for(uint8_t k=1;k<LEVEL_STEPS-1;k++){
        t[k]=(int32_t)lroundf((float)LEVEL_UNITY_Q16*powf(10.0f,levelDb(k,rangeDb,lowDb,highDb)/20.0f));
    }
    t[LEVEL_STEPS-1]=t[LEVEL_STEPS]=LEVEL_UNITY_Q16;                                    // top step: unity gain, exactly
}
int32_t __not_in_flash_func(levelLaw)(uint8_t law,int32_t pos){
    if(pos<=0){return 0;}
    if(pos>LEVEL_POS_MAX){pos=LEVEL_POS_MAX;}
    const int32_t* t=levelTab[law];
    const int32_t  i=pos>>LEVEL_POS_SHIFT;
    const int32_t  f=pos&((1<<LEVEL_POS_SHIFT)-1);
    return t[i]+(int32_t)(((int64_t)(t[i+1]-t[i])*f)>>LEVEL_POS_SHIFT);
}
int32_t __not_in_flash_func(levelPos)(uint8_t law,int32_t ampl){
    if(ampl<=0){return 0;}
    const int32_t* t=levelTab[law];
    const int32_t  a=(ampl<0x7fff?ampl:0x7fff)<<16;                                     // Q16, as the table
    if(a>=t[LEVEL_STEPS-1]){return (LEVEL_STEPS-1)<<LEVEL_POS_SHIFT;}                 // unity gain: the top step
    int32_t lo=0,hi=LEVEL_STEPS-1;                                                      // t[lo] <= a < t[hi]
    while(hi-lo>1){
        const int32_t m=(lo+hi)>>1;
        if(t[m]<=a){lo=m;}else{hi=m;}
    }
    const int32_t f=(int32_t)((((int64_t)(a-t[lo]))<<LEVEL_POS_SHIFT)/(t[hi]-t[lo]));   // position inside the step, 0..511
    return (lo<<LEVEL_POS_SHIFT)+f;
}
