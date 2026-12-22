#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "VL53L1X_api.c"
/* Platform-register model: errors leave output buffers untouched. */
static uint8_t memory[65536],never_ready;
static unsigned calls,fail_at,waits;
static int8_t access_(void){return ++calls==fail_at?-1:0;}
int8_t VL53L1_WriteMulti(uint16_t dev,uint16_t reg,uint8_t *p,uint32_t count){
    (void)dev;if(access_())return -1;assert((uint32_t)reg+count<=sizeof(memory));memcpy(memory+reg,p,count);return 0;
}
int8_t VL53L1_ReadMulti(uint16_t dev,uint16_t reg,uint8_t *p,uint32_t count){
    (void)dev;if(access_())return -1;assert((uint32_t)reg+count<=sizeof(memory));memcpy(p,memory+reg,count);
    if(reg==GPIO__TIO_HV_STATUS&&count==1){uint8_t polarity=!(memory[GPIO_HV_MUX__CTRL]&16);*p=never_ready?!polarity:polarity;}
    return 0;
}
int8_t VL53L1_WrByte(uint16_t d,uint16_t r,uint8_t v){return VL53L1_WriteMulti(d,r,&v,1);}
int8_t VL53L1_WrWord(uint16_t d,uint16_t r,uint16_t v){uint8_t b[2]={(uint8_t)(v>>8),(uint8_t)v};return VL53L1_WriteMulti(d,r,b,2);}
int8_t VL53L1_WrDWord(uint16_t d,uint16_t r,uint32_t v){uint8_t b[4]={(uint8_t)(v>>24),(uint8_t)(v>>16),(uint8_t)(v>>8),(uint8_t)v};return VL53L1_WriteMulti(d,r,b,4);}
int8_t VL53L1_RdByte(uint16_t d,uint16_t r,uint8_t *p){return VL53L1_ReadMulti(d,r,p,1);}
int8_t VL53L1_RdWord(uint16_t d,uint16_t r,uint16_t *p){uint8_t b[2];int8_t s=VL53L1_ReadMulti(d,r,b,2);if(!s)*p=(uint16_t)((b[0]<<8)|b[1]);return s;}
int8_t VL53L1_RdDWord(uint16_t d,uint16_t r,uint32_t *p){uint8_t b[4];int8_t s=VL53L1_ReadMulti(d,r,b,4);if(!s)*p=((uint32_t)b[0]<<24)|((uint32_t)b[1]<<16)|((uint32_t)b[2]<<8)|b[3];return s;}
int8_t VL53L1_WaitMs(uint16_t d,int32_t ms){(void)d;waits+=(unsigned)ms;return access_();}
static void reset_model(void){memset(memory,0,sizeof(memory));calls=fail_at=waits=never_ready=0;memory[VL53L1_RESULT__OSC_CALIBRATE_VAL]=1;memory[VL53L1_RESULT__OSC_CALIBRATE_VAL+1]=0x90;}
static int operation(unsigned which){
    if(which==0)return VL53L1X_SensorInit(0x52);
    if(which==1)return VL53L1X_SetDistanceMode(0x52,2);
    if(which==2)return VL53L1X_SetTimingBudgetInMs(0x52,33);
    return VL53L1X_SetInterMeasurementInMs(0x52,40);
}
int main(void){
    unsigned checked=0;
    reset_model();
    memory[0x89]=9;
    memory[0x92]=1;
    memory[0x93]=5;
    memory[0x97]=78;
    VL53L1X_Result_t r;
    assert(VL53L1X_GetResult(0x52,&r)==0 && r.SigmaQ2==261 && r.Distance==78 && !r.Status);
    fail_at=calls+1;
    assert(VL53L1X_GetResult(0x52,&r)!=0);
    for(unsigned which=0;which<4;++which){
        reset_model();if(which)assert(VL53L1X_SensorInit(0x52)==0);calls=0;
        assert(operation(which)==0);unsigned total=calls;
        for(unsigned i=1;i<=total;++i){
            reset_model();if(which)assert(VL53L1X_SensorInit(0x52)==0);calls=0;fail_at=i;
            assert(operation(which)!=0);++checked;
        }
    }
    reset_model();assert(VL53L1X_SensorInit(0x52)==0);
    assert(VL53L1X_SetDistanceMode(0x52,2)==0&&VL53L1X_SetTimingBudgetInMs(0x52,33)==0);
    uint16_t value=0;assert(VL53L1X_GetDistanceMode(0x52,&value)==0&&value==2);
    assert(VL53L1X_GetTimingBudgetInMs(0x52,&value)==0&&value==33);
    assert(VL53L1X_SetInterMeasurementInMs(0x52,1000)==0);
    assert(VL53L1X_GetInterMeasurementInMs(0x52,&value)==0&&value==1000); // no premature u16 truncation
    memory[PHASECAL_CONFIG__TIMEOUT_MACROP]=0;
    assert(VL53L1X_GetDistanceMode(0x52,&value)!=0&&value==0);
    memory[VL53L1_RESULT__OSC_CALIBRATE_VAL]=memory[VL53L1_RESULT__OSC_CALIBRATE_VAL+1]=0;
    assert(VL53L1X_SetInterMeasurementInMs(0x52,40)!=0&&VL53L1X_GetInterMeasurementInMs(0x52,&value)!=0);
    reset_model();never_ready=1;assert(VL53L1X_SensorInit(0x52)!=0&&waits<=1000);
    printf("PASS VL53 API: %u failed platform-call sites, readbacks, invalid PLL and bounded startup\n",checked);return 0;
}
