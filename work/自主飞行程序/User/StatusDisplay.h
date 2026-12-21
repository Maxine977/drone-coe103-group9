#ifndef G9_STATUS_DISPLAY_H
#define G9_STATUS_DISPLAY_H
#include <stdint.h>
#include <string.h>
typedef struct {
    float battery,roll,pitch,yaw,height;
    int16_t throttle;
    uint8_t imu_ready;
    const char *mission;
} StatusDisplayState;
/* Fixed fields, no printf/double formatting. Invalid or unrepresentable values
 * produce dashes; every float-to-integer conversion is range checked first. */
static void StatusDisplay_Number(char *out,float value,uint8_t digits,uint8_t decimals,uint8_t sign){
    uint32_t limit=1,number;uint8_t negative=value<0,i,width=(uint8_t)(digits+(decimals?1U:0U)+sign);
    float scaled=negative?-value:value;
    for(i=0;i<digits;++i)limit*=10U;
    for(i=0;i<decimals;++i)scaled*=10;
    if((negative&&!sign)||!(scaled>=0&&scaled<(float)limit-.5f)){memset(out,'-',width);return;}
    number=(uint32_t)(scaled+.5f);
    for(i=0;i<width;++i){
        uint8_t at=(uint8_t)(width-i-1U);
        if(decimals&&i==decimals)out[at]='.';
        else if(sign&&at==0)out[at]=negative?'-':'+';
        else {out[at]=(char)('0'+number%10U);number/=10U;}
    }
}
static void StatusDisplay_Format(char lines[4][17],const StatusDisplayState *s){
    uint8_t row,i;
    for(row=0;row<4;++row){memset(lines[row],' ',16);lines[row][16]=0;}
    StatusDisplay_Number(lines[0],s->battery,3,2,0);lines[0][4]='V';
    if(s->mission)for(i=0;i<10&&s->mission[i];++i)lines[0][6+i]=s->mission[i];
    memcpy(lines[1],"R:",2);StatusDisplay_Number(lines[1]+2,s->roll,3,0,1);
    memcpy(lines[1]+7,"P:",2);StatusDisplay_Number(lines[1]+9,s->pitch,3,0,1);
    memcpy(lines[2],"Y:",2);StatusDisplay_Number(lines[2]+2,s->yaw,3,0,1);
    memcpy(lines[2]+7,"T:",2);StatusDisplay_Number(lines[2]+9,(float)s->throttle,3,0,0);
    memcpy(lines[3],"H:",2);StatusDisplay_Number(lines[3]+2,s->height,4,1,1);lines[3][8]='m';
    memcpy(lines[3]+9,s->imu_ready?"IMU OK ":"IMU ERR",7);
}
#endif
