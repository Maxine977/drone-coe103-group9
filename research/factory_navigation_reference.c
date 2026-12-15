/* Original phase bodies are generated verbatim from the immutable factory main.
 * Boundary inputs replace sensor reads, not their arithmetic. One process/run:
 * the original function-local median/delay/LPF states intentionally persist. */
#include <stdint.h>
#include <math.h>
#include "PID.h"
#include "Utils.h"
#include "IMU.h"
#define MODE_ALT 1
#define MODE_POS 2
#define STATE_RUNNING 2
static float ax,ay,az,gx,gy,Roll,Pitch,a_forward,a_right,a_down;
static float BaroPress,BaroTemp,BaroAlt,BaroAltOffset=-1000,BaroHeight,LaserHeight,Height;
static float DownPos,DownVel,DownAcc,DownAccCor,ForwardVel,RightVel,ForwardAcc,RightAcc,ForwardAccCor,RightAccCor;
static uint8_t FlyMode,RunState,BaroFlag,RedefineHeightFlag;
static uint16_t LaserWatchDog;
static int16_t DeltaX,DeltaY,Throttle;
static PID_t HeightRatePID={.Kp=1.5f,.Ki=2,.Kd=.1f,.OutMax=100,.OutMin=-100};
static PID_t ForwardRatePID={.Kp=.2f,.Ki=.05f,.OutMax=10,.OutMin=-10};
static PID_t RightRatePID={.Kp=.2f,.Ki=.05f,.OutMax=10,.OutMin=-10};
static PID_t PitchPID,RollPID;
static float pressure,range_mm;static int16_t flow_x,flow_y;
static void SPA06_GetData(float *p,float *t){*p=pressure;*t=25;}
static float VL53L1X_GetData(void){return range_mm;}
static void PAA3905_GetData(int16_t *x,int16_t *y){*x=flow_x;*y=flow_y;}
void FactoryNavigationStep(const float in[18],float out[23]){
    uint8_t Count=(uint8_t)in[0];FlyMode=(uint8_t)in[1];RunState=(uint8_t)in[2];
    Roll=in[3];Pitch=in[4];ax=in[5];ay=in[6];az=in[7];gx=in[8];gy=in[9];
    pressure=in[10];range_mm=in[11];flow_x=(int16_t)in[12];flow_y=(int16_t)in[13];
    HeightRatePID.Target=in[14];ForwardRatePID.Target=in[15];RightRatePID.Target=in[16];
    if((uint8_t)in[17]&1U)BaroFlag=1;
    if((uint8_t)in[17]&2U)RedefineHeightFlag=1;
#include "factory_navigation_body.inc"
    const float values[23]={Height,DownPos,DownVel,DownAcc,DownAccCor,ForwardVel,RightVel,
        ForwardAcc,RightAcc,ForwardAccCor,RightAccCor,LaserHeight,BaroHeight,HeightRatePID.Out,
        ForwardRatePID.Out,RightRatePID.Out,PitchPID.Target,RollPID.Target,(float)Throttle,
        a_forward,a_right,a_down,BaroAltOffset};
    for(unsigned i=0;i<23;++i)out[i]=values[i];
}
