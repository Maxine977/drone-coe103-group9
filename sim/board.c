/* Software-in-loop boundary around the authoritative flight main. No controller
 * or mixer is reimplemented here. Fresh process per run: main owns static state. */
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "nav_trace.h"
#define main embedded_entry
#include "main.c"
#undef main
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
SensorHub_t Sensors;
volatile Perf_t Perf;
volatile uint32_t FlightMillis;
volatile uint8_t Store_Busy;
uint16_t Store_Data[16];
#include "Pair.h"
uint8_t NRF24L01_TxAddress[5],NRF24L01_PcAddress[5]=G9_PC_ADDR,NRF24L01_RxAddress[5]=G9_RC_ADDR;
uint8_t NRF24L01_TxPacket[32],NRF24L01_RxPacket[32],NRF24L01_RxPipe;
volatile uint32_t Serial_Errors,Serial_TxErrors,Serial_RxDropped;
static uint32_t irq_mask,disabled;
static uint8_t initialized,radio_pending,flow_taken;
static uint16_t motor[4];
/* Bounded serial boundary; foreground still runs the authoritative byte decoder,
 * mailbox, Service and telemetry packer. No protocol or estimator bypass. */
static uint8_t wire_rx[128],wire_tx[32],wire_tx_ready;
static uint16_t wire_head,wire_tail;
typedef char NavTraceRecordLayout[sizeof(G9_NavTraceRecord)==G9_TRACE_RECORD_BYTES?1:-1];
static G9_NavTraceRecord nav_trace[4];
static uint16_t nav_head,nav_tail;
static uint8_t nav_enabled,nav_pending;
static uint32_t nav_step[4],nav_parent,nav_dropped;
static void navigation_trace(void* context,unsigned kind,const void* object,const void* input,unsigned inputBytes,unsigned accepted,const G9_NavTraceInfo* info){
    (void)context;
    if(kind>=1U&&kind<=3U){++nav_step[kind-1U];nav_parent=kind;return;}
    if(kind==G9_TRACE_FUSE_BEFORE){
        ++nav_step[3];
        if(nav_pending){nav_pending=0;++nav_dropped;return;}
        if((uint16_t)(nav_head-nav_tail)>=4U||info->object_bytes!=G9_TRACE_OBJECT_BYTES||inputBytes!=G9_TRACE_OPTICAL_BYTES){++nav_dropped;return;}
        G9_NavTraceRecord* record=&nav_trace[nav_head&3U];
        record->now=FlightMillis;record->ordinal=nav_step[3];record->accepted=0;
        record->inputs=info->inputs;record->positions=info->positions;record->replays=0;
        record->object_bytes=info->object_bytes;record->optical_bytes=inputBytes;
        record->x_offset=info->x_offset;record->y_offset=info->y_offset;record->replay_offset=info->replay_offset;
        record->parent=nav_parent;record->version=1;
        memcpy(record->before,object,G9_TRACE_OBJECT_BYTES);memcpy(record->optical,input,G9_TRACE_OPTICAL_BYTES);nav_pending=1;
    }else if(kind==G9_TRACE_FUSE_AFTER&&nav_pending){
        G9_NavTraceRecord* record=&nav_trace[nav_head&3U];record->accepted=accepted;record->replays=info->replays;
        memcpy(record->after,object,G9_TRACE_OBJECT_BYTES);++nav_head;nav_pending=0;
    }
}
/* down[3],gyro[3] rad/s,range m,pressure Pa,battery V,dx,dy,mag[3],quality */
static float observation[15]={0,0,1,0,0,0,.04f,101325,3.9f,0,0,50,0,0,100};
uint32_t __get_PRIMASK(void){return irq_mask;}
void __disable_irq(void){irq_mask=1;}
void __set_PRIMASK(uint32_t m){irq_mask=m;}
int TIM_GetITStatus(int a,int b){(void)a;(void)b;return SET;}
void TIM_ClearITPendingBit(int a,int b){(void)a;(void)b;}
void PWM_SetCompare1(uint16_t v){motor[0]=v;}
void PWM_SetCompare2(uint16_t v){motor[1]=v;}
void PWM_SetCompare3(uint16_t v){motor[2]=v;}
void PWM_SetCompare4(uint16_t v){motor[3]=v;}
#define EMPTY(name) void name(void){}
EMPTY(PWM_Init) EMPTY(OLED_Init) EMPTY(OLED_Clear) EMPTY(OLED_Update) EMPTY(LED_Init) EMPTY(LED_Tick)
EMPTY(Key_Init) EMPTY(Key_Tick) EMPTY(AD_Init) EMPTY(Timer_Init) EMPTY(QMI8658_Init) EMPTY(QMC6309_Init)
EMPTY(SPA06_Init) EMPTY(VL53L1X_Init) EMPTY(PAA3905_Init) EMPTY(NRF24L01_Init) EMPTY(Store_Init)
void OLED_Printf(int a,int b,int c,const char *f,...){(void)a;(void)b;(void)c;(void)f;}
void OLED_UpdateSlice(uint8_t slice){(void)slice;}
void OLED_ShowChar(int16_t x,int16_t y,char s,uint8_t font){(void)x;(void)y;(void)s;(void)font;}
void LED_SetMode(int a,int b){(void)a;(void)b;}
float AD_GetBatteryVoltage(void){return observation[8];}
void Serial_Init(uint32_t b){(void)b;}
void Serial_ChangeMode(uint8_t m){(void)m;}
uint8_t Serial_TryWrite(const uint8_t *b,uint16_t n){
    if(n!=32||wire_tx_ready)return 0;
    memcpy(wire_tx,b,32);wire_tx_ready=1;return 1;
}
uint8_t Serial_ReadRaw(uint8_t *b){
    if(wire_head==wire_tail)return 0;
    *b=wire_rx[wire_tail&127U];++wire_tail;return 1;
}
uint8_t NRF24L01_SendPoll(uint32_t now){(void)now;return 0;}
uint8_t NRF24L01_IsBusy(void){return 0;}
uint8_t NRF24L01_SendStart(uint32_t now){(void)now;return 1;}
uint8_t NRF24L01_Receive(void){uint8_t p=radio_pending;radio_pending=0;return p;}
void Perf_Init(void){memset((void*)&Perf,0,sizeof(Perf));FlightMillis=0;}
uint32_t Perf_Begin(void){return 0;}
void Perf_End(uint32_t start,uint8_t phase){(void)start;(void)phase;}
void Perf_DelayUs(uint32_t n){(void)n;}
void Perf_DelayCycles(uint32_t n){(void)n;}
void Perf_StackPoll(void){}
uint8_t Store_SaveChecked(void){return 0;} /* No physical persistence in this rig. */
void SensorHub_Init(void){memset(&Sensors,0,sizeof(Sensors));Sensors.imu_ready=Sensors.flow_ready=Sensors.range_ready=Sensors.baro_ready=Sensors.mag_ready=1;}
static int16_t quantize(float v) { if(v>32767)v=32767;if(v<-32768)v=-32768;return (int16_t)roundf(v); }
uint8_t SensorHub_Imu(uint32_t now){
    if(disabled&1U)return 0;
    Sensors.ax=quantize(-observation[1]*2048);Sensors.ay=quantize(-observation[0]*2048);Sensors.az=quantize(observation[2]*2048);
    Sensors.gx=quantize(observation[4]*RAD_TO_DEG*16);Sensors.gy=quantize(observation[3]*RAD_TO_DEG*16);Sensors.gz=quantize(-observation[5]*RAD_TO_DEG*16);
    Sensors.imu_ms=now;Sensors.sample_seen|=1U;return 1;
}
uint8_t SensorHub_Range(uint32_t now,uint16_t *mm,uint8_t *status,uint16_t *sigma_q2){
    *sigma_q2=8; /* 2 mm model measurement uncertainty */
    if(disabled&2U || now-Sensors.range_ms<40U)return 0;
    if(!(observation[6]>=0 && observation[6]<=65)) return RangeInvalid;
    *mm=(uint16_t)(observation[6]*1000+.5f);*status=0;return RangeOk;
}
uint8_t SensorHub_Baro(uint32_t now){if(disabled&4U)return 0;Sensors.pressure=observation[7];Sensors.temperature=25;Sensors.baro_ms=now;Sensors.sample_seen|=8U;return 1;}
uint8_t SensorHub_Mag(uint32_t now){
    if(disabled&16U)return 0;
    Sensors.mx=quantize(observation[11]);Sensors.my=quantize(observation[12]);Sensors.mz=quantize(observation[13]);Sensors.mag_ms=now;Sensors.sample_seen|=16U;return 1;
}
uint8_t SensorHub_Flow(uint32_t now){
    flow_taken=1;if(disabled&8U)return 0;
    Sensors.dx=quantize(observation[9]);Sensors.dy=quantize(observation[10]);Sensors.quality=(uint8_t)observation[14];
    Sensors.motion=(Sensors.dx||Sensors.dy)?0x80:0;Sensors.observation=0x3f;Sensors.shutter=100;Sensors.flow_interval_ms=8;Sensors.flow_ms=now;Sensors.sample_seen|=4U;return 1;
}
API int Board_Init(void){if(initialized)return 0;initialized=1;flight_initialize();return 1;}
API int Board_NavTraceEnable(uint8_t enabled){
    if(!initialized||enabled>1)return 0;
    nav_head=nav_tail=0;nav_pending=0;nav_dropped=0;nav_parent=0;memset(nav_step,0,sizeof(nav_step));nav_enabled=enabled;
    G9_HostSetNavTrace(enabled?navigation_trace:0,0);return 1;
}
API int Board_NavTraceRead(uint8_t* bytes,uint32_t capacity){
    if(!bytes||capacity<G9_TRACE_RECORD_BYTES||nav_head==nav_tail)return 0;
    memcpy(bytes,&nav_trace[nav_tail&3U],G9_TRACE_RECORD_BYTES);++nav_tail;return G9_TRACE_RECORD_BYTES;
}
API void Board_NavTraceStatus(uint32_t out[8]){
    if(!out)return;
    out[0]=nav_enabled;out[1]=FlightMillis;for(unsigned i=0;i<4;++i)out[i+2]=nav_step[i];
    out[6]=nav_dropped;out[7]=(uint16_t)(nav_head-nav_tail);
}
API int Board_SerialWrite(const uint8_t *bytes,uint16_t length){
    if(!initialized||!bytes||!length||length>128U||(uint16_t)(wire_head-wire_tail)>128U-length)return 0;
    for(uint16_t i=0;i<length;++i){wire_rx[wire_head&127U]=bytes[i];++wire_head;}
    return 1;
}
API int Board_SerialRead(uint8_t bytes[32]){
    if(!bytes||!wire_tx_ready)return 0;
    memcpy(bytes,wire_tx,32);wire_tx_ready=0;return 32;
}
API int Board_Parameter(uint16_t id,float value){if(flight_run(&flight)!=STATE_STOP)return 0;return FC_SetParameter(id,value);}
API int Board_Apply(void){return Flight_ProtocolCommand(6,0);}
API int Board_Plan(const FC_Plan_t *plan){return FC_SetPlan(plan);}
API int Board_Command(uint8_t cmd){return Flight_ProtocolCommand(cmd,0);}
API int Board_Mode(void){return flight.mode;}
API void Board_Remote(int8_t lv,int8_t rh,int8_t rv,uint8_t key){
    memset(NRF24L01_RxPacket,0,32);NRF24L01_RxPacket[0]=0x10;NRF24L01_RxPacket[2]=(uint8_t)lv;
    NRF24L01_RxPacket[3]=(uint8_t)rh;NRF24L01_RxPacket[4]=(uint8_t)rv;NRF24L01_RxPacket[5]=key;NRF24L01_RxPipe=0;radio_pending=1;
}
/* One real 1ms interrupt plus foreground pass. Output layout version 1. */
API int Board_Step(uint32_t now,const float values[15],uint32_t missing,float out[40]){
    if(!initialized || now-FlightMillis!=1U)return 0;
    for(unsigned i=0;i<15;++i)if(!finite_value(values[i]))return 0;
    memset(nav_step,0,sizeof(nav_step));nav_parent=0;
    memcpy(observation,values,sizeof(observation));disabled=missing;flow_taken=0;FlightMillis=now;
    flight_foreground();TIM1_UP_IRQHandler();flight_foreground();
    out[0]=(float)flight_run(&flight);out[1]=(float)FC_State.mission_state;out[2]=(float)FC_State.waypoint;out[3]=(float)FC_State.completed;
    for(unsigned i=0;i<4;++i)out[4+i]=(float)motor[i];
    out[8]=FC_State.x;out[9]=FC_State.y;out[10]=FC_State.height;out[11]=FC_State.vx;out[12]=FC_State.vy;out[13]=FC_State.climb;
    out[14]=FC_State.roll;out[15]=FC_State.pitch;out[16]=FC_State.yaw;
    out[17]=FC_State.target_x;out[18]=FC_State.target_y;out[19]=FC_State.target_height;
    out[20]=FC_State.command_forward;out[21]=FC_State.command_right;out[22]=FC_State.command_climb;
    out[23]=loops.axis[AngleRoll].Target;out[24]=loops.axis[AnglePitch].Target;out[25]=loops.axis[AngleYaw].Target;
    out[26]=loops.axis[RateRoll].Out;out[27]=loops.axis[RatePitch].Out;out[28]=loops.axis[RateYaw].Out;out[29]=(float)Throttle;
    out[30]=(float)FC_State.horizontal_valid;out[31]=(float)FC_State.vertical_valid;out[32]=(float)FC_State.mission_reason;
    out[33]=(float)flow_taken;out[34]=(float)FC_State.rejected_flow;out[35]=(float)FC_State.rejected_range;
    out[36]=FC_State.accel_weight;out[37]=(float)FC_State.mission_active;out[38]=(float)FC_State.stop_motors;out[39]=BatteryVoltage;
    return 1;
}
