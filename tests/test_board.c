/* Execute the authoritative board main, foreground and TIM1 ISR with hardware
 * boundary stubs. These tests validate scheduling/decisions, not bus waveforms.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define main embedded_entry
#include "main.c"
#undef main
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"FAIL board line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
SensorHub_t Sensors;
volatile Perf_t Perf;
volatile uint32_t FlightMillis;
volatile uint8_t Store_Busy;
uint16_t Store_Data[16];
#include "Pair.h"
uint8_t NRF24L01_TxAddress[5],NRF24L01_PcAddress[5]=G9_PC_ADDR,NRF24L01_RxAddress[5]=G9_RC_ADDR;
uint8_t NRF24L01_TxPacket[32],NRF24L01_RxPacket[32],NRF24L01_RxPipe;
volatile uint32_t Serial_Errors,Serial_TxErrors,Serial_RxDropped;
static uint8_t radioPending,imuMissing,rangeMissing,baroMissing,flowMissing;
static uint16_t stubSigmaQ2=8;
static float stubPress=101325.0f;
static float stubHeight=.04f,stubVoltage=3.9f;
static uint8_t gyroRamp;static uint32_t gyroRampOrigin;static uint16_t stubFlowInterval=8;
static uint32_t stubCycles=12000,imuCalls,rangeCalls,flowCalls,mask;
static uint16_t motor[4];
static uint8_t txReply[96],stubTxBlocked;
static uint32_t stubBaud;
static unsigned serialReplies,saves,radioSends;
static uint8_t flash_fail;
static unsigned oledNextSlice=64,oledChars;
uint32_t __get_PRIMASK(void){return mask;}
void __disable_irq(void){mask=1;}
void __set_PRIMASK(uint32_t v){mask=v;}
int TIM_GetITStatus(int a,int b){(void)a;(void)b;return SET;}
void TIM_ClearITPendingBit(int a,int b){(void)a;(void)b;}
void PWM_SetCompare1(uint16_t v){motor[0]=v;}
void PWM_SetCompare2(uint16_t v){motor[1]=v;}
void PWM_SetCompare3(uint16_t v){motor[2]=v;}
void PWM_SetCompare4(uint16_t v){motor[3]=v;}
#define EMPTY(name) void name(void){}
EMPTY(PWM_Init) EMPTY(OLED_Init) EMPTY(OLED_Update) EMPTY(LED_Init) EMPTY(LED_Tick)
EMPTY(Key_Init) EMPTY(Key_Tick) EMPTY(AD_Init) EMPTY(Timer_Init) EMPTY(QMI8658_Init) EMPTY(QMC6309_Init)
EMPTY(SPA06_Init) EMPTY(VL53L1X_Init) EMPTY(PAA3905_Init) EMPTY(NRF24L01_Init) EMPTY(Store_Init)
void OLED_Printf(int a,int b,int c,const char *f,...){(void)a;(void)b;(void)c;(void)f;}
void OLED_Clear(void){CHECK(oledNextSlice==64);oledNextSlice=oledChars=0;}
void OLED_UpdateSlice(uint8_t slice){CHECK(slice<64&&slice==oledNextSlice++&&oledChars==64&&mask==0);}
void OLED_ShowChar(int16_t x,int16_t y,char c,uint8_t font){
    CHECK(x==(int16_t)(oledChars%16*8)&&y==(int16_t)(oledChars/16*16));
    CHECK(c>=32&&c<=126&&font==OLED_8X16&&mask==0);
    ++oledChars;
}
void LED_SetMode(int a,int b){(void)a;(void)b;}
float AD_GetBatteryVoltage(void){return stubVoltage;}
void Serial_Init(uint32_t b){stubBaud=b;}
void Serial_ChangeMode(uint8_t m){(void)m;}
uint8_t Serial_TryWrite(const uint8_t *b,uint16_t n){CHECK(n==(G9_BENCH_CAPTURE?96:32));if(stubTxBlocked)return 0;memcpy(txReply,b,n);++serialReplies;return 1;}
uint8_t Serial_ReadRaw(uint8_t *b){(void)b;return 0;}
static uint8_t radioBusy;
uint8_t NRF24L01_SendPoll(uint32_t now){(void)now;uint8_t done=radioBusy;radioBusy=0;return done;}
uint8_t NRF24L01_IsBusy(void){return radioBusy;}
uint8_t NRF24L01_SendStart(uint32_t now){(void)now;if(radioBusy)return 0;radioBusy=1;++radioSends;return 1;}
static uint8_t foreignAhead, queuedPipe;
uint8_t NRF24L01_Receive(void){
    if(radioBusy||!radioPending)return 0;
    if(foreignAhead){
        if(foreignAhead==2)queuedPipe=NRF24L01_RxPipe;
        NRF24L01_RxPipe=1;
        if(!--foreignAhead)radioPending=2;
        return 1;
    }
    if(radioPending==2)NRF24L01_RxPipe=queuedPipe;
    radioPending=0;
    return 1;
}
void Perf_Init(void){memset((void*)&Perf,0,sizeof(Perf));FlightMillis=0;}
uint32_t Perf_Begin(void){return 0;}
void Perf_End(uint32_t start,uint8_t phase){(void)start;(void)phase;Perf.last_cycles=stubCycles;if(stubCycles>Perf.max_cycles)Perf.max_cycles=stubCycles;if(stubCycles>=72000)++Perf.overruns;}
void Perf_DelayUs(uint32_t us){(void)us;}
void Perf_DelayCycles(uint32_t c){(void)c;}
void Perf_StackPoll(void){}
void SensorHub_Init(void){memset(&Sensors,0,sizeof(Sensors));Sensors.imu_ready=Sensors.flow_ready=Sensors.range_ready=Sensors.baro_ready=Sensors.mag_ready=1;Sensors.az=2048;Sensors.quality=100;Sensors.observation=0x3f;Sensors.shutter=100;}
uint8_t SensorHub_Imu(uint32_t now){++imuCalls;if(imuMissing)return 0;if(gyroRamp)Sensors.gx=(int16_t)(now-gyroRampOrigin);Sensors.imu_ms=now;Sensors.sample_seen|=1U;return 1;}
uint8_t SensorHub_Range(uint32_t now,uint16_t *mm,uint8_t *status,uint16_t *sigma_q2){
    *sigma_q2=stubSigmaQ2;
    ++rangeCalls;
    if(rangeMissing||now-Sensors.range_ms<40)return RangeNone;
    *mm=(uint16_t)(stubHeight*1000+.5f);*status=0;return RangeOk;
}
uint8_t SensorHub_Baro(uint32_t now){if(baroMissing)return 0;Sensors.baro_ms=now;Sensors.sample_seen|=8U;Sensors.pressure=stubPress;Sensors.temperature=25;return 1;}
uint8_t SensorHub_Mag(uint32_t now){Sensors.mag_ms=now;Sensors.sample_seen|=16U;return 1;}
uint8_t SensorHub_Flow(uint32_t now){++flowCalls;if(flowMissing)return 0;Sensors.flow_interval_ms=stubFlowInterval;Sensors.flow_ms=now;Sensors.sample_seen|=4U;return 1;}
static void remote(int8_t lv,uint8_t key,uint8_t pipe){memset(NRF24L01_RxPacket,0,32);NRF24L01_RxPacket[0]=0x10;NRF24L01_RxPacket[2]=(uint8_t)lv;NRF24L01_RxPacket[5]=key;NRF24L01_RxPipe=pipe;radioPending=1;flight_foreground();}
static void advance(unsigned ms,uint8_t heartbeat){for(unsigned i=0;i<ms;++i){++FlightMillis;if(heartbeat&&FlightMillis%100==0)remote(0,0,0);TIM1_UP_IRQHandler();flight_foreground();}}
uint8_t Store_SaveChecked(void){
    Store_Busy=1;++saves;RcLH=RcLV=RcRH=RcRV=0;RcKey=1;RcPending=1;
    /* Foreground is blocked in flash; only interrupts can run, never recurse. */
    for(unsigned i=0;i<40;++i){++FlightMillis;TIM1_UP_IRQHandler();}
    CHECK(flight_run(&flight)==STATE_STOP);for(unsigned i=0;i<4;++i)CHECK(motor[i]==0);Store_Busy=0;return !flash_fail;
}
static void expect_stopped(void){CHECK(flight_run(&flight)==STATE_STOP);for(unsigned i=0;i<4;++i)CHECK(motor[i]==0);}
static void ready(void){stop_flight();remote(0,1,0);advance(16,0);CHECK(flight_run(&flight)==STATE_READY);}
static void run_manual(void){ready();remote(30,0,0);advance(8,0);CHECK(flight_run(&flight)==STATE_RUNNING);}
static void queue_sample(uint8_t type,uint16_t seq,const uint8_t *payload,uint8_t length,uint32_t stamp){
    uint8_t b[32]={0};uint16_t crc=0xffff;
    b[0]=0x90;b[1]=1;b[2]=type;b[3]=length;b[4]=(uint8_t)seq;b[5]=(uint8_t)(seq>>8);
    for(unsigned i=0;i<4;++i)b[6+i]=(uint8_t)(stamp>>(8*i));
    b[28]=42;if(length)memcpy(b+10,payload,length);
    for(unsigned i=0;i<30;++i){crc^=(uint16_t)b[i]<<8;for(unsigned j=0;j<8;++j)crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);}
    b[30]=(uint8_t)crc;b[31]=(uint8_t)(crc>>8);
    receive_link(b,1);
}
static void request_sample(uint8_t type,uint16_t seq,const uint8_t *payload,uint8_t length,uint32_t stamp){
    unsigned before=serialReplies;queue_sample(type,seq,payload,length,stamp);advance(16,0);CHECK(serialReplies==before+1);CHECK(txReply[4]==(uint8_t)seq&&txReply[28]==42);
}
static void request(uint8_t type,uint16_t seq,const uint8_t *payload,uint8_t length){request_sample(type,seq,payload,length,FlightMillis);}
#if !G9_BENCH_CAPTURE
/* Compare D output for a real slow change and for near-Nyquist noise. */
static float vel_diff_ratio(float hz) {
    PID_t old={0},vel;
    old.Kd=1;
    old.OutMin=-1000;
    old.OutMax=1000;
    vel=old;
    float ref=0,cur=0;
    for(unsigned i=0;i<375;++i) {
        vel.Actual=old.Actual=sinf(6.2831853f*hz*.008f*i);
        PID_Update(&old,.008f);
        PID_UpdateVel(&vel);
        if(i>=125) {
            ref+=old.Out*old.Out;
            cur+=vel.Out*vel.Out;
        }
    }
    return sqrtf(cur/ref);
}

static void test_zero_reference(void) {
    ZeroWindow w;
    int16_t raw[6]={-61,-73,1841,0,14,7};
    uint16_t words[11]={0,46,135,(uint16_t)-186,0,0,0,11,12,13,14};
    memset(&w,0,sizeof(w));
    CHECK(zero_push(&w,raw,2,0)==ZeroMotion && w.reason==3 && w.detail==1841);
    CHECK(zero_push(&w,raw,4,-158)==ZeroMotion);
    CHECK(zero_push(&w,raw,6,-257)==ZeroMotion);
    raw[2]=1791;
    CHECK(zero_push(&w,raw,8,-256)==ZeroMotion);
    raw[2]=1841;
    for(unsigned pass=0;pass<2;++pass) {
        memset(&w,0,sizeof(w));
        int16_t prior=pass ? (int16_t)words[3] : -186;
        for(unsigned i=0;i<ZeroCount;++i)
            CHECK(zero_push(&w,raw,2*i,prior)==(i+1==ZeroCount ? ZeroWrite : ZeroSample));
        CHECK(!w.reason);
        zero_store(&w,words);
        CHECK(words[1]==46 && words[2]==135 && (int16_t)words[3]==-186);
        CHECK(words[4]==0 && words[5]==14 && words[6]==7);
        for(unsigned j=7;j<11;++j)CHECK(words[j]==j+4);
    }
    memset(&w,0,sizeof(w));
    raw[0]=161;
    CHECK(zero_push(&w,raw,2,-207)==ZeroMotion && w.reason==1);
    raw[0]=0;raw[5]=81;
    CHECK(zero_push(&w,raw,4,-207)==ZeroMotion && w.reason==6);

    // A stored offset must never mask a large instantaneous rotation.
    for(unsigned axis=3;axis<6;++axis){
        int16_t sample[6]={19,36,1895,0,0,0};
        memset(&w,0,sizeof(w));
        sample[axis]=80;
        CHECK(zero_push(&w,sample,0,-154)==ZeroSample);
        sample[axis]=48;
        CHECK(zero_push(&w,sample,2,-154)==ZeroSample);
        sample[axis]=47;
        CHECK(zero_push(&w,sample,4,-154)==ZeroMotion && w.reason==ZeroSpread+axis && w.detail==33);
        memset(&w,0,sizeof(w));
        sample[axis]=axis==5 ? -81 : -97;
        CHECK(zero_push(&w,sample,0,-154)==ZeroMotion && w.reason==ZeroRange+axis);
    }
    for(unsigned axis=3;axis<=4;++axis) {
        int16_t sample[6]={46,135,2045,0,0,0};
        int sign=axis==3 ? -1 : 1;
        memset(&w,0,sizeof(w));
        for(unsigned i=0;i<ZeroCount;++i) {
            sample[axis]=sign*(i%100==15 ? 83 : 76);
            CHECK(zero_push(&w,sample,2*i,-3)==(i+1==ZeroCount ? ZeroWrite : ZeroSample));
        }
        zero_store(&w,words);
        CHECK((int16_t)words[axis+1]==sign*76);
        memset(&w,0,sizeof(w));
        sample[axis]=sign*81;
        for(unsigned i=0;i<ZeroCount;++i)
            CHECK(zero_push(&w,sample,2*i,-3)==(i+1==ZeroCount ? ZeroMotion : ZeroSample));
        CHECK(w.reason==ZeroRange+axis && w.detail==sign*81);
    }
}

static void test_floor_bias(void) {
    uint32_t prev=Sensors.range_ms;
    float range=Sensors.range_m;
    uint8_t seen=Sensors.sample_seen,seed=AttitudeSeeded;
    int16_t old[6]={AX,AY,AZ,GX,GY,GZ};
    float v[6]={0,0,1,0,0,0};
    uint32_t now=0;

    /* Raw chip readings from the floor test; corrected rates in body axes. */
    AX=22;AY=88;AZ=2031;GX=-58;GY=-6;GZ=-4;
    AttitudeSeeded=0;
    Sensors.sample_seen|=2U;
    for(unsigned i=0;i<ZeroCount;++i){
        now+=2; Sensors.range_ms=now; Sensors.range_m=.016f;
        v[2]=.94f; v[3]=DEG_TO_RAD;
        rest_gyro(v,now);AttitudeSeeded=1;
        CHECK(fabsf(v[3]-DEG_TO_RAD)<1.e-6f);
    }
    v[2]=1;
    for(unsigned phase=0;phase<6;++phase) {
        for(unsigned i=0;i<ZeroCount;++i) {
            now+=2;
            if(phase==3 && i==512) now+=2; /* missing IMU sample */
            Sensors.range_ms=phase==1 ? now-102 : now;
            Sensors.range_m=phase==0 || phase==5 ? .8f : 0;
            AX=22+(phase==2 ? (int)i/24 : 0); /* gradual tilt */
            v[3]=(phase==5 ? 1.f : .5f)*DEG_TO_RAD;
            v[4]=-.125f*DEG_TO_RAD;
            v[5]=.25f*DEG_TO_RAD;
            rest_gyro(v,now);
            AttitudeSeeded=1;
            if(phase<4) CHECK(fabsf(v[3]*RAD_TO_DEG-.5f)<.001f);
            if(phase==4 && i==ZeroCount-1) CHECK(fabsf(v[3])+fabsf(v[4])<.00001f);
            if(phase==5) CHECK(fabsf(v[3]*RAD_TO_DEG-.5f)<.001f);
            CHECK(fabsf(v[5]*RAD_TO_DEG-.25f)<.001f);
        }
        /* Start each negative case with an empty window. */
        if(phase<4) {
            Sensors.range_m=.8f;
            rest_gyro(v,now);
        }
    }
    AttitudeSeeded=0;Sensors.sample_seen=0;
    rest_gyro(v,now+2);
    AttitudeSeeded=seed;
    Sensors.range_ms=prev;Sensors.range_m=range;Sensors.sample_seen=seen;
    AX=old[0];AY=old[1];AZ=old[2];GX=old[3];GY=old[4];GZ=old[5];
}

static void test_imu_bands(void) {
    float slow=vel_diff_ratio(1),fast=vel_diff_ratio(50);
    printf("D RMS ratio: 1Hz %.4f, 50Hz %.4f\n",slow,fast);
    CHECK(slow>.99f && slow<=1.001f && fast<.8f);

    /* Z vibration at 125 Hz and alternating yaw rates at 500 samples/s.
     * Taking only the last sample would alias both into a constant. */
    float yaw=FC_State.yaw;
    for(unsigned i=0;i<40;++i) {
        Sensors.az=2304;Sensors.gz=160;advance(2,0);
        Sensors.az=2048;Sensors.gz=-160;advance(2,0);
        Sensors.az=1792;Sensors.gz=160;advance(2,0);
        Sensors.az=2048;Sensors.gz=-160;advance(2,0);
        CHECK(fabsf(FC_State.climb)<.003f);
    }
    CHECK(fabsf(FC_State.yaw-yaw)<.001f);
    CHECK(gz>9.99f && gz<10.01f);
    Sensors.gz=0;
    advance(8,0);
}
#endif

int main(int argc,char **argv){
#if G9_COMPACT_NAV || G9_DELAYED_NAV
    (void)argc;(void)argv;
    flight_initialize();
    const unsigned delayed=FC_NavigationActive();
#if G9_DELAYED_NAV
    CHECK(delayed && !FC_ProfileReady());
#else
    CHECK(!delayed && FC_ProfileReady());
#endif
    advance(800,1);
    request(1,0,NULL,0);
    CHECK(txReply[10]==0 && (txReply[15]&14)==(delayed ? 10 : 6));
    CHECK(FC_SetParameter(21,1-delayed));
    CHECK(Flight_ProtocolCommand(FL_ApplyParameters,1)==0);
    advance(800,1);
    CHECK(!FC_ProfileReady() && FC_NavigationActive()==delayed);
    remote(0,1,0);advance(20,1);expect_stopped();
    CHECK(flight.cause==CauseProfile && Flight_ProtocolCommand(FL_Arm,2)==7);
    CHECK(FC_SetParameter(21,delayed));
    CHECK(Flight_ProtocolCommand(FL_ApplyParameters,3)==0);
    advance(800,1);
    CHECK(FC_ProfileReady() && FC_State.vertical_valid);
    run_manual();
    advance(200,1);
    CHECK(flight_run(&flight)==STATE_RUNNING && FC_State.vertical_valid);
    FC_WorkerStatus_t w;
    FC_NavigationWorkerStatus(FlightMillis,&w);
    CHECK((w.published>0)==delayed && !w.fault && !w.deadlines);
    remote(0,2,0);advance(4,0);expect_stopped();
    return 0;
#elif G9_BENCH_CAPTURE
    flight_initialize();CHECK(stubBaud==921600);Sensors.ax=100;Sensors.ay=-200;Sensors.gx=32;Sensors.gy=-64;Sensors.gz=16;
    imuMissing=1;Sensors.imu_ready=0;advance(4,0);CHECK(serialReplies==2);
    CHECK(!(txReply[80]&1U)&&!(txReply[81]&1U));expect_stopped();
    imuMissing=0;Sensors.imu_ready=1;
    advance(2000,1);expect_stopped();CHECK(serialReplies==1002);
    CHECK(!memcmp(txReply,"G9CP",4)&&txReply[4]==2&&(txReply[5]&1)&&txReply[6]==96);
    for(unsigned i=1;i<=7;++i)CHECK(Flight_ProtocolCommand((uint8_t)i,1)==7);
    RcPending=1;RcKey=1;RcLH=RcLV=RcRH=RcRV=0;advance(8,0);expect_stopped();
    flight.phase=PhaseFlight;Throttle=70;rate_control();for(unsigned i=0;i<4;++i)CHECK(motor[i]==0);
    advance(2,0);expect_stopped();
    stubTxBlocked=1;advance(100,0);CHECK(CaptureDropped>=43);CHECK(((CaptureHead-CaptureTail)&7)==7);
    stubTxBlocked=0;advance(100,0);CHECK(CaptureHead==CaptureTail&&mask==0);
    imuMissing=1;unsigned before=serialReplies;uint32_t heldImu=Sensors.imu_ms;
    advance(20,0);CHECK(serialReplies==before+10);CHECK(Sensors.imu_ms==heldImu);expect_stopped();
    /* Failed initialization remains visible even with no first IMU/flow sample. */
    Sensors.imu_ready=0;Sensors.sample_seen&=(uint8_t)~5U;flowMissing=1;
    advance(2,0);CHECK(!(txReply[80]&1U)&&!(txReply[81]&5U));CHECK(txReply[78]==255&&txReply[79]==255);
    /* Native golden frame exercises independent ready/seen and 32-bit diagnostics. */
    Sensors.mag_ready=0;Sensors.sample_seen|=5U;Sensors.flow_interval_ms=32;
    Sensors.flow_resyncs=0x12345678;Sensors.imu_misses=0x87654321;Sensors.bus_errors=0xfedcba98;
    advance(2,0);CHECK(txReply[80]==14&&txReply[81]==31&&txReply[78]==32);expect_stopped();
    if(argc==2) { FILE *f=fopen(argv[1],"wb");CHECK(f!=NULL);CHECK(fwrite(txReply,1,96,f)==96);fclose(f); }
    printf("PASS motors-disabled capture: %u checks\n",checks);return 0;
#else
    (void)argc;(void)argv;
    flight_initialize();advance(2000,0);expect_stopped();CHECK(AttitudeSeeded&&FC_State.vertical_valid);CHECK(imuCalls==1000&&rangeCalls==250&&flowCalls==250);
    /* Fresh raw pressure must not refresh the accepted observation on every read. */
    unsigned reads=0,updates=0;
    for(unsigned i=0;i<384;++i){
        uint32_t raw=Sensors.baro_ms,age=FC_State.baro_age_ms;
        advance(1,0);
        if(raw!=Sensors.baro_ms)++reads;
        if(FC_State.baro_age_ms<age)++updates;
    }
    CHECK(reads==12 && updates==4 && FC_State.vertical_valid);
    /* Sub-Pa steps survive conversion and keep the correct sign and zero. */
    CHECK(BaroRelM==0);
    stubPress=101324.75f;advance(32,0);CHECK(fabsf(BaroRelM-.0208f)<.0001f);
    stubPress=101326.0f;advance(32,0);CHECK(fabsf(BaroRelM+.0833f)<.0001f);
    stubPress=101325.0f;advance(32,0);CHECK(BaroRelM==0);
    test_zero_reference();
    test_floor_bias();
    /* 151328Z ALT. The stored offsets put the stationary residual at
       -2 deg/s even though gravity remains within half a degree of level. */
    {
        int16_t old[6]={AXOffset,AYOffset,AZOffset,GXOffset,GYOffset,GZOffset};
        AXOffset=46;AYOffset=135;AZOffset=-3;GXOffset=-64;GYOffset=25;GZOffset=0;
        Sensors.ax=36;Sensors.ay=165;Sensors.az=2045;
        Sensors.gx=-77;Sensors.gy=-7;Sensors.gz=0;
        stubHeight=.016f;
        FC_SeedAttitude(0,-.866f,.5f,.6f);
        advance(2300,0);expect_stopped();
        CHECK(fabsf(gx)<.01f&&fabsf(gy)<.01f);
        CHECK(fabsf(Roll-.28f)<.1f&&fabsf(Pitch-.84f)<.1f&&fabsf(Yaw)>20);
        CHECK(GYOffset==25&&GXOffset==-64&&AYOffset==135);
        AXOffset=old[0];AYOffset=old[1];AZOffset=old[2];
        GXOffset=old[3];GYOffset=old[4];GZOffset=old[5];
        Sensors.ax=Sensors.ay=Sensors.gx=Sensors.gy=0;Sensors.az=2048;stubHeight=.477f;
        FC_ResetEstimator();AttitudeSeeded=0;advance(600,0);
    }
    test_imu_bands();
    /* Unobserved acceleration must not integrate forever on a stopped board. */
    Sensors.ax=256;Sensors.ay=-512;Sensors.az=1792;
    Sensors.gx=-112;Sensors.gy=48;Sensors.gz=176;
    advance(4,0);
    CHECK(ax==.25f && ay==-.125f && az==.875f);
    CHECK(fabsf(gx-3)<.001f && fabsf(gy+7)<.001f && fabsf(gz+11)<.001f);
    Sensors.ax=Sensors.ay=Sensors.gx=Sensors.gy=Sensors.gz=0;Sensors.az=2048;
    advance(240,0);
    /* Preempted, invalid and failed foreground reads cannot refresh range. */
    uint32_t old_range=Sensors.range_ms,old_bus=Sensors.bus_errors;
    range_result=RangeOk;range_stamp=FlightMillis-17;range_mm=900;
    range_tick(FlightMillis);CHECK(Sensors.range_ms==old_range);
    range_result=RangeInvalid;range_tick(FlightMillis);CHECK(Sensors.range_ms==old_range);
    range_result=RangeFault;range_tick(FlightMillis);
    CHECK(Sensors.range_ms==old_range&&Sensors.bus_errors==old_bus+1);
    range_foreground();
    CHECK(Flight_ProtocolCommand(1,1)==7); // telemetry/boot never supplies an RC heartbeat
    remote(0,1,1);advance(8,0);expect_stopped();CHECK(!RcSeen&&RcReceived==0); // PC pipe cannot impersonate RC
    remote(0,0,0);advance(1,0);CHECK(RcReceived==1&&RcSeen&&RcRxGapMax==0);
    advance(136,0);remote(0,0,0);advance(1,0);CHECK(RcReceived==2&&RcRxGapMax==137&&RcApplyGapMax==137);
    ready();CHECK(Flight_ProtocolCommand(2,2)==0);CHECK(FC_State.mission_active);advance(16,1);
    remote(20,0,0);advance(8,0);CHECK(!FC_State.mission_active); // manual takeover cancels navigation
    remote(0,2,0);advance(2,0);expect_stopped();CHECK(flight.stop==StopRemote); // emergency before other work
    run_manual();imuMissing=1;advance(24,0);expect_stopped();CHECK(flight.stop==StopImu);imuMissing=0;advance(40,1);
    flight.selected=flight.mode=MODE_ALT;run_manual();rangeMissing=baroMissing=1;advance(3000,1);expect_stopped();CHECK(!FC_State.mission_active);
    rangeMissing=baroMissing=0;advance(2000,1);flight.selected=flight.mode=MODE_ALT;
    ready();CHECK(Flight_ProtocolCommand(2,3)==0);advance(600,0);CHECK(!FC_State.mission_active);CHECK(loops.axis[SpeedClimb].Target<0); // RF watchdog not fed by foreground work
    stop_flight();advance(40,1);run_manual();stubCycles=144000;advance(1,1);expect_stopped();CHECK(flight.stop==StopDeadline);
    stubCycles=12000;advance(1,1);
    run_manual();MaintenanceBusy=1;advance(1,0);expect_stopped();MaintenanceBusy=0;
    ready();remote(0,2,0);advance(2,0);expect_stopped();CHECK(Flight_ProtocolCommand(5,4)==9);flight_foreground();CHECK(saves==1);advance(16,0);expect_stopped();
    /* Actual coherent telemetry hook: timings, raw sensor mapping, PID scales. */
    uint8_t bytes[18],length;uint32_t sample;
    CHECK(Flight_ProtocolTelemetry(34,bytes,&length,&sample));CHECK(length==18&&bytes[4]==0&&bytes[5]==8);
    CHECK(Flight_ProtocolTelemetry(50,bytes,&length,&sample));CHECK(sample==FlightMillis&&length==18);
    CHECK(bytes[0]==31&&bytes[1]==31);CHECK(bytes[12]==8&&bytes[13]==0);
    uint8_t seen=Sensors.sample_seen;Sensors.imu_ready=0;Sensors.sample_seen&=(uint8_t)~1U;
    CHECK(Flight_ProtocolTelemetry(50,bytes,&length,&sample));CHECK(bytes[0]==30&&bytes[1]==30&&bytes[2]==255&&bytes[3]==255);
    Sensors.imu_ready=1;Sensors.sample_seen=seen;
    request(1,100,0,0);CHECK(txReply[10]==0); // foreground mailbox -> ISR Service -> foreground reply
    uint32_t rcBefore=LastRcMs;uint8_t group=32;
    for(unsigned i=0;i<40;++i){request(2,(uint16_t)i,&group,1);CHECK(txReply[0]==0x92);}
    CHECK(LastRcMs==rcBefore);
    uint8_t save=5;request(3,101,&save,1);CHECK(txReply[10]==9);CHECK(saves==2);
    uint8_t operation[2]={101,0};request(12,1,operation,2);CHECK(txReply[10]==0);
    expect_stopped();
    /* SensorHub owns the integration interval. Missing bursts must not dilute
       the first known 8 ms increment by time since the last published sample. */
    stubHeight=.477f;
    float history_x=123,history_y=-123;
    float history_z;
    CHECK(FC_FlowGyro(FlightMillis,8,&history_x,&history_y,&history_z));
    CHECK(Flight_ProtocolCommand(6,200)==0);
    CHECK(!FC_FlowGyro(FlightMillis,8,&history_x,&history_y,&history_z));
    Sensors.observation=0x3f;Sensors.motion=0x80;Sensors.dx=-1;Sensors.dy=0;
    advance(8,0);CHECK(!FC_FlowGyro(FlightMillis,8,&history_x,&history_y,&history_z)&&FC_State.flow_forward==0);
    advance(72,0);CHECK(FC_State.flow_forward>.1f);
    flowMissing=1;advance(24,0);flowMissing=0;advance(8,0);
    CHECK(FC_State.flow_forward>.1f&&FC_State.flow_forward<.15f);
    Sensors.dx=0;Sensors.motion=0;
    /* Lose and reacquire the fix during takeoff, then lose it on a live leg.
       An obsolete velocity estimate/integral must not generate tilt targets. */
    stubHeight=.8f;FC_ResetEstimator();AttitudeSeeded=0;
    advance(2000,1);ready();CHECK(Flight_ProtocolCommand(2,201)==0);advance(600,1);
    CHECK(FC_State.target_height==1.f);
    CHECK(FC_State.horizontal_valid&&FC_State.mission_active);
    loops.axis[SpeedForward].Integral=20;loops.axis[SpeedRight].Integral=-20;
    flowMissing=1;advance(240,1);
    CHECK(!FC_State.horizontal_valid&&FC_State.mission_active);
    CHECK(loops.axis[AngleRoll].Target==0&&loops.axis[AnglePitch].Target==0);
    CHECK(loops.axis[SpeedForward].Integral==0&&loops.axis[SpeedRight].Integral==0);
    CHECK(!loops.axis[SpeedForward].Primed&&!loops.axis[SpeedRight].Primed);
    advance(400,1);CHECK(FC_State.mission_state==FC_TAKEOFF);
    CHECK(FC_State.command_forward==0&&FC_State.command_right==0);
    flowMissing=0;advance(1200,1);
    CHECK(FC_State.horizontal_valid&&FC_State.mission_state==FC_TAKEOFF);
    for(unsigned i=1;i<=10;++i){stubHeight=.8f+.02f*i;advance(80,1);}
    CHECK(FC_State.mission_state==FC_TRACK&&FC_State.target_x>4.9f);
    CHECK(loops.pos_mode==HorizontalWaypoint&&fabsf(loops.applied_kp[0]-loops.axis[SpeedForward].Kp*3)<.00001f);
    CHECK(Flight_ProtocolTelemetry(61,bytes,&length,&sample));
    CHECK((bytes[8]+256*bytes[9])==1500&&(bytes[16]+256*bytes[17])==1500);
    // One lost exposure resets confidence. Hold still while acquiring,
    // then resume this leg only once a new fusion is published.
    flowMissing=1;advance(8,1);flowMissing=0;advance(720,1);
    CHECK(FC_State.mission_state==FC_HOLD&&!FC_State.horizontal_valid);
    CHECK(FC_State.command_forward==0&&FC_State.command_right==0);
    advance(560,1);
    CHECK(FC_State.mission_state==FC_TRACK&&FC_State.horizontal_valid);
    CHECK(FC_State.command_forward>0&&FC_State.mission_reason==0);
    flowMissing=1;advance(240,1);CHECK(FC_State.mission_state==FC_HOLD);
    advance(400,1);CHECK(FC_State.mission_state==FC_LAND);
    CHECK(loops.axis[AngleRoll].Target==0&&loops.axis[AnglePitch].Target==0);
    flowMissing=0;advance(80,1);CHECK(!FC_State.horizontal_valid&&FC_State.mission_state==4);
    advance(1200,1);CHECK(FC_State.horizontal_valid&&FC_State.mission_state==4);
    stop_flight();
    /* A newly invalid vertical solution must clear its integrator before the
       same phase can run the height PID; limited thrust remains latched. */
    flight.selected=flight.mode=MODE_ALT;run_manual();loops.axis[SpeedClimb].Integral=23;
    rangeMissing=baroMissing=1;advance(240,1);
    CHECK(flight.phase==PhaseLimited&&flight.mode==MODE_ALT&&Throttle<=30);
    int fallback=Throttle;
    CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample) && length==18 && sample==FlightMillis);
    CHECK(bytes[0]==1 && bytes[1]==PhaseLimited && bytes[2]==MODE_ALT && bytes[3]==MODE_ALT);
    CHECK(bytes[4]==CauseVertical && !(bytes[7]&1U) && bytes[16]==fallback);
    CHECK(!Flight_Stopped());
    CHECK(Flight_ProtocolCommand(4,202)==7);
    remote(82,4,0);advance(12,0);
    CHECK(flight.phase==PhaseLimited&&flight.mode==MODE_ALT&&Throttle==fallback);
    remote(0,0,0);advance(84,0);CHECK(flight.phase==PhaseLimited&&Throttle==fallback);
    CHECK(loops.axis[SpeedClimb].Integral==0&&!loops.axis[SpeedClimb].Primed);
    stop_flight();rangeMissing=baroMissing=0;
    /* Real main must integrate the calibrated gyro over a 32ms optical burst,
       rather than using the gyro at its delayed endpoint. Keep motors stopped. */
    CHECK(Flight_ProtocolCommand(6,202)==0);
    gyroRampOrigin=FlightMillis;gyroRamp=1;Sensors.gx=0;
    advance(200,1);while((FlightMillis&7U)!=7U)advance(1,1);
    FC_NavDiagnostics_t flowBefore,flowAfter;
    FC_NavigationDiagnostics(FlightMillis,&flowBefore);
    CHECK(flowBefore.prepared>0);
    flowMissing=1;advance(24,1);flowMissing=0;stubFlowInterval=32;advance(8,1);
    FC_NavigationDiagnostics(FlightMillis,&flowAfter);
    CHECK(flowAfter.prepared==flowBefore.prepared&&flowAfter.missing==flowBefore.missing+3);
    CHECK(Sensors.flow_ms==FlightMillis&&!FC_State.horizontal_valid);
    CHECK(flowAfter.accepted_flow==flowBefore.accepted_flow);
    float expectedMean=((float)(Sensors.flow_ms-gyroRampOrigin)-48-16)/16*DEG_TO_RAD;
    CHECK(FC_FlowGyro(FlightMillis,32,&history_x,&history_y,&history_z));
    CHECK(fabsf(history_y-expectedMean)<.00001f);
    /* No counts: the IMU moves relative to the lens 12 mm below it.
       Use the current small pitch as an approximation to the exposure mean. */
    float ct=cosf(FC_State.pitch),st=sinf(FC_State.pitch);
    float depth=(FC_State.height+.012f*(1-ct)-.018f*st)/ct;
    float forward=(-expectedMean*(FC_Parameter(8)*depth+.012f)-st*FC_State.climb)/ct;
    CHECK(fabsf(FC_State.flow_forward-1.06f*forward)<.0005f);
    gyroRamp=0;Sensors.gx=0;stubFlowInterval=8;
    /* Opt-in candidate runs through actual IRQ phases and protocol mailbox. */
    stop_flight();CHECK(FC_SetParameter(21,1)&&FC_SetParameter(22,0)&&FC_SetParameter(23,100));
    CHECK(Flight_ProtocolCommand(6,203)==0);Sensors.dx=Sensors.dy=Sensors.motion=0;
    stubHeight=.477f;advance(1104,1);
    FC_NavDiagnostics_t diagnostic;FC_NavigationDiagnostics(FlightMillis,&diagnostic);
    CHECK(diagnostic.enabled&&diagnostic.pending_flow>0&&!diagnostic.valid&&diagnostic.accepted_flow==0);
    advance(160,1);FC_NavigationDiagnostics(FlightMillis,&diagnostic);
    CHECK(diagnostic.valid&&diagnostic.accepted_flow>0&&diagnostic.pending_flow<=16);
    CHECK(Flight_ProtocolTelemetry(51,bytes,&length,&sample));
    CHECK(length==18&&sample==FlightMillis&&bytes[0]==1&&bytes[1]==1&&bytes[2]==2);
    uint8_t external[18]={0};uint16_t sigma=50,quality=900;
    memcpy(external+12,&sigma,2);memcpy(external+14,&quality,2);external[16]=1;
    uint32_t accepted=diagnostic.accepted_external;
    /* Zero-age arrival at each of eight phases must await prediction, retain
       its timestamp and receive OK only after the three-axis commit. */
    for(unsigned phaseOffset=0;phaseOffset<8;++phaseOffset){
        advance(1,1);int16_t height_mm=(int16_t)(FC_State.height*1000);
        memcpy(external+8,&height_mm,2);
        request(9,(uint16_t)(300+phaseOffset),external,18);CHECK(txReply[10]==0);
    }
    FC_NavigationDiagnostics(FlightMillis,&diagnostic);CHECK(diagnostic.accepted_external==accepted+8);
    request_sample(9,308,external,18,FlightMillis-200);CHECK(txReply[10]==3);
    FC_NavigationDiagnostics(FlightMillis,&diagnostic);CHECK(diagnostic.accepted_external==accepted+8);
    flowMissing=1;advance(240,1);CHECK(!FC_State.horizontal_valid);
    flowMissing=0;advance(1248,1);CHECK(FC_State.horizontal_valid);
    /* Saturate the external TX slot and issue a normal STOP while blocked. */
    ready();
    uint8_t stop=0;unsigned sent=serialReplies;
    stubTxBlocked=1;
    uint32_t observation=FlightMillis;
    queue_sample(9,309,external,18,observation);advance(16,0);
    CHECK(ExternalReplyPending&&!ExternalPending&&!FL_ExternalBusy()&&serialReplies==sent);
    CHECK(ExternalReply[10]==0);
    queue_sample(3,102,&stop,1,FlightMillis);advance(8,0);
    expect_stopped();CHECK(ReplyPending&&ExternalReplyPending);
    stubTxBlocked=0;flight_foreground();
    CHECK(serialReplies==sent+1&&txReply[4]==102&&txReply[10]==0);
    flight_foreground();
    CHECK(serialReplies==sent+2&&txReply[4]==(309&255)&&txReply[10]==0);
    FC_NavigationDiagnostics(FlightMillis,&diagnostic);accepted=diagnostic.accepted_external;
    request_sample(9,309,external,18,observation);
    FC_NavigationDiagnostics(FlightMillis,&diagnostic);
    CHECK(txReply[10]==0&&diagnostic.accepted_external==accepted);

    /* Pause a real foreground job, preempt it until the publication expires,
       then ensure its completion cannot overwrite the recovered epoch. */
    ready();
    FC_WorkerStatus_t prior,after;
    FC_NavigationWorkerStatus(FlightMillis,&prior);
    CHECK(!prior.fault&&prior.age_ms<=8);
    queue_sample(9,310,external,18,FlightMillis);
    for(unsigned i=0;i<8&&!ExternalPending;++i){++FlightMillis;TIM1_UP_IRQHandler();}
    CHECK(ExternalPending&&FL_ExternalBusy()&&FC_NavigationBegin(FlightMillis));
    FC_NavigationCompute();
    for(unsigned i=0;i<18;++i){++FlightMillis;TIM1_UP_IRQHandler();}
    expect_stopped();
    CHECK(!FC_NavigationFinish(FlightMillis)&&!FL_ExternalBusy());
    CHECK(ExternalReplyPending&&ExternalReply[10]==7&&!ExternalPending);
    FC_NavigationWorkerStatus(FlightMillis,&after);
    CHECK(after.epoch!=prior.epoch&&after.deadlines>prior.deadlines&&!after.busy);
    advance(1280,1);FC_NavigationWorkerStatus(FlightMillis,&after);
    CHECK(!after.fault&&after.age_ms<=8&&FC_State.vertical_valid&&FC_State.horizontal_valid);
    CHECK(Flight_ProtocolCommand(5,103)==9);flight_foreground();advance(1280,1);
    CHECK(FC_State.horizontal_valid&&FC_State.vertical_valid&&mask==0);
    expect_stopped();CHECK(FC_SetParameter(21,0));CHECK(Flight_ProtocolCommand(6,204)==0);
    /* The extension may push only to the PC pipe. Test the actual foreground
       send path with a 100 ms RC heartbeat and stop the lease explicitly. */
    const uint8_t push[2]={11,4},cancel[2]={0,0};
    queue_sample(13,400,push,2,FlightMillis);LinkPending=2;
    advance(8,0);CHECK(NRF24L01_TxPacket[0]==0x91&&NRF24L01_TxPacket[10]==5);
    advance(16,0);CHECK(NRF24L01_TxPacket[0]==0x91);
    queue_sample(13,401,push,2,FlightMillis);LinkPending=3;
    advance(20,0);
    unsigned pushed=0;
    for(unsigned t=0;t<1000;++t){
        unsigned previous=radioSends;
        if(t%100==0){
            memset(NRF24L01_RxPacket,0,32);
            NRF24L01_RxPipe=0;NRF24L01_RxPacket[0]=0x11;radioPending=1;
        }
        advance(1,0);
        if(t%100==0){
            CHECK(radioSends==previous+1&&NRF24L01_TxPacket[0]==0x12);
            CHECK(!memcmp(NRF24L01_TxAddress,NRF24L01_RxAddress,5));
        }else if(previous!=radioSends){
            CHECK(t%50>=6&&t%50<40&&NRF24L01_TxPacket[0]==31&&NRF24L01_TxPacket[1]==0x93);
            CHECK(!memcmp(NRF24L01_TxAddress,NRF24L01_PcAddress,5));
            ++pushed;
        }
    }
    /* A pending frame survives the RC guard slot. */
    CHECK(pushed>=150&&pushed<=200);
    queue_sample(13,402,cancel,2,FlightMillis);LinkPending=3;
    advance(10,0);CHECK(NRF24L01_TxPacket[0]==31&&NRF24L01_TxPacket[1]==0x91&&NRF24L01_TxPacket[10]==0);
    unsigned quiet=radioSends;advance(24,0);CHECK(quiet==radioSends);
    RcRxSeen=1;LastRcReceivedMs=FlightMillis;
    ReplyPending=1;ReplySource=3;LinkReply[0]=0x91;
    quiet=radioSends;flight_foreground();CHECK(quiet==radioSends&&ReplyPending);
    advance(6,0);CHECK(radioSends==quiet+1&&!ReplyPending);
    /* Even outside the guard, two foreign PC frames followed by RC
       must win over a pending PC reply. */
    advance(16,0);
    ReplyPending=1;
    memset(NRF24L01_RxPacket,0,32);
    NRF24L01_RxPacket[0]=0x11;
    NRF24L01_RxPipe=0;radioPending=1;foreignAhead=2;
    quiet=radioSends;
    flight_foreground();
    CHECK(radioSends==quiet+1 && ReplyPending && NRF24L01_TxPacket[0]==0x12);
    advance(6,0);CHECK(!ReplyPending);
    LastRcReceivedMs=0xfffffff0U;
    for(unsigned dt=90;dt<500;++dt)CHECK(radio_reserved(LastRcReceivedMs+dt,1));
    CHECK(!radio_reserved(LastRcReceivedMs+123,0));
    CHECK(!radio_reserved(LastRcReceivedMs+520,1));
    /* Instrumentation uses unsigned clock differences and only real RC input. */
    RcRxGapMax=RcApplyGapMax=0;RcRxSeen=RcSeen=1;
    LastRcReceivedMs=LastRcMs=0xfffffff0UL;FlightMillis=20;
    remote(0,0,0);consume_remote(21);CHECK(RcRxGapMax==36&&RcApplyGapMax==37);
    FlightMillis=121;
    CHECK(Flight_ProtocolTelemetry(48,bytes,&length,&sample));
    uint32_t gap;memcpy(&gap,bytes+4,4);CHECK(gap==101);
    memcpy(&gap,bytes+8,4);CHECK(gap==100);
    /* A foreign PC request cannot take ownership or enter the radio mailbox. */
    FL_Init();
    queue_sample(1, 1, NULL, 0, FlightMillis);
    memcpy(NRF24L01_RxPacket,LinkRequest,32);
    LinkPending=0;
    NRF24L01_RxPipe=1;
    radioPending=1;
    flight_foreground();
    CHECK(!LinkPending);
    bridge_pack(NRF24L01_RxPacket);
    NRF24L01_RxPacket[0]=30;
    radioPending=1;
    flight_foreground();
    CHECK(!LinkPending);
    NRF24L01_RxPacket[0]=31;
    radioPending=1;
    flight_foreground();
    CHECK(LinkPending==3);
    advance(16,0);
    CHECK(FL_Session()==42 && NRF24L01_TxPacket[0]==31 && NRF24L01_TxPacket[1]==0x91);
    CHECK(NRF24L01_TxPacket[2]==1 && NRF24L01_TxPacket[10]==0);
    CHECK(!memcmp(NRF24L01_TxAddress,NRF24L01_PcAddress,5));

    stop_flight();
    /* The board is inclined relative to its existing accelerometer calibration. */
    Store_Data[1]=(uint16_t)-32;Store_Data[2]=43;Store_Data[3]=16;
    Sensors.ax=68; Sensors.ay=-27; Sensors.az=2060;
    Store_Data[4]=180;Store_Data[5]=(uint16_t)-16;Store_Data[6]=(uint16_t)-4;
    LoadParam();
    Sensors.gx=166; Sensors.gy=-10; Sensors.gz=-2;
    unsigned before_reject=saves;
    CHECK(zero_begin(3,0)==9);
    advance(8,0);
    CHECK(ZeroMode==ZeroMotion && ZeroWin.reason==4 && ZeroWin.detail==166);
    CHECK(saves==before_reject && GXOffset==180);
    Sensors.gx=8;
    RollTrim=1.5f; PitchTrim=-2;
    unsigned old_saves=saves;
    uint8_t cal=8, status[]={2,0};
    request(3,2,&cal,1);
    CHECK(txReply[10]==9 && ZeroMode==ZeroSample);
    remote(0,1,0);
    advance(1200,1);
    expect_stopped();
    CHECK(saves==old_saves);
    advance(1000,1);
    request(12,3,status,2);
    CHECK(txReply[10]==0 && saves==old_saves+1 && ZeroMode==ZeroSaved);
    CHECK(AXOffset==-32 && AYOffset==43 && AZOffset==16);
    CHECK(GXOffset==8 && GYOffset==-10 && GZOffset==-2);
    CHECK(RollTrim==1.5f && PitchTrim==-2);
    CHECK(fabsf(ax-70.f/2048)<1.e-5f && fabsf(ay+100.f/2048)<1.e-5f);
    CHECK(AZOffset==16 && (int16_t)Store_Data[1]==-32);
    CHECK(gx==0 && gy==0 && gz==0);
    CHECK(fabsf(Roll+2.8f)<.1f && fabsf(Pitch+1.96f)<.1f && fabsf(Yaw)<.01f);
    expect_stopped();
    RollTrim=PitchTrim=0;
    Sensors.ax=-32; Sensors.ay=43; Sensors.az=2064;

    CHECK(zero_begin(4,0)==9);
    advance(50,0);
    Sensors.ax=100;
    advance(8,0);
    CHECK(ZeroMode==ZeroMotion && saves==old_saves+1);
    CHECK(ZeroWin.reason==ZeroSpread && ZeroWin.detail==132);
    CHECK(zero_begin(5,0)==9);
    imuMissing=1;advance(8,0);imuMissing=0;
    CHECK(ZeroWin.reason==ZeroMissing);
    CHECK(ZeroMode==ZeroMotion && saves==old_saves+1);
    CHECK(zero_begin(6,0)==9);
    remote(0,2,0);advance(8,0);
    CHECK(ZeroMode==ZeroCancel && saves==old_saves+1);
    CHECK(FC_SetParameter(19,1) && FC_ApplyParameters());
    CHECK(zero_begin(7,0)==7 && ZeroMode==ZeroDenied);
    CHECK(ZeroWin.reason==ZeroMatrix);
    CHECK(FC_SetParameter(19,0) && FC_ApplyParameters());
    flash_fail=1;
    Sensors.gx=22; /* failed save must restore the previous gyro words */
    memset(NRF24L01_RxPacket,0,32);
    NRF24L01_RxPipe=0;NRF24L01_RxPacket[0]=0x11;
    NRF24L01_RxPacket[5]=G9_RC_ZERO;NRF24L01_RxPacket[6]=9;
    radioPending=1;
    flight_foreground();
    advance(2200,1);
    CHECK(ZeroMode==ZeroIO && ZeroToken==9 && saves==old_saves+2);
    CHECK(AXOffset==-32 && (int16_t)Store_Data[1]==-32);
    CHECK(GXOffset==8 && Store_Data[4]==8);
    Sensors.gx=8;
    expect_stopped();

    for(unsigned lag=0;lag<=1;++lag){
        CHECK(FC_SetParameter(21,(float)lag) && FC_ApplyParameters());
        FC_ResetEstimator();AttitudeSeeded=0;
        rangeMissing=1;Sensors.ay=43;Sensors.ax=-32;
        advance(320,0);
        float last_x=FC_State.x,last_y=FC_State.y;
        Sensors.ay+=40;Sensors.ax-=20;
        advance(3000,0);expect_stopped();
        CHECK(!FC_State.horizontal_valid && FC_State.vertical_valid);
        CHECK(FC_State.vx==0 && FC_State.vy==0 && FC_State.x==last_x && FC_State.y==last_y);
        Sensors.ay=43;Sensors.ax=-32;rangeMissing=0;stubHeight=.477f;
        advance(2000,0);CHECK(FC_State.horizontal_valid);
    }
    /* 21 Dec. Pilot selected POS via K3/K4 before READY. The first
       useful range arrived after the pressure spike had aged out Z. */
    for(unsigned mode=0;mode<2;mode++){
        CHECK(FC_SetParameter(21,(float)mode) && FC_ApplyParameters());
        FC_ResetEstimator();AttitudeSeeded=0;
        rangeMissing=0;stubHeight=mode?.018f:0;stubPress=101325;advance(480,1);
        CHECK(FC_NavigationActive()==mode);
        flight.selected=flight.mode=MODE_ALT;
        remote(0,3,0);advance(8,0);CHECK(flight.mode==MODE_STAB);
        remote(0,4,0);advance(8,0);CHECK(flight.mode==MODE_ALT);
        remote(0,4,0);advance(8,0);CHECK(flight.mode==MODE_POS);
        ready();CHECK(flight.mode==MODE_POS);
        remote(76,0,0);advance(16,0);CHECK(flight_run(&flight)==STATE_RUNNING);
        stubPress+=mode?40:30;
        for(unsigned j=0;j<8;j++){
            remote(76,0,0);advance(80,0);
            CHECK(flight.mode==MODE_POS&&flight.phase!=PhaseLimited&&!FC_State.mission_active);
            if(j>=3)CHECK(!FC_State.vertical_valid && flight.phase==PhaseInertial && Throttle>30 && Throttle<=LaunchMax &&
                          loops.axis[AngleRoll].Target==0 && loops.axis[AnglePitch].Target==0);
        }
        CHECK(FC_State.baro_age_ms>500);
        CHECK(loops.axis[SpeedClimb].Primed && loops.axis[SpeedClimb].Integral<30);
        remote(76,3,0);advance(4,0);CHECK(flight.mode==MODE_POS);
        /* Reject noisy and geometrically inconsistent first observations.
           The first clean publication must close the bridge without a timer. */
        stubHeight=.103f;rangeMissing=0;stubSigmaQ2=121;
        remote(76,0,0);advance(64,0);
        CHECK(flight.launch_allowed && !FC_State.vertical_valid);
        stubSigmaQ2=8;stubHeight=.18f;
        remote(76,0,0);advance(64,0);
        CHECK(flight.launch_allowed && !FC_State.vertical_valid);
        stubHeight=.103f;remote(76,0,0);
        for(unsigned j=0;j<112;j++) {
            int before=Throttle;
            advance(1,0);
            if(!j)CHECK(!FC_State.vertical_valid);
            CHECK(Throttle<=before+4);
        }
        CHECK(!flight.launch_allowed&&FC_State.vertical_valid&&FC_State.baro_age_ms>500&&flight.mode==MODE_POS);
        stubPress=101325;advance(200,1);
        CHECK(FC_State.baro_age_ms<140&&flight.mode==MODE_POS);
        CHECK(flight.phase!=PhaseLimited&&!FC_State.mission_active);
        FC_State.horizontal_valid=1;CHECK(!horizontal_control());
        stop_flight();
        /* 151328Z, raw tail ages absent. The prop wash step exceeded 2 m.
           Keep the selected vertical loop until a real pressure update. */
        rangeMissing=flowMissing=1;
        Sensors.range_ready=Sensors.flow_ready=0;
        Sensors.sample_seen&=(uint8_t)~6U;
        for(unsigned pilot=MODE_ALT;pilot<=MODE_POS;pilot++){
            FC_ResetEstimator();AttitudeSeeded=0;advance(520,1);
            flight.selected=flight.mode=pilot;
            ready();CHECK(Flight_ProtocolCommand(FL_StartMission,540)==7);
            remote(50,0,0);advance(84,0);stubPress+=35;
            remote(52,0,0);advance(100,0);
            for(unsigned j=0;j<4;j++){remote(68,0,0);advance(100,0);}
            CHECK(flight.phase==PhaseInertial && flight.mode==pilot && Throttle>30);
            CHECK(!FC_State.vertical_valid && !FC_State.horizontal_valid && FC_State.range_age_ms>120);
            stubPress=101325;remote(68,0,0);advance(150,0);
            CHECK(FC_State.vertical_valid && !flight.launch_allowed && flight.phase!=PhaseLimited);
            remote(0,2,0);advance(4,0);expect_stopped();
        }
        baroMissing=1;advance(400,1);CHECK(!FC_State.vertical_valid);
        flight.selected=flight.mode=MODE_ALT;ready();
        remote(50,0,0);advance(32,0);CHECK(flight_run(&flight)!=STATE_RUNNING);
        remote(0,2,0);advance(8,0);expect_stopped();
        flight.selected=flight.mode=MODE_STAB;
        CHECK(Flight_ProtocolCommand(FL_Arm,541)==0);
        remote(46,0,0);advance(80,0);CHECK(Throttle==46 && flight.mode==MODE_STAB);
        remote(0,2,0);advance(4,0);expect_stopped();
        Sensors.range_ready=Sensors.flow_ready=1;
        flowMissing=baroMissing=0;
        /* A new real pressure sample must recover the stopped estimate. */
        advance(200,1);CHECK(FC_State.vertical_valid && FC_State.baro_age_ms<130);
        baroMissing=rangeMissing=1;advance(300,1);CHECK(!FC_State.vertical_valid);
        rangeMissing=0;stubHeight=.477f;advance(240,1);
        CHECK(FC_State.vertical_valid && FC_State.baro_age_ms>200);
        flight.selected=flight.mode=MODE_ALT;run_manual();
        CHECK(flight.mode==MODE_ALT && flight.phase!=PhaseLimited);
        remote(0,2,0);advance(8,0);expect_stopped();
        baroMissing=0;
        /* With no range, returning the stick to zero revokes inertial climb. */
        rangeMissing=1;advance(400,1);flight.selected=flight.mode=MODE_ALT;run_manual();
        stubPress+=40;advance(320,1);
        CHECK(flight.phase==PhaseLimited&&flight.mode==MODE_ALT&&Throttle<=30);
        stubPress=101325;advance(220,1);
        CHECK(flight.phase==PhaseLimited&&FC_State.vertical_valid);
        remote(0,2,0);advance(8,0);expect_stopped();CHECK(flight.mode==MODE_ALT);
        rangeMissing=0;stubHeight=0;
        for(unsigned fault=0;fault<6;fault++){
            stubPress=101325;baroMissing=rangeMissing=0;
            advance(420,1);flight.selected=flight.mode=MODE_ALT;run_manual();stubPress+=28;
            for(unsigned j=0;j<5;j++){remote(65,0,0);advance(72,0);}
            CHECK(flight.phase==PhaseInertial && !FC_State.vertical_valid && Throttle>30 && Throttle<=LaunchMax);
            if(fault==0)remote(0,0,0);
            if(fault==1)rangeMissing=1;
            if(fault==2)baroMissing=1;
            if(fault==3)remote(0,2,0);
            if(fault==4)for(unsigned j=0;j<26;j++){remote(65,0,0);advance(72,0);}
            advance(230,0);
            if(fault==5){
                /* A missing heartbeat must not masquerade as loss of altitude. */
                unsigned age=FlightMillis-LastRcMs, timeout=(unsigned)FC_Parameter(16);
                CHECK(age>200 && age<timeout && flight.phase==PhaseInertial && Throttle>30);
                advance(timeout-age,0);
                CHECK(flight.phase==PhaseInertial);
                advance(2,0);
                CHECK(flight.phase==PhaseLimited && flight.cause==CauseRadio);
            }
            if(fault==3){expect_stopped();CHECK(flight.stop==StopRemote);}
            else {
                CHECK(flight.phase==PhaseLimited && Throttle<=30 && flight.phase!=PhaseInertial);
                remote(95,4,0);advance(8,0);CHECK(flight.phase==PhaseLimited && Throttle<=30);
                advance(2100,1);expect_stopped();
                CHECK(flight.stop==(fault==5?StopRc:StopVertical));
            }
        }
        stubPress=101325;baroMissing=rangeMissing=0;stubHeight=.013f;
        for(unsigned cancel=1;cancel<=3;++cancel){
            FC_ResetEstimator();AttitudeSeeded=0;stubPress=101325;advance(600,1);
            flight.selected=flight.mode=MODE_POS;
            ready();CHECK(Flight_ProtocolCommand(FL_StartMission,530)==0);
            stubPress+=32;
            for(unsigned tick=0;tick<60;++tick) {
                int before=Throttle;
                advance(8,1);
                CHECK(Throttle<=before+4 && Throttle<=100);
            }
            CHECK(FC_State.mission_active && flight.phase==PhaseInertial && Throttle==100);
            CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample)&&bytes[16]==Throttle);
            CHECK(motor[0]+motor[1]+motor[2]+motor[3]>4*90);
            CHECK(FC_State.height>-.1f&&FC_State.command_forward==0&&FC_State.command_right==0);
            if(cancel==1)remote(0,4,0);
            if(cancel==2)remote(50,0,0);
            if(cancel==3)CHECK(Flight_ProtocolCommand(FL_CancelMission,531)==0);
            advance(8,0);
            CHECK(!FC_State.mission_active && flight.phase==PhaseLimited && Throttle<=30);
            CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample) && ((bytes[7]>>5)&3)==cancel);
            stop_flight();
        }
        /* COM7 103733Z. The pad is in the laser blind zone but barometric
           drift left the pre-launch estimate above 15 cm. */
        FC_ResetEstimator();AttitudeSeeded=0;stubPress=101325;stubHeight=.017f;
        advance(700,1);stubPress-=3;advance(3200,1);
        ready();CHECK(FC_State.height>.15f);
        CHECK(Flight_ProtocolCommand(FL_StartMission,535)==0);
        advance(40,1);
        CHECK(FC_State.mission_active&&flight.launch_allowed&&fabsf(FC_State.height)<.04f);
        CHECK(FC_State.range_age_ms>120&&FC_State.origin_height==0);
        advance(240,1);CHECK(Throttle==100&&flight.phase==PhaseTakeoff);
        stubHeight=.086f;
        for(unsigned tick=0;tick<13;++tick) {
            int before=Throttle;
            advance(8,1);
            CHECK(Throttle<=before+4 && Throttle<=100);
        }
        CHECK(!flight.launch_allowed&&FC_State.vertical_valid&&FC_State.mission_active);
        // Verify the fast loop also respects the end of the one-shot boost.
        flight.spool_up=0;
        Throttle=100;
        rate_control();
        CHECK(Throttle==FlightMax);
        remote(0,2,0);advance(4,0);expect_stopped();
        /* COM7 100705Z. The 3.232 V loaded sample used to force LAND
           before reaching cruise. Exercise both sides of the laser fix. */
        FC_ResetEstimator();AttitudeSeeded=0;stubPress=101325;stubHeight=.017f;advance(600,1);
        float saved_climb=FC_Parameter(4);
        CHECK(FC_SetParameter(4,.23f)&&FC_ApplyParameters());
        advance(600,1);ready();CHECK(Flight_ProtocolCommand(FL_StartMission,532)==0);
        CHECK(fabsf(FC_State.command_climb-.23f)<.0001f);
        CHECK(FC_Parameter(15)==2.8f);
        stubPress+=32;stubVoltage=3.232f;
        advance(250,1);CHECK(fabsf(BatteryVoltage-(3.9f+3.232f)*.5f)<.0001f);
        advance(250,1);CHECK(fabsf(BatteryVoltage-3.232f)<.0001f);
        CHECK(BatteryVoltage<FC_Parameter(14)&&BatteryVoltage>FC_Parameter(15));
        CHECK(flight.phase==PhaseInertial&&flight.launch_allowed&&Throttle>30);
        CHECK(FC_State.mission_state==FC_TAKEOFF&&FC_State.command_climb>0);
        stubHeight=.090f;advance(120,1);
        CHECK(!flight.launch_allowed&&FC_State.vertical_valid);
        stubPress=101325;
        for(int i=1;i<=10;i++){stubHeight=.09f+.01f*i;advance(80,1);}
        CHECK(FC_State.mission_state==FC_TAKEOFF&&FC_State.mission_reason==0);
        CHECK(FC_State.command_climb>0&&loops.axis[SpeedClimb].Target>0&&!UnderVoltageFlag);
        /* A short dip followed by recovery to the threshold clears the count.
           Start timing at the published crossing, before the next ISR. */
        stubVoltage=2.65f;advance(600,1);
        CHECK(BatteryVoltage<2.8f&&!UnderVoltageFlag);
        stubVoltage=2.8f;advance(600,1);
        CHECK(BatteryVoltage==2.8f&&!UnderVoltageFlag);
        stubVoltage=2.65f;
        for(unsigned i=0;i<60&&BatteryVoltage>=2.8f;++i)advance(1,1);
        CHECK(BatteryVoltage<2.8f);
        advance(1000,1);
        CHECK(!UnderVoltageFlag&&FC_State.mission_state==FC_TAKEOFF);
        advance(1,1);CHECK(UnderVoltageFlag);
        advance(8,1);
        CHECK(UnderVoltageFlag&&flight.phase==PhaseSafeLand&&flight.cause==CauseBattery);
        CHECK(!FC_State.mission_active&&loops.axis[SpeedClimb].Target<0);
        stop_flight();remote(0,1,0);advance(16,1);expect_stopped();
        stubVoltage=3.9f;CHECK(FC_SetParameter(4,saved_climb)&&FC_ApplyParameters());
        stubPress=101325;baroMissing=rangeMissing=0;stubHeight=.477f;advance(1000,1);
    }
    /* Settings are acknowledged only while stopped. Flight commands must
       not switch vertical reference or start a route on a running board. */
    remote(0,G9_RC_BARO,0);advance(1,0);CHECK(AutoBaro);
    CHECK(Flight_ProtocolTelemetry(32,bytes,&length,&sample) && (bytes[7]&12)==12);
    CHECK(Flight_ProtocolCommand(9,501)==0 && !AutoBaro);
    flight.selected=flight.mode=MODE_ALT;run_manual();remote(0,0,0);advance(24,1);
    CHECK(fabsf(Height)<3 && Flight_ProtocolCommand(2,502)==7);
    CHECK(Flight_ProtocolCommand(10,503)==7);
    stubHeight=1.25f;advance(120,1);CHECK(fabsf(Height)<3);
    stubHeight=.25f;advance(240,1);CHECK(fabsf(Height)<3);
    CHECK(!FC_State.mission_active && flight_run(&flight)==STATE_RUNNING);
    stop_flight();
    /* Reproduce first flow acquisition below 15 cm with a large measured velocity. */
    FC_State.horizontal_valid=FC_State.mission_active=1;
    FC_State.mission_state=1;FC_State.range_age_ms=8;Sensors.range_m=.09f;
    FC_State.height=.09f;CHECK(!horizontal_control());
    FC_State.height=.17f;CHECK(!horizontal_control());
    Sensors.range_m=.17f;CHECK(horizontal_control());
    FC_State.height=Sensors.range_m=.12f;good_flow_ticks=0;CHECK(!horizontal_control());
    good_flow_ticks=FlowLockTicks;CHECK(horizontal_control());
    FC_State.mission_state=FC_LAND;
    FC_State.height=.074f;CHECK(!horizontal_control());
    FC_State.height=.17f;Sensors.range_m=.074f;CHECK(!horizontal_control());
    Sensors.range_m=.17f;FC_State.range_age_ms=101;CHECK(!horizontal_control());
    FC_State.range_age_ms=8;CHECK(horizontal_control());
    FC_State.mission_state=6;CHECK(!horizontal_control());
    FC_State.mission_active=0;FC_Refresh(FlightMillis);
    /* Mode changes cannot discard hover effort or turn a held climb into throttle. */
    flight.selected=flight.mode=MODE_ALT;
    run_manual();
    // A selected ALT may brake softly. A stick, degraded POS, or loss of
    // flow must stop the assist without making stale trim a pilot command.
    flight.phase=PhaseFlight;
    good_flow_ticks=FlowLockTicks;
    FC_State.horizontal_valid=FC_State.vertical_valid=1;
    Sensors.range_m=.4f;FC_State.range_age_ms=0;FC_State.flow_age_ms=0;
    CHECK(braking()&&ManualTilt==15);
    flight.selected=MODE_POS;CHECK(!braking());
    mode_key(FlightMillis,3);
    CHECK(flight.mode==MODE_ALT&&flight.selected==MODE_ALT);
    good_flow_ticks=FlowLockTicks;
    PID_Horizontal(&loops,0,60,1,ManualTilt);
    good_flow_ticks=0;FC_State.flow_age_ms=16;CHECK(braking());
    FC_State.flow_age_ms=55;CHECK(!braking());
    good_flow_ticks=FlowLockTicks;
    RH=30;CHECK(!braking());targets(FlightMillis);
    alt_angles();
    float firstRoll=loops.axis[AngleRoll].Target;
    CHECK(firstRoll>0&&firstRoll<1&&!loops.axis[SpeedRight].Primed);
    targets(FlightMillis);targets(FlightMillis);
    CHECK(loops.axis[AngleRoll].Target==firstRoll);
    RH=100;RV=-100;
    for(unsigned i=0;i<200;i++)alt_angles();
    CHECK(PilotPitch>14.99f&&PilotRoll>14.99f);
    RH=-100;RV=100;alt_angles();
    CHECK(PilotPitch>7.99f&&PilotRoll>7.99f);
    RH=RV=0;
    for(unsigned i=0;i<200;i++)alt_angles();
    CHECK(PilotRoll==0&&PilotPitch==0);
    for(unsigned i=0;i<400;i++)alt_angles();
    PID_Horizontal(&loops,0,60,1,ManualTilt);alt_angles();
    CHECK(loops.axis[AngleRoll].Target<0);
    FC_State.horizontal_valid=0;alt_angles();
    CHECK(fabsf(loops.axis[AngleRoll].Target)<.001f);
    // At zero speed the same world offset must command different body
    // axes as the pilot rotates, without capturing a new target.
    flight.selected=flight.mode=MODE_POS;
    FC_State.horizontal_valid=1;
    FC_State.x=FC_State.y=FC_State.yaw=0;
    FC_State.height=.4f;
    hold_position();
    CHECK(position_hold.active&&loops.axis[SpeedForward].Target==0);
    FC_State.x=.5f;
    hold_position();
    CHECK(loops.axis[SpeedForward].Target<0&&loops.axis[SpeedRight].Target==0);
    PID_Horizontal(&loops,0,0,0,ManualTilt);
    CHECK(loops.axis[AnglePitch].Target>0);
    FC_State.yaw=90*DEG_TO_RAD;
    LH=20;LV=25;targets(FlightMillis);hold_position();
    CHECK(position_hold.x==0&&fabsf(loops.axis[SpeedForward].Target)<.001f);
    CHECK(loops.axis[SpeedRight].Target>0);
    FC_State.yaw=180*DEG_TO_RAD;
    hold_position();
    CHECK(loops.axis[SpeedForward].Target>0);
    CHECK(Flight_ProtocolTelemetry(32,bytes,&length,&sample)&&(bytes[6]&128));
    CHECK(Flight_ProtocolTelemetry(36,bytes,&length,&sample)&&!bytes[0]&&!bytes[1]);
    LH=0;RH=-30;targets(FlightMillis);
    CHECK(!position_hold.active&&loops.axis[SpeedRight].Target==-120);
    RH=0;targets(FlightMillis);hold_position();
    CHECK(position_hold.x==.5f&&loops.axis[SpeedForward].Target==0);
    // 092320Z: coast through a lost exposure with a trustworthy forward
    // velocity. Centring brakes, rotating transforms the same world speed,
    // and an opposite stick takes over without waiting for reacquisition.
    flight.launch_allowed=0;flight.phase=PhaseFlight;
    FC_State.vx=FC_State.forward=1.534f;FC_State.vy=FC_State.right=0;
    FC_State.yaw=0;FC_State.velocity_variance=.0025f;FC_State.flow_age_ms=0;
    loops.axis[SpeedForward].Kp=loops.axis[SpeedRight].Kp=.02f;
    update_pos_brake();
    FC_State.horizontal_valid=0;FC_State.flow_age_ms=8;
    targets(FlightMillis);update_pos_brake();
    CHECK(coast.pitch>14.9f&&coast.roll==0&&!position_hold.active);
    loops.axis[AnglePitch].Target=0;alt_angles();
    CHECK(loops.axis[AnglePitch].Target>0);
    FC_State.yaw=90*DEG_TO_RAD;FC_State.right=-1.534f;FC_State.forward=0;
    update_pos_brake();CHECK(coast.roll>0&&coast.pitch==0);
    RH=-100;alt_angles();CHECK(loops.axis[AngleRoll].Target<0);
    update_pos_brake();CHECK(!coast.roll&&!coast.pitch);
    RH=0;FC_State.vx=-.4f;FC_State.right=.4f;
    update_pos_brake();CHECK(!coast.remaining&&!coast.roll);
    FC_State.vx=1;FC_State.right=-1;update_pos_brake();CHECK(!coast.roll);
    FC_State.horizontal_valid=1;update_pos_brake();
    FC_State.horizontal_valid=0;FC_State.flow_age_ms=5608;update_pos_brake();
    CHECK(!coast.remaining&&!coast.roll&&!coast.pitch);
    FC_State.vx=FC_State.right=0;
    // 090612Z: the last trusted range is still fresh, but optical fusion
    // stopped. A low reported variance must not authorize blind PI or hold.
    flight.launch_allowed=0;
    FC_State.horizontal_valid=0;FC_State.velocity_variance=.04f;
    FC_State.right=-.305f;FC_State.yaw=0;FC_State.y=-1.63f;
    loops.axis[SpeedRight].Primed=1;loops.axis[SpeedRight].Integral=1;
    loops.axis[AngleRoll].Target=15;
    loops.axis[AnglePitch].Target=-15;
    targets(FlightMillis);
    CHECK(!position_hold.active&&!braking()&&flight.mode==MODE_POS);
    CHECK(!loops.axis[SpeedRight].Integral&&!loops.axis[SpeedRight].Primed);
    CHECK(!loops.axis[SpeedRight].Target&&!loops.axis[SpeedForward].Target);
    CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample)&&!(bytes[7]&16));
    alt_angles();
    CHECK(fabsf(loops.axis[AngleRoll].Target-14.76f)<.001f);
    CHECK(fabsf(loops.axis[AnglePitch].Target+14.76f)<.001f);
    for(unsigned i=0;i<1250;++i){
        FC_State.y-=.305f*.004f;
        targets(FlightMillis);update_pos_brake();alt_angles();
        CHECK(!braking()&&!position_hold.active);
        if(i>=62)CHECK(loops.axis[AngleRoll].Target==0&&loops.axis[AnglePitch].Target==0);
    }
    FC_State.velocity_variance=.26f;FC_State.range_age_ms=101;targets(FlightMillis);
    CHECK(!braking()&&!position_hold.active&&!loops.axis[SpeedForward].Primed);
    CHECK(Flight_ProtocolTelemetry(32,bytes,&length,&sample)&&!(bytes[6]&128));
    FC_State.range_age_ms=0;FC_State.horizontal_valid=1;FC_State.x=-.3f;FC_State.y=1.165f;
    FC_State.velocity_variance=.04f;targets(FlightMillis);hold_position();
    CHECK(braking()&&position_hold.x==-.3f&&position_hold.y==1.165f&&loops.axis[SpeedRight].Target==0);
    flight.started_ms=FlightMillis-100;
    FC_State.range_age_ms=101;FC_State.horizontal_valid=0;RH=100;targets(FlightMillis);
    CHECK(flight.mode==MODE_POS&&flight.cause==CauseHorizontal&&flight.selected==MODE_POS);
    for(unsigned i=0;i<400;++i)alt_angles();
    CHECK(loops.axis[AngleRoll].Target>14.99f&&loops.axis[AngleRoll].Target<=15);
    // Reacquisition must slew from the last direct angle in both axes.
    RV=100;for(unsigned i=0;i<70;++i)alt_angles();
    CHECK(loops.axis[AnglePitch].Target < -14.99f);
    RH=RV=0;
    FC_State.horizontal_valid=1;FC_State.range_age_ms=0;targets(FlightMillis);hold_position();
    loops.pos_mode=1;
    PID_Horizontal(&loops,0,0,0,ManualTilt);
    CHECK(fabsf(loops.axis[AngleRoll].Target-14.52f)<.001f);
    CHECK(fabsf(loops.axis[AnglePitch].Target+14.52f)<.001f);
    loops.axis[SpeedForward].Kp=.02f;loops.axis[SpeedForward].Target=400;
    for(unsigned i=0;i<40;++i)PID_Horizontal(&loops,0,0,0,ManualTilt);
    CHECK(fabsf(loops.axis[AnglePitch].Target+15)<.001f);
    loops.pos_mode=0;
    mode_key(FlightMillis,3);
    CHECK(flight.selected==MODE_ALT&&flight.mode==MODE_ALT&&flight.cause==CauseNone);
    RH=0;
    FC_Refresh(FlightMillis);
    loops.axis[SpeedClimb].Integral=38;
    remote(45,3,0);advance(1,0);CHECK(flight.mode==MODE_ALT);
    remote(45,4,0);advance(1,0);
    CHECK(flight.mode==MODE_POS && loops.axis[SpeedClimb].Integral>35);
    remote(45,3,0);advance(1,0);
    CHECK(flight.mode==MODE_ALT && loops.axis[SpeedClimb].Integral>35);
    stop_flight();CHECK(Flight_Stopped());
    /* A stale READY cannot authorize a new flight on link recovery. */
    ready();advance((unsigned)FC_Parameter(16)+2,0);
    expect_stopped();CHECK(flight.stop==StopRc);
    remote(70,0,0);advance(8,0);expect_stopped();
    remote(0,0,0);advance(1300,1);
    ready();CHECK(Flight_ProtocolCommand(FL_StartMission,520)==0);
    advance(64,1);
    CHECK(flight.mode==MODE_POS && flight.selected==MODE_ALT);
    CHECK(Flight_ProtocolCommand(FL_CancelMission,521)==0);
    advance(4,0);
    CHECK(!FC_State.mission_active && flight.mode==MODE_ALT && HoldHeight);
    remote(0,3,0);advance(4,0);CHECK(flight.mode==MODE_ALT);
    flight.mode=MODE_POS;
    position_hold.active=1;
    loops.axis[SpeedRight].Integral=1.5f;
    loops.axis[SpeedForward].Out=loops.axis[SpeedRight].Out=10;
    float climb_integral=loops.axis[SpeedClimb].Integral;
    CHECK(Flight_ProtocolCommand(FL_Land,522)==0);
    CHECK(!position_hold.active&&loops.axis[SpeedForward].Out==0);
    CHECK(loops.axis[SpeedRight].Integral==0&&loops.axis[SpeedRight].Out==0);
    CHECK(loops.axis[SpeedClimb].Integral==climb_integral);
    mode_key(FlightMillis,4);
    CHECK(!FC_State.mission_active&&flight.mode==MODE_ALT);
    CHECK(Flight_ProtocolCommand(FL_Land,523)==0);
    advance(40,1);CHECK(flight.phase==PhaseDescent);
    remote(28,0,0);advance(4,0);
    CHECK(!FC_State.mission_active && flight.mode==MODE_ALT && loops.axis[SpeedClimb].Target>0);
    advance(4,0);
    remote(78,0,0);
    CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample) && bytes[13]==28);
    advance(4,0);
    CHECK(Flight_ProtocolTelemetry(60,bytes,&length,&sample) && bytes[13]==78);
    advance((unsigned)FC_Parameter(16)+12,0);
    CHECK(flight.phase==PhaseSafeLand && flight.cause==CauseRadio);
    remote(85,4,0);advance(4,0);
    CHECK(flight.phase==PhaseSafeLand && loops.axis[SpeedClimb].Target<0);
    CHECK(Flight_ProtocolCommand(FL_CancelMission,523)==7);
    remote(0,2,0);advance(4,0);expect_stopped();
    flight.selected=flight.mode=MODE_STAB;
    run_manual();remote(0,4,0);advance(4,0);
    CHECK(flight.mode==MODE_STAB && Flight_ProtocolCommand(FL_Land,524)==7);
    stop_flight();
    /* K4 cancellation must not reselect POS after a ground-station start in ALT. */
    flight.selected=flight.mode=MODE_ALT;
    /* Reacquire a continuous optical track after clearing the pressure datum. */
    advance(1360,1);
    ready();CHECK(Flight_ProtocolCommand(FL_StartMission,525)==0);
    advance(24,1);remote(0,4,0);advance(4,0);
    CHECK(!FC_State.mission_active && flight.selected==MODE_ALT && flight.mode==MODE_ALT);
    remote(0,2,0);advance(10,0);expect_stopped();
    memset(NRF24L01_RxPacket,0,32);
    NRF24L01_RxPacket[0]=0x11;NRF24L01_RxPipe=0;radioPending=1;
    flight_foreground();
    CHECK(NRF24L01_TxPacket[0]==0x12 && NRF24L01_TxPacket[26]==STATE_STOP);
    CHECK(NRF24L01_TxPacket[28]==0xa1 && NRF24L01_TxPacket[29]==PhaseStopped);
    CHECK(NRF24L01_TxPacket[31]==((StopRemote<<4)|MODE_ALT));
    advance(4,0);
    /* Exercise deadline boundaries separately from the timed gyro ramp. */
    flight.selected=flight.mode=MODE_ALT;
    stubCycles=12000;run_manual();CHECK(flight.stop==StopNone);
    stubCycles=72000;advance(2,1);CHECK(flight_run(&flight)==STATE_RUNNING);
    stubCycles=71999;advance(1,1);stubCycles=72000;advance(2,1);CHECK(flight_run(&flight)==STATE_RUNNING);
    advance(1,1);expect_stopped();stubCycles=12000;
    CHECK(Flight_ProtocolCommand(0,1)==0 && flight.stop==StopDeadline);
    uint8_t diag[18],size;uint32_t stamp;
    CHECK(Flight_ProtocolTelemetry(48,diag,&size,&stamp) && size==18 && (diag[17]>>4)==StopDeadline);
    printf("PASS actual main foreground/ISR: %u checks, IMU calls %lu\n",checks,(unsigned long)imuCalls);return 0;
#endif
}
