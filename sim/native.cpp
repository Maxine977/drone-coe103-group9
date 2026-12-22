/* Native protocol/estimator/mission integration rig. NOT a rigid-body model.
 * Command hooks deliberately simulated, not copies claimed to test board main.
 * Fault bits: 1 optical flow loss; 2 range loss; 4 barometer loss;
 * 8 simulated RC loss; 16 critical battery; 32 flash verification failure.
 */
#include "FlightCore.h"
#include "FlightLink.h"
#include "Telemetry.h"
#include "Core/Math.hpp"
#include "Core/Protocol.hpp"
#include <string.h>
#include <limits>
#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C" __attribute__((visibility("default")))
#endif
using namespace g9;
using namespace g9::wire;
static unsigned head,tail;
static uint32_t nowMs,faults,rcMs,saveDue;
static uint16_t saveSeq;
static uint8_t runState;
static bool saving,zeroing;
static Vec3 position,velocity,acceleration;
static float flowX,flowY;
static Telemetry_t t;

static bool autoBaro;
static void stop() {FC_PressureMode(0,0);runState=0;FC_StopMission();}
static uint8_t Flight_ProtocolCommand(uint8_t command,uint16_t sequence) {
    switch(command) {
    case Stop:
        stop();
        if(zeroing) {zeroing=saving=false;FL_Complete(saveSeq,Denied,nowMs);}
        return Ok;
    case ZeroImu:
        if(runState||saving||FC_Parameter(19)||FC_Parameter(20))return Denied;
        saving=zeroing=true;saveSeq=sequence;saveDue=nowMs+2048;return Queued;
    case Arm:
        if(runState||saving||(faults&24U)||nowMs-rcMs>500U||!FC_State.vertical_valid)return Denied;
        runState=1;return Ok;
    case LaserPrimary: case BaroPrimary:
        if(runState)return Denied;
        autoBaro=command==BaroPrimary;return Ok;
    case StartMission:
        if(runState!=1||(faults&24U)||nowMs-rcMs>500U||(autoBaro&&FC_State.baro_age_ms>200))return Denied;
        FC_PressureMode(autoBaro,t.baro_height);
        if(!FC_StartMission(nowMs,0)){FC_PressureMode(0,0);return Denied;}
        runState=2;return Ok;
    case CancelMission:FC_StopMission();return Ok;
    case Land: return runState==2&&FC_Land(nowMs,FC_State.horizontal_valid)?Ok:Denied;
    case ApplyParameters:
        if(runState||saving||!FC_ApplyParameters())return Denied;
        FC_ResetEstimator();FC_SeedAttitude(0,0,1,0);return Ok;
    case DiscardParameters:FC_DiscardParameters();return Ok;
    case SaveParameters:
        if(runState||saving)return Busy;
        saving=true;saveSeq=sequence;saveDue=nowMs+40;return Queued;
    default:return Invalid;
    }
}
static uint8_t Flight_ProtocolTelemetry(uint8_t group,uint8_t *payload,uint8_t *length,uint32_t *sample) {
    t.rc_received=t.rc_rx_gap_max=t.rc_apply_gap_max=t.interval_max_cycles=0xffffffffUL;
    for(unsigned i=0;i<8;++i)t.phase_cycles[i]=0xffffffffUL;
    t.stack_free_bytes=t.stack_size_bytes=0xffffU;t.resource_flags=0;
    t.core=FC_State;t.now=nowMs;t.run_state=runState;t.fly_mode=t.selected=2;
    // This protocol rig has no physical RC or inner loop. Flag simulated data.
    t.phase=runState<2 ? runState : FC_State.mission_state==FC_TAKEOFF ? 2 :
            FC_State.mission_state==FC_LAND ? 5 : 4;
    t.control=uint8_t(128U | (FC_State.vertical_valid?1U:0U) |
                      (FC_State.horizontal_valid?2U:0U) | (FC_State.mission_active?4U:0U));t.battery=(faults&16U)?2.7f:3.9f;
    FC_NavigationDiagnostics(nowMs,&t.navigation);
    t.rc_age=nowMs-rcMs;t.revision=FC_ConfigurationRevision();
    t.flags=uint16_t(1024U|(autoBaro?2048U:0U)|(FC_State.horizontal_valid?1U:0U)|(FC_State.vertical_valid?2U:0U)|
        (FC_State.mission_active?256U:0U)|512U);
    for(unsigned i=0;i<3;++i) {
        t.velocities[i*3]=(i==0?FC_State.command_forward:(i==1?FC_State.command_right:FC_State.command_climb));
        t.velocities[i*3+1]=(i==0?FC_State.forward:(i==1?FC_State.right:FC_State.climb));
    }
    t.sensor_ms[0]=t.imu_ms;t.sensor_ms[2]=t.flow_ms;t.sensor_ms[3]=t.baro_ms;
    return Telemetry_Pack(group,&t,payload,length,sample);
}
static int16_t count(float& residual,float increment) {
    residual+=increment;int16_t n=int16_t(residual);residual-=float(n);return n;
}
static void tick() {
    ++nowMs;
    if(!(faults&8U))rcMs=nowMs;
    if(saving&&int32_t(nowMs-saveDue)>=0) {saving=zeroing=false;FL_Complete(saveSeq,(faults&32U)?IoError:Ok,nowMs);}
    if(nowMs%8U)return;
    const float dt=.008f;
    Vec3 command=runState==2?Vec3(FC_State.command_forward,FC_State.command_right,FC_State.command_climb):Vec3();
    if(runState==2 && nowMs-rcMs>500U) {FC_StopMission();command=Vec3(0,0,-.15f);}
    // Plant positions remain in the launch frame. Simulate a yaw servo
    // and rotate its body-frame velocity commands and sensor samples.
    float rate=runState==2 ? 6*wrap(FC_State.yaw_target-FC_State.yaw) : 0;
    command=to_world(command,FC_State.yaw);
    acceleration=(command-velocity)*(1/.15f);velocity=velocity+acceleration*dt;position=position+velocity*dt;
    if(position.z<=.04f){position.z=.04f;velocity.z=0;acceleration.z=0;}
    FC_Attitude(0,0,1,0,0,rate,dt);FC_GyroSample(nowMs,0,0,rate);
    Vec3 a=to_body(acceleration,FC_State.yaw);
    FC_PredictAt(-a.x/9.80665f,-a.y/9.80665f,1+a.z/9.80665f,nowMs);
    t.imu_ms=t.attitude_ms=t.rate_ms=t.velocity_ms=nowMs;t.sensor_seen|=1U;
    if(nowMs%40U==0&&!(faults&2U)) {FC_Range(position.z,nowMs);t.range=position.z;t.sensor_ms[1]=nowMs;t.sensor_seen|=2U;}
    if(nowMs%32U==0&&!(faults&4U)) {FC_Barometer(position.z-.04f,nowMs);t.baro_ms=nowMs;t.sensor_seen|=8U;t.baro_height=position.z-.04f;}
    if(!(faults&1U)) {
        Vec3 v=to_body(velocity,FC_State.yaw);
        t.dx=count(flowX,-v.x*dt/(position.z*.002131944f));t.dy=count(flowY,-v.y*dt/(position.z*.002131944f));
        t.motion=(t.dx||t.dy)?0x80:0;t.flow_ms=nowMs;t.sensor_seen|=4U;t.flow_interval_ms=8;
        float mx,my;
        float mz;
        if(FC_FlowGyro(nowMs,8,&mx,&my,&mz))FC_Flow(t.dx,t.dy,t.squal,t.observation,t.motion,t.shutter,dt,mx,my,mz,nowMs);
        else FC_FlowGap();
    } else FC_FlowGap();
    FC_Refresh(nowMs);
    if(runState==2&&FC_State.mission_active)FC_MissionTick(nowMs,dt,0,(faults&16U)?1:0,FC_State.horizontal_valid);
    if(FC_State.stop_motors){runState=0;FC_PressureMode(0,0);}
}
API void Sim_Reset() {
    autoBaro=false;head=tail=0;FC_Init();
    FL_Bind(Flight_ProtocolCommand, Flight_ProtocolTelemetry);
    FL_Init();FC_SeedAttitude(0,0,1,0);
    nowMs=faults=rcMs=saveDue=0;saveSeq=0;runState=0;saving=zeroing=false;position=Vec3(0,0,.04f);velocity=acceleration=Vec3();flowX=flowY=0;
    memset(&t,0,sizeof(t));t.imu[2]=2048;t.acceleration[2]=1;t.squal=100;t.observation=0x3f;t.shutter=100;
    t.sensor_ready=0x8f; /* synthetic IMU/range/flow/barometer; no magnetic model */
    t.imu_misses=t.flow_resyncs=0xffffffffUL;
    t.pressure=101325;t.temperature=25;t.mag_norm=50;
    // Inner PID and motor dynamics are not exercised by this plant.
    for(unsigned i=0;i<9;++i)t.rates[i]=t.angles[i]=t.velocities[i]=std::numeric_limits<float>::quiet_NaN();
    for(unsigned i=0;i<4;++i)t.pwm[i]=-1;
    t.throttle=std::numeric_limits<float>::quiet_NaN();
    for(unsigned i=0;i<2000;++i)tick();
}
static uint8_t frames[64][32];

API void Sim_Step(uint32_t ms) {
    for(uint32_t i=0;i<ms;++i){
        tick();
        uint8_t group=FL_ScopeGroup();
        if(group && !(nowMs&1)){
            if(group<56)FL_ScopeSample(nowMs,t.rates+3*(group-53));
            else{
                float values[3];
                for(unsigned j=0;j<3;++j)values[j]=float(t.imu[j+(group==56?0:3)]);
                FL_ScopeSample(nowMs,values);
            }
        }
        FL_StreamTick(nowMs);
        if(FL_StreamTake(0)){
            FL_StreamEncode(frames[head++%64]);
            if(head-tail>64)++tail;
        }
    }
}
API uint8_t Sim_Stream(uint8_t out[32]){
    if(tail==head)return 0;
    memcpy(out,frames[tail++%64],32);return 1;
}
API uint32_t Sim_Time() {return nowMs;}
API void Sim_SetFaults(uint32_t f) {faults=f;}
API void Sim_Truth(float out[6]) {out[0]=position.x;out[1]=position.y;out[2]=position.z;out[3]=velocity.x;out[4]=velocity.y;out[5]=velocity.z;}
API uint8_t Sim_Request(const uint8_t request[32],uint8_t response[32]) {
    uint8_t result=FL_Process(request,response,nowMs,runState==0?1:0);
    ++t.rx_packets;if(result)++t.tx_packets;return result;
}
