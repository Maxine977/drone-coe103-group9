#include "FlightCore.h"
#include "Core/Flow.hpp"
#include "PID.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
static unsigned checks;
#define CHECK(x) do {++checks;if(!(x)){fprintf(stderr,"FAIL runtime line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void flow_quality() {
    g9::FlowVelocity f;g9::FlowSample s;
    s.dx=-4;s.dy=0;s.quality=100;s.observation=0x3f;s.motion=0x80;s.shutter=100;
    s.dt=.008f;s.height=.477f;s.tilt_cos=1;s.range_age=.02f;s.gyro=g9::Vec3();
    CHECK(f.update(s));CHECK(f.raw.x>.5f&&f.raw.x<.52f);
    s.motion=0;CHECK(f.update(s));CHECK(f.raw.norm()==0); // valid stationary texture
    f.gap();CHECK(!f.primed&&f.accepted==2);s.dx=4;s.motion=0x80;
    CHECK(f.update(s));CHECK(f.filtered.x==f.raw.x&&f.raw.x<0);s.dx=-4;
    s.motion=0x80;s.observation=0x7f;s.quality=69;s.shutter=0xff80;CHECK(!f.update(s));
    s.quality=70;CHECK(f.update(s));s.observation=0xbf;s.quality=84;s.shutter=0x025998;CHECK(!f.update(s));
    s.quality=85;CHECK(f.update(s));s.observation=0xff;CHECK(!f.update(s));
    s.observation=0x3f;s.range_age=.101f;CHECK(!f.update(s));s.range_age=0;s.tilt_cos=.8f;CHECK(!f.update(s));
    s.tilt_cos=1;s.motion=1;CHECK(!f.update(s));
}
static void flow_frame_invariance() {
    FC_Init();CHECK(FC_SetParameter(7,.001f));CHECK(FC_SetParameter(8,0));CHECK(FC_ApplyParameters());
    FC_SeedAttitude(0,0,1,0);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Range(.1f,0));
    for(unsigned t=8;t<=80;t+=8){CHECK(FC_Flow(-20,0,100,63,128,100,.008f,0,0,t));FC_Refresh(t);}
    float before=FC_State.vx;CHECK(before>.24f&&fabsf(FC_State.vy)<1.e-6f);
    // Identical world velocity, expressed after a 90-degree body heading change.
    // A coordinate change alone must not create lateral velocity or braking.
    FC_SeedAttitude(0,0,1,g9::pi*.5f);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
    CHECK(FC_Flow(0,20,100,63,128,100,.008f,0,0,88));FC_Refresh(88);
    CHECK(FC_State.vx>=before-1.e-6f&&fabsf(FC_State.vy)<1.e-6f);
}
static void flow_rotating_basis() {
    g9::FlowVelocity filter;filter.config.rad_count=.0001f;filter.config.rot_gain=0;
    g9::FlowSample s;s.quality=100;s.observation=63;s.motion=128;s.shutter=100;
    s.dt=.008f;s.height=.4f;s.tilt_cos=1;s.range_age=0;s.gyro=g9::Vec3();
    g9::Vec3 expected;float alpha=s.dt/(s.dt+1/(2*g9::pi*filter.config.cut_hz));
    for(unsigned i=0;i<1000;++i){
        float yaw=g9::wrap(float(i)*.03f);g9::Vec3 body=g9::to_body(g9::Vec3(.4f,.2f,0),yaw);
        s.dx=(int16_t)roundf(-body.x*s.dt/(s.height*filter.config.rad_count));
        s.dy=(int16_t)roundf(-body.y*s.dt/(s.height*filter.config.rad_count));
        CHECK(filter.update(s,yaw));
        g9::Vec3 measured=g9::to_world(filter.raw,yaw);
        expected=i?expected+(measured-expected)*alpha:measured;
        CHECK((g9::to_world(filter.filtered,yaw)-expected).norm()<3.e-6f);
    }
    filter.gap();CHECK(filter.update(s,-2));CHECK((filter.raw-filter.filtered).norm()==0);
    CHECK(!filter.update(s,NAN));CHECK(!filter.primed);
    CHECK(filter.update(s,1.e30f));CHECK(filter.filtered.valid());
}
int main() {
    flow_quality();flow_frame_invariance();flow_rotating_basis();
    FC_Init();FC_SeedAttitude(0,0,1,0);
    CHECK(!FC_StartMission(0,0));
    for(unsigned ms=8;ms<=2000;ms+=8) {
        CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
        CHECK(FC_Predict(0,0,1,.008f));
        if(ms%40==0)CHECK(FC_Range(.477f,ms));
        if(ms>40)CHECK(FC_Flow(0,0,100,0x3f,0,100,.008f,0,0,ms));
        if(ms%32==0)CHECK(FC_Barometer(0,ms));
        FC_Refresh(ms);
    }
    CHECK(FC_State.horizontal_valid&&FC_State.vertical_valid);
    CHECK(fabsf(FC_State.height-.477f)<.01f);
    CHECK(!FC_StartMission(2000,1));CHECK(FC_StartMission(2000,0));
    FC_MissionTick(2008,.008f,0,0);CHECK(FC_State.mission_active);
    FC_StopMission();CHECK(!FC_State.mission_active);CHECK(FC_State.command_climb==0);
    FC_Refresh(2500);CHECK(!FC_State.horizontal_valid&&!FC_State.vertical_valid);
    CHECK(!FC_StartMission(2500,0));
    PID_t p={0};p.Kp=2;p.Ki=1;p.Kd=.1f;p.OutMin=-1;p.OutMax=1;PID_Init(&p);
    for(unsigned i=0;i<10000;++i){p.Target=100;p.Actual=0;PID_Update(&p,.002f);}
    CHECK(fabsf(p.ErrorInt)<.001f);CHECK(p.Out==1);p.Target=0;PID_Update(&p,.002f);CHECK(fabsf(p.Out)<.001f);
    p.Target=.2f;PID_Update(&p,.002f);G9_PID_Track(&p,0,.002f);CHECK(p.ErrorInt<0);
    PID_Init(&p);CHECK(p.ErrorInt==0&&p.Primed==0);
    printf("PASS runtime C ABI / flow quality / PID adapter: %u checks\n",checks);return 0;
}
