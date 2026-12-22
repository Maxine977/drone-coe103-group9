#include "FlightCore.h"
#include "Core/Flow.hpp"
#include "Core/FlowGeometry.hpp"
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
    s.observation=0x3f;s.range_age=.101f;CHECK(!f.update(s));s.range_age=0;s.tilt_cos=.76f;CHECK(!f.update(s));
    s.tilt_cos=1;s.motion=1;CHECK(!f.update(s));
}
static void flow_trust() {
    g9::FlowVelocity f;
    g9::FlowSample s;
    s.dx=s.dy=0;s.quality=100;s.observation=63;s.motion=0;s.shutter=100;
    s.height=1;s.range_age=.04f;s.tilt_cos=cosf(40*g9::pi/180);s.dt=.008f;
    CHECK(f.update(s));
    float base=f.variance;
    for(int i=1;i<16;++i) CHECK(f.update(s));
    CHECK(f.variance<base*.26f);
    s.tilt_cos=cosf(40.1f*g9::pi/180);CHECK(!f.update(s));
    s.tilt_cos=1;CHECK(f.update(s)&&f.variance==base);
    for(int i=0;i<20;++i) CHECK(f.update(s));
    s.range_age=.09f;CHECK(f.update(s)&&f.variance==base);
    s.range_age=.01f;s.height=.1f;CHECK(f.update(s));
    base=f.variance;
    for(int i=0;i<20;++i) CHECK(f.update(s)&&f.variance==base);
}

static void stop_without_fix() {
    FC_Init();FC_SeedAttitude(0,0,1,0);
    CHECK(FC_Range(.5f,0));
    CHECK(FC_Flow(-1,0,100,63,128,100,.008f,0,0,0,8));
    for(unsigned t=16;t<=240;t+=8) CHECK(FC_BoardPredict(0,0,1,t,1));
    FC_Refresh(240);
    float pos=FC_State.x,var=FC_State.position_variance;
    CHECK(!FC_State.horizontal_valid&&FC_State.vx==0);
    for(unsigned t=248;t<=2240;t+=8) CHECK(FC_BoardPredict(.01f,0,1,t,1));
    FC_Refresh(2240);
    CHECK(FC_State.x==pos&&FC_State.position_variance>var+.01f);
    CHECK(FC_Range(.5f,2240));
    // A new range cannot retroactively validate an expired exposure.
    CHECK(!FC_Flow(0,0,100,63,0,100,.008f,0,0,0,2240));
    CHECK(FC_BoardPredict(0,0,1,2248,1));
    CHECK(FC_BoardPredict(0,0,1,2256,1));
    CHECK(FC_Flow(0,0,100,63,0,100,.008f,0,0,0,2256));
    FC_Refresh(2256);
    CHECK(FC_State.horizontal_valid&&FC_State.position_variance>var+.01f);
}

static void flow_frame_invariance() {
    FC_Init();CHECK(FC_SetParameter(7,.001f));CHECK(FC_SetParameter(8,0));CHECK(FC_ApplyParameters());
    FC_SeedAttitude(0,0,1,0);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Range(.1f,0));
    for(unsigned t=8;t<=80;t+=8){CHECK(FC_Flow(-20,0,100,63,128,100,.008f,0,0,0,t));FC_Refresh(t);}
    float before=FC_State.vx;CHECK(before>.24f&&fabsf(FC_State.vy)<1.e-6f);
    // Identical world velocity, expressed after a 90-degree body heading change.
    // A coordinate change alone must not create lateral velocity or braking.
    FC_SeedAttitude(0,0,1,g9::pi*.5f);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
    CHECK(FC_Flow(0,20,100,63,128,100,.008f,0,0,0,88));FC_Refresh(88);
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
static void flow_model() {
    using namespace g9;
    FlowSample s;
    s.quality=100; s.shutter=100; s.motion=128; s.observation=63;
    s.height=1; s.range_age=0; s.tilt_cos=1; s.dt=.008f;
    s.dx=-8; s.dy=-4; s.gyro=Vec3(0,0,.5f);
    FlowVelocity f;
    f.config.rad_count=.0001f;
    // Pure spin, camera 10 cm ahead and 20 cm left of the reference.
    Vec3 arm(.1f,-.2f,0);
    CHECK(f.convert(s,arm)&&f.raw.norm()<1.e-6f);
    float turn=f.variance;
    s.dx-=16;
    CHECK(f.convert(s,arm)&&fabsf(f.raw.x-.2f)<1.e-6f&&fabsf(f.raw.y)<1.e-6f);
    s.gyro.z=0;
    CHECK(f.convert(s)&&turn>f.variance+.0024f);
    s.gyro.z=4.1f;
    CHECK(!f.convert(s));

    FlowStream stream;
    FlowGeometryMean geom={1,0,1,0,0,FlowView()};
    s.gyro.z=0; s.dx=-1; s.dy=0;
    CHECK(stream.ingest(s,geom,8));
    float step=stream.config.rad_count/s.dt;
    CHECK(fabsf(stream.variance-(.04f*.04f+step*step/6))<1.e-7f);
    float first=stream.variance;
    for(unsigned t=16;t<=160;t+=8) CHECK(stream.ingest(s,geom,t));
    CHECK(stream.variance<first*.25f);
    stream.distrust(); s.dx=0;
    CHECK(stream.ingest(s,geom,168)&&stream.filtered.x>0&&stream.variance<first);
    CHECK(stream.ingest(s,geom,184)&&stream.filtered.x==0&&stream.variance==first);

    // A high-quality, off-centre stripe can look like horizontal motion
    // during a vertical manoeuvre. Its uncertainty must survive a long streak.
    geom.view.climb=.5f;
    for(unsigned t=192;t<=400;t+=8) CHECK(stream.ingest(s,geom,t));
    CHECK(stream.variance>=.01f && stream.filtered.norm()==0);
    geom.view.climb=-.5f;
    float rise=stream.variance;
    CHECK(stream.ingest(s,geom,408)&&fabsf(stream.variance-rise)<1.e-6f);

    // For pure roll the right axis has the largest one-count displacement.
    // Compare the bound against a finite difference, including camera offset.
    float quantum;
    FlowView view(0,.6f,0);
    CHECK(f.convert(s,flow_arm(),view,&quantum));
    float right=f.raw.y;
    s.dy=1;
    CHECK(f.convert(s,flow_arm(),view));
    CHECK(fabsf(right-f.raw.y-quantum)<1.e-6f);
    CHECK(quantum>1.5f*s.height*f.config.rad_count/s.dt);

    for(int i=-32768;i<=32768;++i){
        float a=i*(pi/16384),sn,cs;
        sin_cos(a,sn,cs);
        CHECK(fabs(sin(double(a))-sn)<4.e-7&&fabs(cos(double(a))-cs)<4.e-7);
    }
}

static void gyro_pipeline() {
    FC_Init();
    for(unsigned t=0;t<=192;t+=2)CHECK(FC_GyroSample(t,.01f*t,0,-.02f*t));
    FC_PrepGyro(199);
    float x,y,z;
    CHECK(FC_FlowGyro(199,32,&x,&y,&z)&&fabsf(x-1.35f)<1.e-5f);
    CHECK(FC_FlowGyro(199,8,&x,&y,&z)&&fabsf(z+2.94f)<1.e-5f);
    FC_NavDiagnostics_t d;FC_NavigationDiagnostics(199,&d);CHECK(d.prepared==1);
    FC_PrepGyro(207);FC_FlowGap();
    CHECK(FC_FlowGyro(207,8,&x,&y,&z)&&fabsf(z+3.10f)<1.e-5f);
    FC_NavigationDiagnostics(207,&d);CHECK(d.missing==1&&d.prepared==1);
    FC_PrepGyro(215);FC_ResetEstimator();
    CHECK(!FC_FlowGyro(215,8,&x,&y,&z));
}

static void mounted_optics() {
    using namespace g9;
    // Construct synthetic counts with an independent 3-D rotation. Forward,
    // right and climb are IMU velocity components in the heading frame.
    FlowVelocity f;
    f.config.rad_count=.00001f;
    for(int sign=-1;sign<=1;sign+=2) {
        float roll=sign*.46f, pitch=-.27f;
        float sr=sinf(roll),cr=cosf(roll),sp=sinf(pitch),cp=cosf(pitch);
        Vec3 d(-sp,sr*cp,cr*cp);
        float depth=(.6f+.012f-(-.018f*d.x-.0063f*d.y+.012f*d.z))/d.z;
        for(int moving=0;moving<=1;++moving) {
            float x=.31f*moving,y=-.22f*moving,up=.37f*moving;
            float p=sign*1.1f,q=-.42f,r=.7f;
            float bx=cp*x+sp*up+q*.012f+r*.0063f;
            float by=sr*sp*x+cr*y-sr*cp*up-r*.018f-p*.012f;
            FlowSample s;
            s.quality=100;s.observation=63;s.motion=128;s.shutter=100;
            s.dt=.008f;s.height=.6f;s.tilt_cos=d.z;s.range_age=.01f;s.gyro=Vec3(p,q,r);
            s.dx=(int16_t)roundf((-bx/depth-q*f.config.rot_gain)*s.dt/f.config.rad_count);
            s.dy=(int16_t)roundf((-by/depth+p*f.config.rot_gain)*s.dt/f.config.rad_count);
            CHECK(f.convert(s,flow_arm(),FlowView(d.x,d.y,up)));
            CHECK(fabsf(f.raw.x-x)<.0006f && fabsf(f.raw.y-y)<.0006f);
        }
    }
    FlowGeometry history;
    FlowGeometryMean mean;
    for(unsigned t=0;t<=64;t+=8)
        CHECK(history.push(t,.6f,0,.9f,t,true,FlowView(0,t<24?.25f:-.25f,.5f)));
    CHECK(history.mean(64,8,48,mean));
    CHECK(mean.view.dy==.25f && mean.view.climb==.5f);
    CHECK(history.mean(64,8,40,mean) && mean.view.dy==0);
    CHECK(history.mean(64,8,0,mean) && mean.view.dy==-.25f);
    CHECK(!history.push(72,.6f,0,1,72,true,FlowView(0,0,NAN)));
    CHECK(!history.mean(72,8,0,mean));
    // One linear segment and the same trajectory split at its midpoint.
    FlowGeometry whole, split;
    for(unsigned t=0;t<=8;t+=4) {
        float h=1.f/(1.f+t*.0625f);
        FlowView view(0,t/32.f,t/16.f);
        CHECK(split.push(t,h,0,1,0,true,view));
        if(t!=4) CHECK(whole.push(t,h,0,1,0,true,view));
    }
    FlowGeometryMean ref;
    CHECK(whole.mean(8,8,0,mean) && split.mean(8,8,0,ref));
    CHECK(fabsf(mean.eff_alt-ref.eff_alt)<1e-6f && fabsf(mean.var_ratio-ref.var_ratio)<1e-6f);
    CHECK(mean.view.dy==ref.view.dy && mean.view.climb==ref.view.climb && mean.range_age==ref.range_age);
}
static void test_control_bank() {
    ControlBank bank;
    float gains[3*LoopCount]={0};
    for(unsigned i=0;i<LoopCount;++i)gains[3*i]=1;
    gains[3*SpeedClimb+1]=4;
    PID_Configure(&bank,gains);
    PID_ResetBank(&bank,179);
    PID_Angles(&bank,0,0,-179,0);
    CHECK(bank.axis[RateYaw].Target==-2);
    PID_Horizontal(&bank,3,-2);
    CHECK(bank.axis[AngleRoll].Target==2 && bank.axis[AnglePitch].Target==3);
    PID_t &climb=bank.axis[SpeedClimb];
    climb.Target=10;
    CHECK(PID_Climb(&bank,0,72)==10);
    CHECK(fabsf(climb.Integral-.32f)<1e-5f);
    CHECK(PID_Climb(&bank,0,4)==4 && fabsf(climb.Integral-.32f)<1e-5f);
    PID_ResetBank(&bank,0);
    int16_t motor[4];
    PID_Rates(&bank,-3,4,-2,50,motor);
    CHECK(motor[0]==51 && motor[1]==41 && motor[2]==55 && motor[3]==53);
    g9::Vec3 axis=g9::quad_axes(motor);
    CHECK(axis.x==3 && axis.y==-4 && axis.z==2);
    PID_Rates(&bank,0,0,0,50,motor);
    CHECK(climb.Integral==0 && !climb.Primed);

    float conservative[3*LoopCount]={0};
    conservative[3*SpeedForward]=conservative[3*SpeedRight]=.04f;
    conservative[3*SpeedForward+1]=conservative[3*SpeedRight+1]=.01f;
    PID_Configure(&bank,conservative);
    PID_Horizontal(&bank,96,-96); // about 0.256 m/s in the board's flow units
    CHECK(fabsf(bank.axis[SpeedForward].Out)>3.8f&&fabsf(bank.axis[SpeedForward].Out)<3.9f);
    CHECK(fabsf(bank.axis[SpeedRight].Out)>3.8f&&fabsf(bank.axis[SpeedRight].Out)<3.9f);
    PID_Horizontal(&bank,1000,-1000);
    CHECK(bank.axis[SpeedForward].Out==-5&&bank.axis[SpeedRight].Out==5);
}
static void default_course() {
    FC_Init();
    FC_Plan_t plan;
    FC_GetPlan(&plan);
    CHECK(plan.count==4);
    CHECK(plan.waypoint[0][0]==5 && plan.waypoint[0][1]==0);
    CHECK(plan.waypoint[1][0]==5 && plan.waypoint[1][1]==3.5f);
    CHECK(plan.waypoint[2][0]==0 && plan.waypoint[2][1]==3.5f);
    CHECK(plan.waypoint[3][0]==0 && plan.waypoint[3][1]==0);
}
int main() {
    default_course();
    test_control_bank();
    mounted_optics();
    flow_model();gyro_pipeline();
    flow_trust();stop_without_fix();flow_quality();flow_frame_invariance();flow_rotating_basis();
    FC_Init();FC_SeedAttitude(0,0,1,0);
    CHECK(!FC_StartMission(0,0));
    for(unsigned ms=8;ms<=2000;ms+=8) {
        CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
        CHECK(FC_Predict(0,0,1,.008f));
        if(ms%40==0)CHECK(FC_Range(.477f,ms));
        if(ms>40)CHECK(FC_Flow(0,0,100,0x3f,0,100,.008f,0,0,0,ms));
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
    CHECK(fabsf(p.Integral)<.001f);CHECK(p.Out==1);p.Target=0;PID_Update(&p,.002f);CHECK(fabsf(p.Out)<.001f);
    p.Target=.2f;PID_Update(&p,.002f);G9_PID_Track(&p,0,.002f);CHECK(p.Integral<0);
    PID_Init(&p);CHECK(p.Integral==0&&p.Primed==0);
    printf("PASS runtime C ABI / flow quality / PID adapter: %u checks\n",checks);return 0;
}
