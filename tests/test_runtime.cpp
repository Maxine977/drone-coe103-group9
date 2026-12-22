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
    CHECK(f.update(s));CHECK(fabsf(f.raw.x-1.06f*4*.477f*f.config.rad_count/.008f)<1.e-5f);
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
    s.height=1.2f;
    for(unsigned mode=0;mode<3;++mode){
        s.observation=(mode<<6)|63;
        s.shutter=mode==2?0x25998:65520;
        s.quality=85;
        g9::FlowConfidence confidence;
        CHECK(f.update(s));base=f.variance;
        for(unsigned i=0;i<=128;++i){
            CHECK(f.update(s)&&f.variance==base);
            CHECK(confidence.push(s,i*8,8)==(i>=126));
        }
        s.quality=84;CHECK(!confidence.push(s,129*8,8));
        s.quality=120;s.shutter=0;CHECK(!confidence.push(s,130*8,8));
        s.shutter=65520;s.motion=1;CHECK(!confidence.push(s,131*8,8));
        s.motion=0;
    }
}

static void flow_cadence() {
    // Complete bursts with 7/9 ms timestamps, including a clock wrap.
    const unsigned start=0xffffff00U;
    FC_Init();FC_SeedAttitude(0,0,1,0);
    unsigned elapsed=0, range_at=0, imu_at=start-100;
    for(unsigned n=0;n<=160;++n) {
        unsigned width=n%2?7:9;
        if(n)elapsed+=width;
        while(int32_t(start+elapsed-imu_at)>=0) {
            CHECK(FC_GyroSample(imu_at,0,0,0));
            imu_at+=2;
        }
        if(n==0||elapsed-range_at>=32){
            CHECK(FC_Range(.7f,start+elapsed));
            range_at=elapsed;
        }
        CHECK(FC_PredictAt(0,0,1,start+elapsed));
        const FC_Optical_t burst={start+elapsed,100,0,0,uint16_t(width),110,63,0x10};
        FC_BoardOptical(&burst);
        FC_NavDiagnostics_t d;
        FC_NavigationDiagnostics(start+elapsed,&d);
        CHECK(d.flow_result==(n==0?FC_FLOW_GEOMETRY:elapsed<1015?FC_FLOW_ACQUIRING:FC_FLOW_FUSED));
    }
    // A real missing window must break the lock, even if the next
    // packet itself has a normal duration and good image quality.
    CHECK(FC_PredictAt(0,0,1,start+elapsed+16));
    CHECK(!FC_Flow(0,0,110,63,0x10,100,.008f,0,0,0,start+elapsed+16));
    FC_NavDiagnostics_t d;
    FC_NavigationDiagnostics(start+elapsed+16,&d);
    CHECK(!d.valid&&d.flow_result==FC_FLOW_ACQUIRING);
    FC_Optical_t burst={start+elapsed+24,100,0,0,8,110,63,0x10};
    FC_ResetEstimator();
    FC_BoardOptical(&burst);
    FC_NavigationDiagnostics(burst.time_ms,&d);
    CHECK(!d.valid&&d.flow_result==FC_FLOW_GYRO);
}

static void challenging_surface() {
    // Acquire on elapsed exposure timestamps across uint32 wrap. A single
    // warning immediately stops fusion while inertial propagation continues.
    const unsigned start=0xffffff00U;
    FC_Init();FC_SeedAttitude(0,0,1,0);
    for(unsigned i=0;i<=1008;i+=8) {
        if(i%40==0)CHECK(FC_Range(.733f,start+i));
        CHECK(!!FC_Flow(0,0,120,63,0x10,65520,.008f,0,0,0,start+i)==(i>1000));
    }
    FC_Refresh(start+1008);CHECK(FC_State.horizontal_valid);
    FC_NavDiagnostics_t d;
    FC_NavigationDiagnostics(start+1008,&d);CHECK(d.accepted_flow==1);
    CHECK(!FC_Flow(0,0,91,63,0x13,10028,.008f,0,0,0,start+1016));
    FC_Refresh(start+1016);CHECK(!FC_State.horizontal_valid);
    for(unsigned i=1024;i<=2032;i+=8) {
        if(i%40==0)CHECK(FC_Range(.733f,start+i));
        CHECK(FC_Predict(-.01f,0,1,.008f));
        CHECK(!!FC_Flow(0,0,91,63,0x10,10028,.008f,0,0,0,start+i)==(i>2024));
        FC_Refresh(start+i);
        if(i==2024)CHECK(!FC_State.horizontal_valid&&FC_State.x>.04f&&FC_State.vx>.09f);
    }
    FC_NavigationDiagnostics(start+2032,&d);
    CHECK(d.accepted_flow==2&&FC_State.horizontal_valid);
    FC_FlowGap();FC_Refresh(start+2040);CHECK(!FC_State.horizontal_valid);
    CHECK(!FC_Flow(0,0,91,63,0x10,10028,.008f,0,0,0,start+2048));
}

static void flow_innovation_recovery() {
    FC_Init();FC_SeedAttitude(0,0,1,0);
    for(unsigned t=0;t<=1200;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(!!FC_Flow(0,0,100,63,128,100,.008f,0,0,0,t)==(t>=1008));
    }
    FC_NavDiagnostics_t d;
    FC_NavigationDiagnostics(1200,&d);
    unsigned before=d.accepted_flow;
    CHECK(d.valid&&before>0);
    // Large, convertible displacement rejected by the velocity innovation gate.
    CHECK(!FC_Flow(16,0,100,63,128,100,.008f,0,0,0,1208));
    FC_NavigationDiagnostics(1208,&d);
    CHECK(d.valid&&d.accepted_flow==before&&d.innovation==1&&d.window_end_age_ms==8);
    CHECK(FC_Flow(0,0,100,63,128,100,.008f,0,0,0,1216));
    FC_Refresh(1216);FC_NavigationDiagnostics(1216,&d);
    CHECK(d.valid&&d.accepted_flow==before+1&&d.window_end_age_ms==0);
    CHECK(FC_State.vx==0&&FC_State.vy==0); // the rejected sample never entered the LPF history
    for(unsigned t=1224;t<=1424;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(!FC_Flow(16,0,100,63,128,100,.008f,0,0,0,t));
        FC_NavigationDiagnostics(t,&d);
        CHECK(d.accepted_flow==before+1&&d.window_end_age_ms==t-1216);
        CHECK(d.innovation==1+(t-1216)/8&&!!d.valid==(t-1216<=200));
    }
    for(unsigned t=1432;t<=2440;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(!!FC_Flow(0,0,100,63,128,100,.008f,0,0,0,t)==(t==2440));
    }
}

static void stop_without_fix() {
    FC_Init();FC_SeedAttitude(0,0,1,0);
    for(unsigned t=0;t<=1008;t+=8) {
        if(t%40==0)CHECK(FC_Range(.5f,t));
        CHECK(!!FC_Flow(-1,0,100,63,128,100,.008f,0,0,0,t)==(t>1000));
    }
    for(unsigned t=1016;t<=1240;t+=8) CHECK(FC_BoardPredict(0,0,1,t,1));
    FC_Refresh(1240);
    float pos=FC_State.x,var=FC_State.position_variance;
    CHECK(!FC_State.horizontal_valid&&FC_State.vx==0);
    for(unsigned t=1248;t<=3240;t+=8) CHECK(FC_BoardPredict(.01f,0,1,t,1));
    FC_Refresh(3240);
    CHECK(FC_State.x==pos&&FC_State.position_variance>var+.01f);
    CHECK(FC_Range(.5f,3240));
    CHECK(!FC_Flow(0,0,100,63,0,100,.008f,0,0,0,3240));
    for(unsigned t=3248;t<=4280;t+=8) {
        if(t%40==0)CHECK(FC_Range(.5f,t));
        CHECK(FC_BoardPredict(0,0,1,t,1));
        FC_Flow(0,0,100,63,0,100,.008f,0,0,0,t);
    }
    FC_Refresh(4280);
    CHECK(FC_State.horizontal_valid&&FC_State.position_variance>var+.01f);
}

static void flow_frame_invariance() {
    FC_Init();CHECK(FC_SetParameter(7,.001f));CHECK(FC_SetParameter(8,0));CHECK(FC_ApplyParameters());
    FC_SeedAttitude(0,0,1,0);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
    for(unsigned t=0;t<=1080;t+=8){
        if(t%40==0)CHECK(FC_Range(.1f,t));
        CHECK(!!FC_Flow(-20,0,100,63,128,100,.008f,0,0,0,t)==(t>1000));
        FC_Refresh(t);
    }
    float before=FC_State.vx;CHECK(fabsf(before-.265f)<.005f&&fabsf(FC_State.vy)<1.e-6f);
    FC_SeedAttitude(0,0,1,g9::pi*.5f);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
    CHECK(FC_Flow(0,20,100,63,128,100,.008f,0,0,0,1088));FC_Refresh(1088);
    CHECK(FC_State.vx<before && FC_State.vx>=.25f*.85f&&fabsf(FC_State.vy)<1.e-6f);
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
    CHECK(f.convert(s,arm)&&fabsf(f.raw.x-.212f)<1.e-6f&&fabsf(f.raw.y)<1.e-6f);
    s.gyro.z=0;
    CHECK(f.convert(s)&&turn>f.variance+.0024f);
    s.gyro.z=4.1f;
    CHECK(!f.convert(s));

    FlowStream stream;
    FlowGeometryMean geom={1,0,1,0,0,FlowView()};
    s.gyro.z=0; s.dx=-1; s.dy=0;
    CHECK(stream.ingest(s,geom,8,8));
    float step=stream.config.rad_count/s.dt;
    CHECK(fabsf(stream.variance-(.04f*.04f+step*step/6))<1.e-7f);
    float first=stream.variance;
    for(unsigned t=16;t<=160;t+=8) CHECK(stream.ingest(s,geom,t,8));
    CHECK(stream.variance<first*.25f);
    stream.distrust(); s.dx=0;
    CHECK(stream.ingest(s,geom,168,8)&&stream.filtered.x>0&&stream.variance<first);
    CHECK(stream.ingest(s,geom,184,8)&&stream.filtered.x==0&&stream.variance==first);

    // A high-quality, off-centre stripe can look like horizontal motion
    // during a vertical manoeuvre. Its uncertainty must survive a long streak.
    geom.view.climb=.5f;
    for(unsigned t=192;t<=400;t+=8) CHECK(stream.ingest(s,geom,t,8));
    CHECK(stream.variance>=.01f && stream.filtered.norm()==0);
    geom.view.climb=-.5f;
    float rise=stream.variance;
    CHECK(stream.ingest(s,geom,408,8)&&fabsf(stream.variance-rise)<1.e-6f);

    // For pure roll the right axis has the largest one-count displacement.
    // Compare the bound against a finite difference, including camera offset.
    float quantum;
    FlowView view(0,.6f,0);
    CHECK(f.convert(s,flow_arm(),view,&quantum));
    float right=f.raw.y;
    s.dy=1;
    CHECK(f.convert(s,flow_arm(),view));
    CHECK(fabsf(right-f.raw.y-.85f*quantum)<1.e-6f);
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
            CHECK(fabsf(f.raw.x-1.06f*x)<.0006f && fabsf(f.raw.y-.85f*y)<.0006f);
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
    for(int i=0;i<40;++i) PID_Horizontal(&bank,3,-2,0,3);
    CHECK(bank.axis[AngleRoll].Target==2 && bank.axis[AnglePitch].Target==3);
    PID_t &climb=bank.axis[SpeedClimb];
    climb.Target=10;
    CHECK(PID_Climb(&bank,0,72)==10);
    CHECK(fabsf(climb.Integral-.32f)<1e-5f);
    CHECK(PID_Climb(&bank,0,4)==4 && fabsf(climb.Integral-.32f)<1e-5f);
    // A climb transient can push the next rise ceiling below equilibrium.
    // Recover without losing trim or integrating against that ceiling.
    climb.Kp=1.5f;climb.Ki=2;climb.Target=15;climb.Integral=42;
    CHECK(PID_Climb(&bank,30,72)==19);
    float equilibrium=climb.Integral;
    CHECK(equilibrium<42&&equilibrium>41);
    CHECK(PID_Climb(&bank,0,23)==23&&climb.Integral==equilibrium);
    CHECK(PID_Climb(&bank,20,27)==27&&climb.Integral<equilibrium);
    for(int cap=31;cap<63;cap+=4)CHECK(PID_Climb(&bank,0,cap)==cap);
    CHECK(PID_Climb(&bank,0,67)>=64);
    PID_ResetBank(&bank,0);
    int16_t motor[4];
    PID_Rates(&bank,-3,4,-2,50,motor);
    CHECK(motor[0]==51 && motor[1]==41 && motor[2]==55 && motor[3]==53);
    g9::Vec3 axis=g9::quad_axes(motor);
    CHECK(axis.x==3 && axis.y==-4 && axis.z==2);
    PID_Rates(&bank,-3,4,-2,100,motor);
    axis=g9::quad_axes(motor);
    CHECK(axis.x==3&&axis.y==-4&&axis.z==2);
    CHECK(motor[2]==100&&motor[1]==86);
    PID_Rates(&bank,0,0,0,100,motor);
    for(unsigned i=0;i<4;++i) CHECK(motor[i]==100);
    PID_Rates(&bank,0,0,0,50,motor);
    CHECK(climb.Integral==0 && !climb.Primed);

    float conservative[3*LoopCount]={0};
    conservative[3*SpeedForward]=conservative[3*SpeedRight]=.04f;
    conservative[3*SpeedForward+1]=conservative[3*SpeedRight+1]=.01f;
    PID_Configure(&bank,conservative);
    for(int i=0;i<40;++i) PID_Horizontal(&bank,96,-96,1,3);
    CHECK(bank.axis[SpeedForward].Out==-3&&bank.axis[SpeedRight].Out==3);
    PID_Horizontal(&bank,1000,-1000,1,3);
    CHECK(bank.axis[SpeedForward].Out==-3&&bank.axis[SpeedRight].Out==3);
}
static void adaptive_trim() {
    ControlBank bank;
    float gains[3*LoopCount]={0};
    gains[3*RateRoll]=.15f;
    gains[3*RateRoll+1]=.2f;
    gains[3*SpeedRight]=.015f;
    gains[3*SpeedRight+1]=.001f;
    PID_Configure(&bank,gains);
    PID_t& rate=bank.axis[RateRoll];
    int16_t motor[4];
    // A 0.2% correction survives integer PWM. Quantization alone cannot erase it.
    rate.Integral=.2f;
    float delivered=0;
    for(int i=0;i<100;++i) {
        PID_Rates(&bank,0,0,0,60,motor);
        delivered+=g9::quad_axes(motor).x;
    }
    CHECK(fabsf(delivered-20)<.51f&&rate.Integral==.2f);
    for(int i=0;i<500;++i) PID_Rates(&bank,10,0,0,60,motor);
    CHECK(fabsf(rate.Integral+1.8f)<.01f);
    for(int i=0;i<1100;++i) PID_Rates(&bank,10,0,0,60,motor);
    CHECK(rate.Integral==-6);
    for(int i=0;i<3100;++i) PID_Rates(&bank,-10,0,0,60,motor);
    CHECK(rate.Integral==6);
    PID_ResetBank(&bank,0);
    CHECK(rate.Integral==0&&bank.remainder[0]==0&&!bank.clipped);
    for(int i=0;i<100;++i) PID_Rates(&bank,3,0,0,20,motor);
    CHECK(rate.Integral==0);
    PID_Rates(&bank,-500,0,0,80,motor);
    CHECK(bank.clipped&&motor[0]==100&&motor[2]==100&&bank.remainder[0]==0);
    CHECK(rate.Integral<0&&rate.Integral>=-6);
    PID_ResetBank(&bank,0);
    PID_t& speed=bank.axis[SpeedRight];
    float last=0;
    for(int i=0;i<500;++i) {
        PID_Horizontal(&bank,0,40,1,3);
        CHECK(fabsf(speed.Out-last)<=ManualTiltRate*.008f+.00001f);
        if(!i)CHECK(fabsf(speed.Out+ManualTiltRate*.008f)<.00001f);
        last=speed.Out;
    }
    CHECK(speed.Integral==-1.5f&&speed.Out<0&&speed.Out>=-3);
    for(int i=0;i<100;++i) PID_Horizontal(&bank,0,-80,0,3);
    CHECK(speed.Integral==-1.5f&&bank.applied_ki[1]==0);
    bank.clipped=1;
    PID_Horizontal(&bank,0,-40,1,3);
    CHECK(speed.Integral==-1.5f);
    bank.clipped=0;
    for(int i=0;i<600;++i) PID_Horizontal(&bank,0,-60,1,1.5f);
    CHECK(speed.Integral>0&&speed.Out<=1.5f);
    PID_Horizontal(&bank,0,NAN,1,3);
    CHECK(!speed.Primed&&speed.Out==0&&speed.Integral==0);
}

static void launch_trim() {
    ControlBank bank;
    int16_t pwm[4];
    float current[3*LoopCount]={.065f,.08f,.0006f,.055f,.04f,.0012f};
    PID_Configure(&bank,current);
    PID_BeginLaunch(&bank);
    CHECK(bank.launch==3);
    PID_EndLaunch(&bank);
    for(int i=0;i<500;i++)PID_Rates(&bank,-8,-8,0,60,pwm);
    CHECK(fabsf(bank.axis[RateRoll].Integral-.64f)<.001f);
    CHECK(fabsf(bank.axis[RatePitch].Integral-.32f)<.001f);
    float gains[3*LoopCount]={.055f,.04f,.0012f,.04f,.07f,.0016f};
    PID_Configure(&bank,gains);
    PID_BeginLaunch(&bank);
    PID_Rates(&bank,2,2,0,0,pwm);
    CHECK(bank.clipped&&bank.launch&&bank.trim_travel==0);
    for(int i=0;i<100;i++)PID_Rates(&bank,10,10,0,60,pwm);
    CHECK(bank.launch&&bank.axis[RateRoll].Integral<-1);
    float custom=bank.axis[RatePitch].Integral;
    PID_EndLaunch(&bank);
    CHECK(bank.axis[RatePitch].Integral==custom&&custom<0);
    CHECK(bank.axis[RateRoll].Integral<0&&bank.axis[RateRoll].Integral>-1);
    PID_ResetBank(&bank,0);
    PID_BeginLaunch(&bank);
    for(int i=0;i<800;i++)PID_Rates(&bank,(i/50)%2?10:-10,0,0,60,pwm);
    CHECK(!bank.launch&&bank.trim_travel>=6);
    float after=bank.axis[RateRoll].Integral;
    for(int i=0;i<100;i++)PID_Rates(&bank,10,0,0,60,pwm);
    CHECK(fabsf(bank.axis[RateRoll].Integral-after+.08f)<.001f);
    PID_ResetBank(&bank,0);
    CHECK(!bank.launch&&bank.trim_travel==0&&bank.trim[0]==0);
    // Even when the trim budget ends mid-correction, only the slow part
    // transfers. A custom axis keeps its own integral.
    PID_BeginLaunch(&bank);
    bank.axis[RateRoll].Target=-20;
    bank.axis[RateRoll].Integral=-5;
    bank.axis[RatePitch].Integral=2;
    bank.trim[RateRoll]=-1.25f;
    bank.trim_travel=6;
    PID_EndLaunch(&bank);
    CHECK(bank.axis[RateRoll].Integral==-1.25f && bank.axis[RatePitch].Integral==2);
}
static void launch_handoff() {
    // Start away from the estimator origin. The pad frame is fixed before
    // any optical sample, including at zero yaw and on repeated launches.
    FC_Init();
    for(unsigned t=8;t<=800;t+=8){
        CHECK(FC_BoardPredict(-.04f,0,1,t,0));
        if(t%40==0)CHECK(FC_Range(.48f,t));
    }
    CHECK(FC_BoardPredict(0,0,1,808,1)); // stop on the pad at the new location
    FC_Refresh(808);
    CHECK(FC_State.x>.1f && FC_StartMission(808,0));
    CHECK(FC_State.x==0 && FC_State.origin_x==0 && !FC_State.horizontal_valid);
    for(unsigned t=816;t<=1056;t+=8){
        CHECK(FC_BoardPredict(-.13f,0,1,t,0));
        if(t%40==0)CHECK(FC_Range(.48f,t));
    }
    FC_Refresh(1056);
    float drift=FC_State.x;
    CHECK(drift>.038f && FC_State.vx>.30f);
    // A matching forward flow cannot erase the already travelled distance.
    // During acquisition it corrects a small velocity mismatch toward 0.25 m/s.
    for(unsigned t=1064;t<=2240;t+=8){
        CHECK(FC_BoardPredict(0,0,1,t,0));
        if(t%40==0)CHECK(FC_Range(.48f,t));
        FC_Flow(-2,0,100,63,128,100,.008f,0,0,0,t);
        FC_Refresh(t);
        CHECK(FC_State.origin_x==0 && FC_State.x>drift && fabsf(FC_State.y)<.001f);
        if(t==1456)CHECK(!FC_State.horizontal_valid && FC_State.vx<.28f);
        if(t>=2072)CHECK(FC_State.horizontal_valid);
    }
    FC_StopMission();
    FC_FlowGap();
    for(unsigned t=2248;t<=2720;t+=8) {
        CHECK(FC_BoardPredict(0,0,1,t,1));
        if(t%40==0)CHECK(FC_Range(.48f,t));
    }
    CHECK(FC_StartMission(2720,0) && FC_State.x==0 && FC_State.origin_x==0);
    // A second climb after stale flow history. True forward speed ramps
    // to 0.25 m/s in 240 ms, while the IMU over-reports the acceleration.
    float previous=0, largest_step=0;
    for(unsigned t=2728;t<=3600;t+=8) {
        bool ramp=t<=2960;
        CHECK(FC_BoardPredict(ramp?-.13f:0,0,1,t,0));
        if(t%40==0)CHECK(FC_Range(.48f,t));
        if(!ramp)FC_Flow(-2,0,100,63,128,100,.008f,0,0,0,t);
        FC_Refresh(t);
        largest_step=fmaxf(largest_step,fabsf(FC_State.x-previous));
        previous=FC_State.x;
        CHECK(!FC_State.horizontal_valid && FC_State.origin_x==0);
    }
    CHECK(fabsf(FC_State.vx-.25f)<.03f && fabsf(FC_State.x-.19f)<.022f && largest_step<.015f);
}

static void mission_heading() {
    // A 9 ms scheduler cadence samples the pad every 45 ms. Small
    // heading noise across the wrap must still be averaged.
    FC_Init();
    FC_SeedAttitude(0,0,1,g9::pi-.02f);
    for(unsigned t=9;t<=2979;t+=9) {
        CHECK(FC_Attitude(0,0,1,0,0,.013333333f,.009f));
        CHECK(FC_BoardPredict(0,0,1,t,1));
        if(t%45==0)CHECK(FC_Range(1,t));
    }
    CHECK(FC_StartMission(2979,0));
    CHECK(fabsf(FC_State.yaw-.02f)<.001f);
    FC_StopMission();
    // The aircraft is turned on the pad immediately before the next start.
    for(unsigned t=2988;t<=4500;t+=9) {
        CHECK(FC_Attitude(0,0,1,0,0,t>4050?2.f:0,.009f));
        CHECK(FC_BoardPredict(0,0,1,t,1));
        if(t%45==0)CHECK(FC_Range(1,t));
    }
    CHECK(FC_StartMission(4500,0) && fabsf(FC_State.yaw)<4*g9::pi/180);
    // History older than three seconds must not displace the launch axis.
    // The 75 samples straddle +/-pi and end one degree past the mean.
    FC_Init();
    FC_SeedAttitude(0,0,1,g9::pi-0.02f);
    for(unsigned t=8;t<=4008;t+=8) {
        CHECK(FC_Attitude(0,0,1,0,0,t<=1008?0:.013333333f,.008f));
        CHECK(FC_BoardPredict(0,0,1,t,1));
        if(t%40==0)CHECK(FC_Range(1,t));
    }
    FC_Refresh(4008);
    CHECK(!FC_StartMission(4008,1)&&FC_State.yaw < -3);
    CHECK(FC_StartMission(4008,0));
    CHECK(fabsf(FC_State.yaw-.01973f)<.0006f&&FC_State.yaw_target==0);
    CHECK(!FC_MagneticRaw(640,503,-201,.04f));
    CHECK(FC_BoardPredict(-.1f,0,1,4016,0));
    FC_Refresh(4016);
    CHECK(FC_State.vx>.007f&&fabsf(FC_State.vy)<.0003f&&FC_State.x>0);
    FC_StopMission();
    for(int calibrated=0;calibrated<2;++calibrated){
        FC_Init();
        CHECK(FC_SetParameter(11,float(calibrated))&&FC_ApplyParameters());
        FC_SeedAttitude(0,0,1,g9::pi/2);
        for(unsigned t=8;t<=1600;t+=8) {
            if(t%40==0)CHECK(FC_Range(1,t));
            CHECK(FC_BoardPredict(0,0,1,t,1));
            FC_Flow(0,0,100,63,0,100,.008f,0,0,0,t);
            FC_Refresh(t);
        }
        CHECK(FC_StartMission(1600,0)&&fabsf(FC_State.yaw)<1.e-4f);
        FC_MissionTick(1600,.008f,0,0,1);
        CHECK(FC_State.mission_state==FC_TRACK&&FC_State.command_forward>0);
        for(int k=0;k<25;k++)CHECK(!FC_MagneticRaw(800,0,100,.04f));
        CHECK(!FC_MagneticRaw(100,20,10,.04f));
        CHECK(!FC_MagneticRaw(0,800,100,.04f));
        CHECK(!FC_MagneticRaw(800,0,100,.5f));
        for(int k=0;k<10;k++)CHECK(FC_Attitude(0,0,1,0,0,1,.004f));
        float before=FC_State.yaw;
        CHECK(FC_MagneticRaw(800,0,100,.04f));
        CHECK(FC_State.yaw<before&&FC_State.yaw>before-.0001f);
        for(int k=0;k<3000;k++)FC_MagneticRaw(800,0,100,.04f);
        CHECK(fabsf(FC_State.yaw-(before-g9::pi/180))<.0005f);
        CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
        CHECK(fabsf(FC_State.yaw-(before-g9::pi/180))<.0005f);
        CHECK(fabsf(FC_State.roll)+fabsf(FC_State.pitch)<.0001f);
        for(unsigned t=1608;t<=1920;t+=8) {
            if(t%40==0)CHECK(FC_Range(1,t));
            CHECK(FC_BoardPredict(0,0,1,t,0));
            CHECK(FC_Flow(-1,0,100,63,128,100,.008f,0,0,0,t));
            FC_Refresh(t);
        }
        CHECK(FC_State.vx>.15f&&fabsf(FC_State.vy)<.02f&&FC_State.x>.02f);
        FC_StopMission();
    }
}
static void default_course() {
    FC_Init();
    FC_Plan_t plan;
    FC_GetPlan(&plan);
    CHECK(plan.count==4);
    CHECK(plan.arrival_radius==.25f&&plan.arrival_speed==.12f&&plan.dwell==2);
    plan.arrival_radius=.23f;plan.arrival_speed=.08f;plan.dwell=1.5f;
    CHECK(FC_SetPlan(&plan));plan.arrival_speed=0;CHECK(!FC_SetPlan(&plan));
    FC_GetPlan(&plan);
    CHECK(plan.arrival_radius==.23f&&plan.arrival_speed==.08f&&plan.dwell==1.5f);
    CHECK(plan.waypoint[0][0]==5 && plan.waypoint[0][1]==0);
    CHECK(plan.waypoint[1][0]==5 && plan.waypoint[1][1]==3.5f);
    CHECK(plan.waypoint[2][0]==0 && plan.waypoint[2][1]==3.5f);
    CHECK(plan.waypoint[3][0]==0 && plan.waypoint[3][1]==0);
}
int main() {
    launch_handoff();
    flow_cadence();
    mission_heading();
    default_course();
    test_control_bank();adaptive_trim();launch_trim();
    mounted_optics();
    flow_model();gyro_pipeline();flow_innovation_recovery();
    challenging_surface();flow_trust();stop_without_fix();flow_quality();flow_frame_invariance();flow_rotating_basis();
    FC_Init();FC_SeedAttitude(0,0,1,0);
    CHECK(!FC_StartMission(0,0));
    for(unsigned ms=8;ms<=2000;ms+=8) {
        CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
        CHECK(FC_Predict(0,0,1,.008f));
        if(ms%40==0)CHECK(FC_Range(.477f,ms));
        if(ms>40)CHECK(!!FC_Flow(0,0,100,0x3f,0,100,.008f,0,0,0,ms)==(ms>1048));
        if(ms%32==0)CHECK(FC_Barometer(0,ms));
        FC_Refresh(ms);
    }
    CHECK(FC_State.horizontal_valid&&FC_State.vertical_valid);
    CHECK(fabsf(FC_State.height-.477f)<.01f);
    CHECK(!FC_StartMission(2000,1));CHECK(FC_StartMission(2000,0));
    FC_MissionTick(2008,.008f,0,0,1);CHECK(FC_State.mission_active);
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
