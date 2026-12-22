#include "Baseline.hpp"
#include "Control.hpp"
#include "Estimation.hpp"
#include "Mission.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <limits>
extern "C" {
#include "IMU.h"
#include "PID.h"
}
using namespace g9;
static unsigned checks=0;
#define CHECK(x) do { ++checks; if(!(x)) { fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while(0)
static bool near(float a,float b,float e=1.e-5f) { return fabsf(a-b)<=e; }
static void reference() {
    PID_t c={0};BaselinePid cpp;
    c.Kp=cpp.kp=.15f;c.Ki=cpp.ki=.10f;c.Kd=cpp.kd=.03f;
    c.OutMin=cpp.minimum=-100;c.OutMax=cpp.maximum=100;
    PID_Init(&c);cpp.reset();
    for(unsigned i=0;i<10000;++i) {
        if(i%1231==0) { PID_Init(&c);cpp.reset(); }
        c.Target=cpp.target=200*sinf(float(i)*.13f);
        c.Actual=cpp.actual=20*cosf(float(i)*.17f);
        PID_Update(&c,.002f);cpp.update(.002f);
        CHECK(near(c.Out,cpp.out));CHECK(near(c.ErrorInt,cpp.integral));
    }
    c.Ki=cpp.ki=0;PID_Update(&c,.002f);cpp.update(.002f);
    CHECK(c.ErrorInt==0&&cpp.integral==0);
    BaselineAttitude a;Vec3 down(.02f,-.01f,1);
    IMU_InitQuaternion(down.x,down.y,down.z);a.seed(down);
    float maxError=0;
    for(unsigned i=0;i<10000;++i) {
        float t=float(i)*.004f;
        down=Vec3(.08f*sinf(t),.1f*cosf(t*.7f),1+.02f*sinf(t*2));
        Vec3 g(7*sinf(t*.5f),8*cosf(t*.9f),5);
        float r,p,y;
        IMU_6Axis_Gyro_Acc(down.x,down.y,down.z,g.x,g.y,g.z,&r,&p,&y,.004f);
        Vec3 e=a.update(down,g,.004f);
        maxError=fmaxf(maxError,fmaxf(fabsf(r-e.x),fmaxf(fabsf(p-e.y),fabsf(wrap((y-e.z)*pi/180)*180/pi))));
        CHECK(maxError<.002f);
    }
    int16_t motor[4];base_mix(50,5,10,3,motor);
    CHECK(motor[0]==68&&motor[1]==52&&motor[2]==42&&motor[3]==38);
    printf("factory C vs C++: 10000 PID + 10000 AHRS samples; max attitude difference %.8f deg\n",maxError);
}
static void controls() {
    Pid p;p.config=PidConfig(2,1,.1f,-1,1);
    for(unsigned i=0;i<10000;++i) p.update(100,0,.002f);
    CHECK(fabsf(p.sum_i)<.001f);CHECK(p.output==1);
    CHECK(near(p.update(0,0,.002f),0));
    p.update(0,1,.002f);CHECK(p.deriv<0);
    float nan=std::numeric_limits<float>::quiet_NaN();
    CHECK(p.update(nan,0,.002f)==0);CHECK(p.update(1,0,0)==0);
    MixResult m=mix(90,40,-30,20);CHECK(m.saturated);
    for(unsigned i=0;i<4;++i) CHECK(m.motor[i]>=0&&m.motor[i]<=100);
    CHECK(mix(nan,0,0,0).motor[0]==0);
    PositionControl c;Vec3 last;
    for(unsigned i=0;i<200;++i) {
        CHECK(c.update(Vec3(),Vec3(3,4,.5f),pi/2,.008f));
        CHECK(c.world_cmd.norm()<=.40001f&&c.body_cmd.norm()<=.40001f);
        CHECK(Vec3(c.world_cmd.x-last.x,c.world_cmd.y-last.y,0).norm()<=.002401f);
        CHECK(near(c.body_cmd.x,c.world_cmd.y));CHECK(near(c.body_cmd.y,-c.world_cmd.x));
        last=c.world_cmd;
    }
    CHECK(c.world_cmd.norm()>.399f);
    CHECK(!c.update(Vec3(nan,0,0),Vec3(),0,.008f));CHECK(c.world_cmd.norm()==0);
    CHECK(near(fwd_limit(.2f,.2f,.3f,.1f),0));
    CHECK(fwd_limit(1,.2f,.3f,.1f)>fwd_limit(.5f,.2f,.3f,.1f));
}
static void estimation() {
    Quaternion q;q.seed(Vec3(0,0,1),pi/2);
    Vec3 v=q.rotate(Vec3(1,0,0));CHECK(near(v.x,0));CHECK(near(v.y,1));
    Attitude a;
    for(unsigned i=0;i<250;++i) CHECK(a.update(Vec3(),Vec3(0,0,pi/2),.004f));
    CHECK(near(a.q.euler().z,pi/2,.00002f));CHECK(a.rej_acc==250);
    CHECK(a.update(Vec3(0,0,2),Vec3(),.004f));CHECK(a.acc_wgt==0);
    CHECK(!a.magnetic(Vec3(900,0,0),50,0,.04f));
    a.reset(Vec3(0,0,1),.1f);
    for(unsigned i=0;i<500;++i) CHECK(a.magnetic(Vec3(50,0,0),50,0,.04f));
    CHECK(fabsf(a.q.euler().z)<.001f);
    float nan=std::numeric_limits<float>::quiet_NaN();
    CHECK(!a.update(Vec3(0,0,1),Vec3(nan,0,0),.004f));
    AxisFilter f;
    for(unsigned i=0;i<10000;++i) {
        CHECK(f.predict(.1f,.008f));
        if(i%4==0) CHECK(f.observe(0,.0004f,1));
        if(i%16==0) CHECK(f.observe(0,.0025f,0));
        for(unsigned j=0;j<3;++j) { CHECK(f.P[j][j]>0);for(unsigned k=0;k<3;++k) CHECK(near(f.P[j][k],f.P[k][j],1.e-6f)); }
    }
    CHECK(fabsf(f.velocity)<.01f);CHECK(fabsf(f.bias-.1f)<.01f);CHECK(fabsf(f.position)<.02f);
    CHECK(!f.observe(100,.001f,0));CHECK(!f.observe(0,0,0));CHECK(!f.predict(nan,.008f));
    Navigation n;CHECK(n.range(1,.8f,10));CHECK(near(n.height.position,.8f));
    CHECK(!n.range(1,.8f,10));CHECK(!n.range(1,.5f,20));
    CHECK(n.flow(Vec3(.1f,0,0),pi/2,.001f,10));CHECK(fabsf(n.x.velocity)<.001f&&n.y.velocity>.08f);
    CHECK(n.valid_xy(100));CHECK(!n.valid_xy(211));
    CHECK(n.valid_z(100));CHECK(!n.valid_z(131));
    CHECK(!n.external(Vec3(),.01f,100,99));CHECK(!n.external(Vec3(),.01f,10,500));
    CHECK(fresh(0x10U,0xfffffff0U,32));CHECK(!fresh(0x10U,0xfffffff0U,31));
    Navigation stationary;Quaternion identity;
    for(unsigned i=1;i<5000;++i) {
        CHECK(stationary.predict(identity,Vec3(0,0,1),.008f));
        if(i%3==0) CHECK(stationary.range(.477f,1,i*8));
        if(i%4==0) CHECK(stationary.flow(Vec3(),0,.001f,i*8));
        if(i%4==0) CHECK(stationary.barometer(.02f*sinf(float(i)*.01f),i*8));
    }
    CHECK(fabsf(stationary.height.position-.477f)<.03f);
    CHECK(stationary.external(Vec3(.01f,.01f,.477f),.01f,39960,40000));
    CHECK(!stationary.external(Vec3(.01f,.01f,.477f),.01f,39960,40000));
    printf("fusion: bias estimate %.6f m/s^2; stationary height %.6f m\n",f.bias,stationary.height.position);
}
static void missionFlight(float yaw,bool triangle) {
    Mission m;
    if(triangle) {
        MissionPlan p;p.count=3;p.waypoint[0]=Vec3(1,0,.477f);p.waypoint[1]=Vec3(.5f,.866f,.477f);p.waypoint[2]=Vec3(0,0,.477f);
        CHECK(m.configure(p));
    }
    MissionInput in;in.valid_xy=in.valid_z=true;in.yaw=yaw;in.position=Vec3(2,-1,.04f);
    CHECK(m.start(in));
    unsigned seen=0;
    for(unsigned i=0;i<30000&&m.state!=Done;++i) {
        m.update(in,.008f);seen|=1U<<unsigned(m.state);
        CHECK(m.state!=Fault);
        Vec3 world=to_world(m.control.body_cmd,in.yaw);
        in.yaw=wrap(in.yaw+.04f*wrap(m.yaw_ref-in.yaw));
        in.velocity=in.velocity+(world-in.velocity)*(.008f/.25f);
        in.position=in.position+in.velocity*.008f;
        if(in.position.z<=.04f) {in.position.z=.04f;in.velocity.z=0;}
    }
    CHECK(m.state==Done);CHECK(m.stop_mot);CHECK(m.completed==m.plan.count);
    CHECK(Vec3(in.position.x-2,in.position.y+1,0).norm()<.15f);
    CHECK((seen&(1U<<Return))!=0);
    printf("%s mission, yaw %.0f deg: %.2f s, %u dwell nodes, landed and stopped\n",triangle?"triangle":"5 x 4 m rectangle",yaw*180/pi,m.total_sec,m.completed);
}
static void missionGuidance() {
    // First-leg COM7 estimate, then rotate the same deviation onto all
    // four legs and a diagonal return. Reconstruct the command at nonzero yaw.
    for(int i=0;i<5;++i) {
        Mission m;MissionInput in;in.valid_xy=in.valid_z=true;
        in.position=Vec3(1,-2,1);in.yaw=-.72f;
        CHECK(m.start(in));
        float angle=i==4?pi*.25f:i*pi*.5f;
        Vec3 u=to_world(Vec3(1,0,0),angle),n(-u.y,u.x,0);
        m.index=uint8_t(i);
        m.state=i==4?Return:Track;
        m.leg_src=m.origin+(i==4?u*(-5):Vec3());
        m.target=m.leg_src+u*5;
        in.position=m.leg_src+u*.494f+n*.359f;
        in.velocity=u*.4f+n*.051f;
        m.control.world_cmd=u*.4f;
        for(int j=0;j<175;++j) {
            Vec3 prev=m.control.world_cmd;
            m.update(in,.008f);
            CHECK(m.state==(i==4?Return:Track));
            CHECK(m.control.world_cmd.norm()<=.40001f);
            CHECK((m.control.world_cmd-prev).norm()<=.002401f);
        }
        Vec3 c=to_world(m.control.body_cmd,in.yaw);
        CHECK(c.dot(n)<-.25f&&c.dot(u)>.15f);
        // Simulate restoring the launch-side offset with a lagged velocity loop.
        for(int j=0;j<500;++j) {
            m.update(in,.008f);
            in.velocity=in.velocity+(m.control.world_cmd-in.velocity)*(.008f*2.41f);
            in.position=in.position+in.velocity*.008f;
            CHECK(m.state!=Fault);
        }
        CHECK(fabsf((in.position-m.leg_src).dot(n))<.05f);
    }
    Mission m;MissionInput in;in.valid_xy=in.valid_z=true;
    CHECK(m.start(in));
    in.position=Vec3(-.24f,.15f,.82f);
    in.velocity=Vec3(-.12f,.08f,.2f);
    for(int j=0;j<135;++j)m.update(in,.008f);
    Vec3 before=m.control.world_cmd;
    CHECK(before.x>.19f&&before.y<-.11f);
    in.position.z=.93f;
    m.update(in,.008f);
    CHECK(m.state==Track&&(m.control.world_cmd-before).norm()<.004f);
    for(int j=0;j<150;++j)m.update(in,.008f);
    CHECK(m.control.world_cmd.y<-.15f&&m.control.world_cmd.x>0);
}
static void legHeadings() {
    Mission m; MissionPlan p; p.count=1; p.waypoint[0]=Vec3(0,2,1);
    MissionInput in; in.valid_xy=in.valid_z=true; in.position=Vec3(1,-2,1);
    CHECK(m.configure(p)&&m.start(in));
    for(int i=0;i<100;++i)m.update(in,.008f);
    CHECK(m.yaw_ref>0&&m.yaw_ref<=.123f&&m.control.world_cmd.norm()<.001f);
    for(int direction=-1;direction<=1;direction+=2) {
        Mission turn; MissionPlan route=p;
        route.arrival_radius=.15f;
        route.waypoint[0].y=direction*2.f;
        MissionInput sample=in;
        CHECK(turn.configure(route)&&turn.start(sample));
        sample.position.x+=.18f; // within default radius, outside this mission's radius
        for(int n=0;n<80;++n)turn.update(sample,.008f);
        CHECK(turn.yaw_ref==0 && turn.control.world_cmd.x<-.1f);
        sample.position=in.position;
        for(int n=0;n<100;++n){sample.yaw=turn.yaw_ref;turn.update(sample,.008f);}
        float reference=turn.yaw_ref;
        CHECK(direction*reference>.25f);
        sample.yaw=reference-direction*.3f;
        turn.update(sample,.008f);
        CHECK(near(turn.yaw_ref,reference));
        sample.position.y+=.17f;
        turn.update(sample,.008f);
        CHECK(near(turn.yaw_ref,reference));
    }
    // COM8 1.0.38 at 31.758 s: maintain the measured offset and velocity
    // throughout the first corner. The yaw servo alone follows the command.
    Mission corner;
    MissionInput obs; obs.valid_xy=obs.valid_z=true; obs.position.z=1;
    CHECK(corner.start(obs)); corner.update(obs,.008f);
    obs.position=Vec3(5.093f,-.121f,.995f);
    obs.velocity=Vec3(-.012f,.016f,.004f);
    for(int n=0;n<500 && !corner.completed;++n)corner.update(obs,.008f);
    CHECK(corner.completed==1);
    for(int n=0;n<850;++n){
        obs.yaw+=.04f*wrap(corner.yaw_ref-obs.yaw);
        corner.update(obs,.008f);
        if(obs.yaw<pi/2-.075f)CHECK(corner.control.world_cmd.y<.20f);
    }
    CHECK(corner.state==Track && near(corner.yaw_ref,pi/2) && corner.control.body_cmd.x>.29f);
    Mission stuck=m;
    for(int i=0;i<1500;++i)stuck.update(in,.008f);
    CHECK(stuck.state==Track);
    for(int i=0;i<760;++i)stuck.update(in,.008f);
    CHECK(stuck.state==Fault && stuck.reason==Timeout);
    float paused=m.yaw_ref;
    in.valid_xy=false; m.update(in,.008f);
    CHECK(m.state==Hold&&m.yaw_ref==paused);
    in.valid_xy=true;
    for(int i=0;i<680;++i){
        in.yaw=m.yaw_ref; m.update(in,.008f);
        if(fabsf(wrap(in.yaw-pi/2))>.071f)CHECK(m.control.world_cmd.norm()<.001f);
    }
    CHECK(m.state==Track&&near(m.yaw_ref,pi/2)&&m.control.body_cmd.x>.3f);
    in.position=m.target;
    for(int i=0;i<500&&m.state!=Return;++i)m.update(in,.008f);
    CHECK(m.state==Return);
    for(int i=0;i<1150;++i){in.yaw=m.yaw_ref;m.update(in,.008f);}
    CHECK(near(m.yaw_ref,-pi/2)&&m.control.body_cmd.x>.3f);
    in.position=m.target;
    for(int i=0;i<80;++i)m.update(in,.008f);
    CHECK(m.state==Land&&near(m.yaw_ref,-pi/2));
    m.stop();p.waypoint[0]=Vec3(-2,-.2f,1);
    in.position=Vec3(0,0,1); in.yaw=pi-.1f;
    CHECK(m.configure(p)&&m.start(in));
    for(int i=0;i<120;++i){
        float before=m.yaw_ref; in.yaw=before; m.update(in,.008f);
        CHECK(fabsf(wrap(m.yaw_ref-before))<.0034f);
    }
    CHECK(m.yaw_ref< -3 && m.control.body_cmd.x>0);

    // Dwell inside the arrival radius, then drift outside it before turning.
    m=Mission();
    in=MissionInput();in.valid_xy=in.valid_z=true;in.position.z=1;
    CHECK(m.start(in));m.update(in,.008f);
    in.position=Vec3(5.22f,0,1);
    for(int i=0;i<500&&m.completed==0;++i)m.update(in,.008f);
    CHECK(m.completed==1);
    in.position.x=5.28f;
    // Replay the observed negative heading drift while XY is outside the
    // turn window. The held command remains at the arrival heading.
    for(int i=0;i<40;++i){
        in.yaw=-.002f*(i+1);
        m.update(in,.008f);
    }
    CHECK(near(m.yaw_ref,0)&&m.control.world_cmd.x<0&&near(m.control.world_cmd.y,0));
    in.position=Vec3(5,0,1);in.velocity.y=.13f;
    m.update(in,.008f);
    CHECK(near(m.yaw_ref,0)&&m.control.world_cmd.y<0);
    in.velocity=Vec3();
    for(int i=0;i<100;++i){in.yaw=m.yaw_ref;m.update(in,.008f);}
    CHECK(m.yaw_ref>.25f);
    in.yaw=m.yaw_ref;in.position.y=.28f;
    m.update(in,.008f);
    CHECK(near(m.yaw_ref,in.yaw)&&m.control.world_cmd.y<0);
    float hold=m.yaw_ref;
    in.yaw-=.25f;
    for(int i=0;i<30;++i)m.update(in,.008f);
    CHECK(near(m.yaw_ref,hold));
    in.yaw=hold;in.position=Vec3(5,0,1);
    m.update(in,.008f);
    CHECK(m.yaw_ref>hold);
    // Reach the end of the turn through the normal yaw ramp.
    for(int i=0;i<640&&fabsf(wrap(m.yaw_ref-pi/2))>.0001f;++i) {
        in.yaw=m.yaw_ref;
        m.update(in,.008f);
    }
    CHECK(near(m.yaw_ref,pi/2,.0001f));
    in.yaw=pi/2; in.position=Vec3(5,0,1);in.velocity.x=.13f;
    for(int i=0;i<30;++i)m.update(in,.008f);
    CHECK(m.stable_sec==0&&m.control.world_cmd.y<=0);
    in.velocity=Vec3();
    for(int i=0;i<24;++i)m.update(in,.008f);
    CHECK(m.stable_sec<.2f&&m.control.world_cmd.y<=0);
    for(int i=0;i<100;++i)m.update(in,.008f);
    CHECK(m.state==Track&&m.control.world_cmd.y>.15f);
}

static void waypointRecovery() {
    // Same displacement at the pad, on the first leg and after a waypoint.
    // Check the 1.0.32 command through launch and the first leg, including
    // the handoff from radial hold to line tracking.
    Mission launch;MissionInput in_launch;
    in_launch.valid_xy=in_launch.valid_z=true;
    in_launch.position.z=.85f;
    CHECK(launch.start(in_launch));
    in_launch.position.y=.184f;in_launch.velocity.y=.026f;
    for(int n=0;n<240;++n)launch.update(in_launch,.008f);
    CHECK(launch.state==Takeoff&&launch.control.world_cmd.y<-.23f&&launch.control.world_cmd.y>-.25f);
    in_launch.position.z=1;
    launch.update(in_launch,.008f);
    CHECK(launch.state==Track&&launch.completed==0&&launch.control.world_cmd.y>-.25f);
    in_launch.position.x=.282f;
    for(int n=0;n<240;++n)launch.update(in_launch,.008f);
    CHECK(launch.control.world_cmd.y<-.25f&&launch.control.world_cmd.y>-.28f);
    // Complete the first waypoint, turn, then apply the mirrored offset
    // on the second leg so the actual transition selects FastRecovery.
    in_launch.position=launch.target;
    in_launch.velocity=Vec3();
    for(int n=0;n<400&&launch.completed==0;++n)launch.update(in_launch,.008f);
    CHECK(launch.completed==1&&launch.target.y==3.5f);
    for(int n=0;n<620;++n){
        in_launch.yaw=launch.yaw_ref;
        launch.update(in_launch,.008f);
    }
    in_launch.position=Vec3(5.184f,.282f,1);
    in_launch.velocity=Vec3(.026f,.156f,0);
    for(int n=0;n<240;++n)launch.update(in_launch,.008f);
    CHECK(launch.state==Track&&launch.control.world_cmd.x<-.30f);
    // COM8: leaving (5,0) along +Y at 42.37 s. Correct a northward
    // excursion before advancing at cruise speed. Mirror for the other side.
    for(int d=-1;d<=1;d+=2) {
        Vec3 corner(5,0,1), target(5,3.5f,1);
        PositionControl c;
        Vec3 p(5+d*.184f,.282f,1), v(d*.026f,.156f,0);
        for(int n=0;n<200;++n) {
            Vec3 prev=c.world_cmd;
            CHECK(c.update(p,target,pi/2,.008f,&v,&corner,false,FastRecovery));
            CHECK((c.world_cmd-prev).norm()<=.002401f&&c.world_cmd.norm()<=.40001f);
        }
        CHECK(d*c.world_cmd.x<-.30f&&d*c.body_cmd.y>.30f&&c.world_cmd.y>.15f);
        c.reset();
        p.y=0;v.y=0;
        for(int n=0;n<150;++n)
            CHECK(c.update(p,corner,pi/4,.008f,&v,0,false,FastRecovery));
        CHECK(near(d*c.world_cmd.x,-(.184f*1.28f+.8f*.026f),.001f)&&near(c.world_cmd.y,0));
        // At the centre, brake tangential momentum on both turn directions.
        v=Vec3(0,d*.13f,0);
        for(int n=0;n<200;++n)CHECK(c.update(corner,corner,d*pi/2,.008f,&v,0,false,FastRecovery));
        CHECK(near(c.world_cmd.x,0)&&near(c.body_cmd.x,-.8f*.13f,.001f));
    }
    // Equal tangential damping in both directions at a corner.
    for(int d=-1;d<=1;d+=2) {
        PositionControl c;
        Vec3 origin, target(5,0,1), v(0,d*.2f,0);
        for(int n=0;n<100;n++)CHECK(c.update(Vec3(4.9f,0,1),target,0,.008f,&v,&origin));
        CHECK(d*c.world_cmd.y<-.14f && c.world_cmd.x>.10f && c.world_cmd.x<.14f);
    }
    // COM7 12:31:58Z. Enter the second leg from a completed dwell,
    // then cross the old 30 cm boundary with a live fix.
    Mission m;MissionInput in;in.valid_xy=in.valid_z=true;
    CHECK(m.start(in));
    in.position=Vec3(0,0,1);m.update(in,.008f);
    in.position=Vec3(5,0,1);
    // Inject the recorded overshoot just after the corner, independent of dwell length.
    for(int i=0;i<450 && m.completed==0;++i)m.update(in,.008f);
    CHECK(m.state==Track&&m.index==1&&m.completed==1);
    for(int i=0;i<500 && m.control.world_cmd.y<=0;++i){in.yaw=m.yaw_ref;m.update(in,.008f);}
    in.position=Vec3(4.926f,3.788f,.998f);in.velocity=Vec3(.019f,.153f,.001f);
    m.update(in,.008f);
    in.position=Vec3(4.925f,3.797f,.998f);in.velocity=Vec3(.002f,.09f,0);
    for(int i=0;i<155;++i)m.update(in,.008f);
    CHECK(m.state==Track&&m.reason==NoFault&&m.stable_sec==0);
    CHECK(m.control.world_cmd.y<-.2f&&m.target.y==3.5f);
    in.position=Vec3(5,4,1);m.update(in,.008f);
    CHECK(m.state==Track&&m.stable_sec==0);
    Mission outside=m;in.position.y=4.001f;outside.update(in,.008f);
    CHECK(outside.state==Fault&&outside.reason==Envelope);
    in.position=m.target;in.velocity=Vec3();
    for(int i=0;i<450 && m.completed==1;++i)m.update(in,.008f);
    CHECK(m.state==Track&&m.index==2&&m.completed==2);
    for(int i=0;i<500 && m.control.world_cmd.x>=0;++i){in.yaw=m.yaw_ref;m.update(in,.008f);}
    in.yaw=0;
    in.position=Vec3(5.31f,3.5f,1);m.update(in,.008f);
    CHECK(m.state==Track&&m.control.world_cmd.x<0);
    // A zero-length return at home gets the same recovery circle.
    m.state=Return;m.index=m.plan.count;m.target=m.leg_src=Vec3(0,0,1);
    in.position=Vec3(.45f,0,1);m.update(in,.008f);
    CHECK(m.state==Return&&m.stable_sec==0&&m.control.world_cmd.x<0);
    // Same distance, different closing speeds. A fast crossing needs
    // reverse thrust on the second leg in either field direction, even
    // with 29 cm still to travel. A stationary vehicle must pull in.
    for(int d=-1;d<=1;d+=2) {
        PositionControl c;
        Vec3 start(5,0,1), end(5,d*3.5f,1), p(5,d*3.21f,1), v(0,d*.35f,0);
        for(int i=0;i<200;++i)CHECK(c.update(p,end,d*pi/2,.008f,&v,&start,false,FastRecovery));
        CHECK(d*c.world_cmd.y<0);
        v.y=0;
        for(int i=0;i<300;++i)CHECK(c.update(p,end,d*pi/2,.008f,&v,&start,false,FastRecovery));
        CHECK(d*c.world_cmd.y>.25f);
    }
    // On the first leg the same near-point controller must still start
    // braking even before the centre, a stationary airframe needs pull-in.
    for(int fast=0;fast<2;++fast) {
        Mission n;in.position=Vec3(0,0,1);CHECK(n.start(in));n.update(in,.008f);
        in.position=Vec3(4.90f,0,1);in.velocity.x=fast?.278f:0;
        for(int i=0;i<100;++i)n.update(in,.008f);
        CHECK((fast?n.control.world_cmd.x<0:n.control.world_cmd.x>0));
    }
}
static void missionFaults() {
    Mission m;MissionInput in;in.valid_xy=in.valid_z=true;in.position=Vec3(0,0,.477f);
    CHECK(m.start(in));m.state=Dwell;m.target=in.position;
    for(unsigned i=0;i<150;++i)m.update(in,.008f);
    CHECK(m.stable_sec>1);
    // The 25 cm radius includes its boundary. A speed excursion still
    // restarts dwell, even if the vehicle remains inside the circle.
    in.position.x=.25f;m.update(in,.008f);
    CHECK(m.state==Dwell&&m.stable_sec>1);
    in.velocity.y=.119f;m.update(in,.008f);
    CHECK(m.stable_sec>1);
    in.velocity.y=.12f;m.update(in,.008f);
    CHECK(m.state==Dwell&&m.stable_sec==0);
    in.velocity.y=0;
    in.position.x=.251f;m.update(in,.008f);
    CHECK(m.state==Dwell&&m.stable_sec==0&&m.control.world_cmd.x<0);
    in.position.x=.51f;m.update(in,.008f);
    CHECK(m.state==Fault&&m.reason==Envelope);
    m.stop();in.position.x=0;CHECK(m.start(in));
    {
        Mission leg;MissionInput pos;pos.valid_xy=pos.valid_z=true;
        pos.position=Vec3(0,0,1);CHECK(leg.start(pos));leg.update(pos,.008f);
        pos.position=Vec3(5,.251f,1);
        for(int i=0;i<70;++i)leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.stable_sec==0);
        pos.position.y=.25f;
        for(int i=0;i<70;++i)leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.completed==0);
        pos.position=Vec3(4.82f,.20f,1);
        leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.stable_sec==0);
        pos.position=Vec3(4.85f,.18f,1);
        for(int i=0;i<249;++i)leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.completed==0&&leg.target.x==5&&leg.target.y==0);
        CHECK(leg.control.world_cmd.x>0&&leg.control.world_cmd.y<0);
        leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.completed==1&&leg.index==1);
        leg.update(pos,.008f);CHECK(leg.state==Track);
    }
    {
        Mission leg;MissionPlan plan;
        plan.arrival_radius=.2f;plan.arrival_speed=.07f;plan.dwell_sec=.8f;
        CHECK(leg.configure(plan));
        MissionInput pos;pos.valid_xy=pos.valid_z=true;pos.position=Vec3(0,0,1);
        CHECK(leg.start(pos));leg.update(pos,.008f);
        pos.position=Vec3(5,.21f,1);
        for(int i=0;i<80;++i)leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.stable_sec==0);
        pos.position.y=.2f;pos.velocity=Vec3(.06f,.05f,0);
        for(int i=0;i<80;++i)leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.stable_sec==0);
        pos.velocity=Vec3(.07f,0,0);
        for(int i=0;i<80;++i)leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.stable_sec==0);
        pos.velocity=Vec3(.069f,0,0);
        for(int i=0;i<120;++i)leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.stable_sec>.4f);
        pos.position.y=.21f;leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.stable_sec==0&&leg.control.world_cmd.y<0);
        pos.position.y=0;
        for(int i=0;i<99;++i)leg.update(pos,.008f);
        CHECK(leg.state==Dwell&&leg.completed==0);
        for(int i=0;i<2;++i)leg.update(pos,.008f);
        CHECK(leg.state==Track&&leg.index==1);
    }
    {
        // Full approach from cruise. Neither the speed curve nor the
        // destination should change when the acceptance radius changes.
        Mission a,b;MissionPlan narrow;narrow.arrival_radius=.08f;
        CHECK(b.configure(narrow));
        MissionInput pos;pos.valid_xy=pos.valid_z=true;pos.position=Vec3(0,0,1);
        CHECK(a.start(pos)&&b.start(pos));
        pos.velocity.x=.4f;
        for(int i=0;i<=1250;++i) {
            pos.position.x=i*.004f;
            a.update(pos,.01f);b.update(pos,.01f);
            CHECK(a.state==Track&&b.state==Track&&a.target.x==5&&b.target.x==5);
            CHECK(near(a.control.world_cmd.x,b.control.world_cmd.x));
            if(i==1000)CHECK(near(a.control.world_cmd.x,.4f));
            if(i==1050)CHECK(a.control.world_cmd.x>.30f&&a.control.world_cmd.x<.39f);
            if(i==1150)CHECK(a.control.world_cmd.x>0&&a.control.world_cmd.x<.23f);
            if(i==1225)CHECK(a.control.world_cmd.x<0);
        }
    }
    in.position.x=0;in.manual=true;m.update(in,.008f);CHECK(m.state==Idle&&m.reason==Manual);
    in.manual=false;CHECK(m.start(in));in.valid_xy=false;m.update(in,.008f);CHECK(m.state==Hold);
    in.valid_xy=true;for(unsigned i=0;i<40;++i)m.update(in,.008f);CHECK(m.state==Land);
    m.stop();CHECK(m.start(in));in.estop=true;m.update(in,.008f);CHECK(m.stop_mot&&m.state==Idle);
    in.estop=false;CHECK(m.start(in));in.position.x=7;m.update(in,.008f);CHECK(m.state==Fault&&m.reason==Envelope);
    m.stop();in.position.x=0;CHECK(m.start(in));
    for(unsigned n=0;n<180;++n)m.update(in,.008f);
    CHECK(m.state==Takeoff);
    in.position.x=-.41f;in.position.y=-.22f;m.update(in,.008f);
    CHECK(m.state==Takeoff&&m.reason==NoFault&&m.control.body_cmd.x>0&&m.control.body_cmd.y>0);
    in.position.y=0;
    m.stop();in.position.x=0;CHECK(m.start(in));m.state=Track;
    in.position=Vec3(5,2,.477f);in.low_bat=true;m.update(in,.008f);
    CHECK(m.state==Land&&m.reason==LowBattery&&m.target.x==5&&m.target.y==2);
    CHECK(m.control.body_cmd.x==0&&m.control.body_cmd.y==0);
    in.position.y-=.25f;
    for(unsigned i=0;i<20;++i)m.update(in,.008f);
    CHECK(m.control.body_cmd.x==0&&m.control.body_cmd.y==0&&m.control.body_cmd.z<0);
    in.valid_z=false;m.update(in,.008f);CHECK(m.reason==VerticalLost);CHECK(m.control.body_cmd.norm()==0);
    m.stop();in.valid_z=true;in.low_bat=false;in.position.z=.02f;
    in.clearance_above_floor=true;CHECK(m.land(in));
    for(unsigned i=0;i<80;++i)m.update(in,.008f);
    CHECK(m.active()&&!m.stop_mot);
    in.clearance_above_floor=false;
    for(unsigned i=0;i<80;++i)m.update(in,.008f);
    CHECK(m.state==Done&&m.stop_mot);
    in.ground_start=true;in.position=Vec3(0,0,.07f);CHECK(m.start(in));
    in.position.y=.20f;in.position.z=.11f;
    for(unsigned i=0;i<30;++i)m.update(in,.008f,false);
    CHECK(m.state==Takeoff&&m.control.body_cmd.y==0&&m.control.body_cmd.z>0);
    in.position.z=.151f;
    m.update(in,.008f,false);
    CHECK(m.state==Takeoff&&m.stable_sec==0&&m.control.body_cmd.y==0);
    in.valid_xy=false;
    for(unsigned i=0;i<410;++i)m.update(in,.008f,true);
    CHECK(m.state==Takeoff&&!m.acquired&&m.stable_sec==0&&m.control.body_cmd.y<0&&m.control.body_cmd.z>0);
    in.valid_xy=true;
    m.update(in,.008f,false);
    in.position.z=.22f;
    m.update(in,.008f);CHECK(m.control.body_cmd.y<0&&m.control.body_cmd.y>-.003f);
    for(unsigned i=0;i<70;++i)m.update(in,.008f);
    CHECK(m.control.body_cmd.y<-.1f&&m.control.body_cmd.z>0);
    CHECK(near(m.control.body_cmd.norm(),.4f));
    m.update(in,.008f,false);
    CHECK(m.state==Takeoff&&m.control.body_cmd.y==0&&m.control.body_cmd.z>0);
    // COM7 104451Z: within climb tolerance, but 35 cm off the pad.
    in.position=Vec3(-.185f,.296f,.931f);
    in.velocity=Vec3(.047f,0,.12f);
    in.valid_xy=false;m.update(in,.008f);
    CHECK(m.stable_sec==0&&m.state==Takeoff);
    in.valid_xy=true;
    m.update(in,.008f,false);
    CHECK(m.state==Takeoff);
    m.update(in,.008f);
    CHECK(m.state==Track&&m.index==0&&m.completed==0&&m.target.x==5&&m.target.y==0);
    CHECK(m.control.body_cmd.x>0&&m.control.body_cmd.y<0&&m.control.body_cmd.norm()<=.40001f);
    // A larger backwards drift and a stale reverse command must not
    // send us back to the pad or immediately trip the first corridor.
    m.stop();in.position=Vec3(0,0,.04f);CHECK(m.start(in));
    in.position=Vec3(.2f,.1f,.88f);in.velocity=Vec3(-.22f,.08f,.2f);
    for(int i=0;i<50;++i)m.update(in,.008f);
    CHECK(m.state==Takeoff&&m.control.body_cmd.x<0);
    in.position=Vec3(-.38f,.32f,.96f);m.update(in,.008f);
    CHECK(m.state==Track&&m.control.body_cmd.x>0&&m.target.x==5&&m.target.y==0);
    m.update(in,.008f);CHECK(m.state==Track&&m.reason==NoFault);
    m.update(in,.008f,false);CHECK(m.state==Hold&&m.control.body_cmd.y==0);
    m.update(in,.008f,true);
    CHECK(m.state==Track&&m.reason==NoFault&&m.control.body_cmd.x>0);
    in.position.y+=.65f;m.update(in,.008f);
    CHECK(m.state==Fault&&m.reason==Envelope);
    m.stop();in.position=Vec3(0,0,1);CHECK(m.start(in));m.update(in,.008f);
    CHECK(m.state==Track);
    in.valid_xy=false;
    for(int i=0;i<80;++i){in.flow_streak=i;m.update(in,.008f);}
    CHECK(m.state==Hold&&m.control.body_cmd.norm()==0);
    in.flow_streak=0;m.update(in,.008f);CHECK(m.state==Land);
    in.valid_xy=true;m.update(in,.008f);CHECK(m.state==Land&&m.control.body_cmd.z<0);
    in.velocity=Vec3();
    for(int initially_valid=0;initially_valid<2;++initially_valid) {
        CHECK(m.land(in,initially_valid));
        in.position.x+=.2f;
        m.update(in,.008f);
        CHECK((m.control.body_cmd.x<0)==initially_valid);
        m.update(in,.008f,false);
        m.update(in,.008f,true);
        CHECK(m.state==Land&&m.control.body_cmd.x==0&&m.control.body_cmd.z<0);
    }
    MissionPlan bad;bad.count=17;CHECK(!bad.valid());bad=MissionPlan();bad.waypoint[1]=bad.waypoint[0];CHECK(!bad.valid());
}
static void tilt_memory() {
    Attitude a;
    // A residual of -0.55 deg/s along gravity must not turn into yaw.
    a.corr = Vec3(0,0,-.0096f);
    for (int i=0;i<1000;++i) CHECK(a.update(Vec3(0,0,1),Vec3(0,0,.0005f),.004f));
    CHECK(fabsf(a.q.euler().z-.002f)<.00001f);

    // Learn a small tilt error, then lose gravity through a full roll.
    a.reset(Vec3(0,0,1));
    for (int i=0;i<125;++i) CHECK(a.update(Vec3(0,.05f,.999f),Vec3(),.004f));
    float prev=a.corr.norm();
    CHECK(prev>.001f);
    for (int i=0;i<1500;++i) CHECK(a.update(Vec3(),Vec3(i<500?pi:0,0,0),.004f));
    CHECK(a.corr.norm()<.051f*prev);
    for (int i=0;i<4000;++i) CHECK(a.update(Vec3(0,0,1),Vec3(),.004f));
    CHECK(fabsf(a.q.euler().x)<.001f);
}

static void test_baro_weight() {
    g9::Navigation nav;
    CHECK(nav.barometer(0,32));
    CHECK(nav.barometer(.8f,128));
    CHECK(nav.height.position>0 && nav.height.position<.03f);
    CHECK(nav.range(.34f,1,160,g9::RangeVar,true));
    CHECK(nav.barometer(1.12f,224));
    CHECK(fabsf(nav.height.position-.34f)<.0002f);
    CHECK(!nav.valid_z(425));
    nav.reset();
    CHECK(nav.range(.18f,.8f,10)); // 14.4 cm vertically: a slant is not clearance
    CHECK(nav.flow_alt(.25f)==0);
    CHECK(nav.range(.20f,.8f,50));
    CHECK(nav.flow_alt(.16f)==.16f);
    nav.reset();
    CHECK(nav.barometer(3.5f,10));
    nav.pressure_mode(true,3.5f);
    CHECK(nav.barometer(3.5f,106));
    CHECK(!nav.barometer(-3.f,115));
    CHECK(nav.range(1.2f,1,120) && nav.range(.35f,1,160));
    CHECK(nav.flow_alt(nav.height.position)==.35f && nav.height.position==0 && nav.height.velocity==0);
    CHECK(nav.range(.35f,1,240) && nav.range(.35f,1,320));
    CHECK(!nav.range(1.2f,1,360) && nav.tof_ms==320);
    CHECK(nav.barometer(3.6f,390) && nav.height.position>0);
    CHECK(nav.range(1.2f,1,400) && nav.height.position<.1f);
    nav.height.reset(-32.7f,-10.8f);
    nav.pressure_mode(false,0);
    CHECK(nav.height.position==0 && nav.height.velocity==0 && !nav.hasTof);
    CHECK(nav.barometer(0,700));
    nav.pressure_mode(true,0);
    CHECK(!nav.barometer(-.45f,796) && !nav.barometer(-2.46f,892));
    CHECK(!nav.valid_z(901) && !nav.range(.103f,1,920));
    CHECK(!nav.range(.85f,1,960,RangeVar,true));
    CHECK(!nav.valid_z(960) && nav.baro_ms==700);
    nav.height.reset(.04f,.18f);
    CHECK(nav.range(.103f,1,1000,RangeVar,true) && nav.valid_z(1000));
    CHECK(nav.height.position==.04f && nav.height.velocity==.18f);
    CHECK(!nav.range(.8f,1,1040) && nav.tof_ms==1000);
    nav.reset();
    CHECK(nav.range(1.0f,1,100) && nav.barometer(0,1000));
    nav.pressure_mode(true,0);
    CHECK(!nav.hasTof && nav.range(.103f,1,1300,RangeVar,true));
}

int main() {
    tilt_memory();
    test_baro_weight();
    missionGuidance();
    legHeadings();
    waypointRecovery();
    reference();controls();estimation();missionFlight(0,false);missionFlight(pi/2,false);missionFlight(-pi*.7f,true);missionFaults();
    printf("PASS %u checks. Static object sizes: Attitude=%lu Navigation=%lu Mission=%lu bytes (host ABI).\n",checks,
        (unsigned long)sizeof(Attitude),(unsigned long)sizeof(Navigation),(unsigned long)sizeof(Mission));return 0;
}
