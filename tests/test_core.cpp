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
        CHECK(Vec3(c.world_cmd.x,c.world_cmd.y,0).norm()<=.20001f);
        CHECK(Vec3(c.world_cmd.x-last.x,c.world_cmd.y-last.y,0).norm()<=.002401f);
        CHECK(near(c.body_cmd.x,c.world_cmd.y));CHECK(near(c.body_cmd.y,-c.world_cmd.x));
        last=c.world_cmd;
    }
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
        in.velocity=in.velocity+(world-in.velocity)*(.008f/.25f);
        in.position=in.position+in.velocity*.008f;
        if(in.position.z<=.04f) {in.position.z=.04f;in.velocity.z=0;}
    }
    CHECK(m.state==Done);CHECK(m.stop_mot);CHECK(m.completed==m.plan.count);
    CHECK(Vec3(in.position.x-2,in.position.y+1,0).norm()<.15f);
    CHECK((seen&(1U<<Return))!=0);
    printf("%s mission, yaw %.0f deg: %.2f s, %u dwell nodes, landed and stopped\n",triangle?"triangle":"5 x 4 m rectangle",yaw*180/pi,m.total_sec,m.completed);
}
static void missionFaults() {
    Mission m;MissionInput in;in.valid_xy=in.valid_z=true;in.position=Vec3(0,0,.477f);
    CHECK(m.start(in));m.state=Dwell;m.target=in.position;
    for(unsigned i=0;i<150;++i)m.update(in,.008f);
    CHECK(m.stable_sec>1);in.position.x=.2f;m.update(in,.008f);CHECK(m.stable_sec==0);
    in.position.x=0;in.manual=true;m.update(in,.008f);CHECK(m.state==Idle&&m.reason==Manual);
    in.manual=false;CHECK(m.start(in));in.valid_xy=false;m.update(in,.008f);CHECK(m.state==Hold);
    in.valid_xy=true;for(unsigned i=0;i<40;++i)m.update(in,.008f);CHECK(m.state==Land);
    m.stop();CHECK(m.start(in));in.estop=true;m.update(in,.008f);CHECK(m.stop_mot&&m.state==Idle);
    in.estop=false;CHECK(m.start(in));in.position.x=7;m.update(in,.008f);CHECK(m.state==Fault&&m.reason==Envelope);
    m.stop();in.position.x=0;CHECK(m.start(in));
    for(unsigned n=0;n<180;++n)m.update(in,.008f);
    CHECK(m.state==Takeoff);
    in.position.x=.41f;m.update(in,.008f);CHECK(m.state==Fault&&m.reason==Envelope);
    m.stop();in.position.x=0;CHECK(m.start(in));m.state=Track;
    in.position=Vec3(5,2,.477f);in.low_bat=true;m.update(in,.008f);
    CHECK(m.state==Land&&m.reason==LowBattery&&m.target.x==5&&m.target.y==2);
    CHECK(m.control.body_cmd.x==0&&m.control.body_cmd.y==0);
    in.valid_z=false;m.update(in,.008f);CHECK(m.reason==VerticalLost);CHECK(m.control.body_cmd.norm()==0);
    m.stop();in.valid_z=true;in.low_bat=false;in.position.z=.02f;
    in.clearance_above_floor=true;CHECK(m.land(in));
    for(unsigned i=0;i<80;++i)m.update(in,.008f);
    CHECK(m.active()&&!m.stop_mot);
    in.clearance_above_floor=false;
    for(unsigned i=0;i<80;++i)m.update(in,.008f);
    CHECK(m.state==Done&&m.stop_mot);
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
    reference();controls();estimation();missionFlight(0,false);missionFlight(pi/2,false);missionFlight(-pi*.7f,true);missionFaults();
    printf("PASS %u checks. Static object sizes: Attitude=%lu Navigation=%lu Mission=%lu bytes (host ABI).\n",checks,
        (unsigned long)sizeof(Attitude),(unsigned long)sizeof(Navigation),(unsigned long)sizeof(Mission));return 0;
}
