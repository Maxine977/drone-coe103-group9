#include "Service.hpp"
#include "Config.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits>
using namespace g9;
using namespace g9::wire;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"FAIL service line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
struct Fake {
    unsigned commands,plans,sets,observations;
    Configuration config;
    MissionPlan plan;
    Fake():commands(0),plans(0),sets(0),observations(0){}
};
static ResultCode command(void *ctx,uint8_t c,uint16_t) {++((Fake*)ctx)->commands;return c==SaveParameters?Queued:Ok;}
static bool get(void *ctx,uint16_t i,bool,float& v){return ((Fake*)ctx)->config.get(i,v);}
static bool set(void *ctx,uint16_t i,float v){++((Fake*)ctx)->sets;return ((Fake*)ctx)->config.set(i,v);}
static bool plan(void *ctx,const MissionPlan& p){((Fake*)ctx)->plan=p;++((Fake*)ctx)->plans;return true;}
static bool read_plan(void *ctx,MissionPlan& p){p=((Fake*)ctx)->plan;return true;}
static bool external(void *ctx,const Vec3&,float,uint32_t,uint32_t,bool,float){++((Fake*)ctx)->observations;return true;}
static bool telemetry(void*,uint8_t type,Frame& f){if(type!=StatusGroup)return false;f.length=18;f.time_ms=80;return true;}
static Frame request(uint8_t type,uint16_t seq,uint32_t now=100) {Frame f;f.type=type;f.session=42;f.sequence=seq;f.time_ms=now;return f;}
static void configuration() {
    Configuration c;CHECK(c.valid());
    for(unsigned i=0;i<Configuration::Count;++i){CHECK(Configuration::index(Configuration::id(i))==int(i));ParameterInfo d;CHECK(Configuration::describe(Configuration::id(i),d));}
    CHECK(!c.set(1,std::numeric_limits<float>::quiet_NaN()));CHECK(!c.set(18,9));CHECK(!c.set(999,0));
    float gain=0;CHECK(c.get(114,gain)&&gain==.04f);CHECK(c.get(115,gain)&&gain==.005f);
    CHECK(!c.set(114,.05f)&&!c.set(115,.02f)&&!c.set(116,.002f));
    CHECK(c.set(67,.005f));CHECK(c.set(71,.005f));CHECK(c.set(75,.005f));CHECK(c.valid());
    uint8_t bytes[Configuration::EncodedSize];c.encode(bytes);
    // Loading an older saved PID profile caps horizontal gains while retaining
    // the rest of that profile, including its calibration values.
    uint32_t oldGain;float oldValue=.2f;memcpy(&oldGain,&oldValue,sizeof(oldGain));
    put32(bytes+Configuration::index(114)*4,oldGain);
    oldValue=.05f;memcpy(&oldGain,&oldValue,sizeof(oldGain));
    put32(bytes+Configuration::index(115)*4,oldGain);
    Configuration restored;CHECK(restored.decode(bytes));
    CHECK(restored.get(114,gain)&&gain==.04f);CHECK(restored.get(115,gain)&&gain==.01f);
    CHECK(restored.value[Configuration::index(67)]==.005f);
    put32(bytes,0x7fc00000);CHECK(!restored.decode(bytes));CHECK(restored.value[0]==.8f);
    CHECK(c.set(35,0));CHECK(!c.valid());
}
int main() {
    configuration();Fake app;ServiceHooks hooks={&app,31,command,get,set,plan,read_plan,external,telemetry};Service service;
    Frame q=request(Hello,0),r;CHECK(service.handle(q,r,hooks,100,true));CHECK(r.payload[0]==Ok);
    q=request(Command,1);q.length=1;q.payload[0]=Arm;CHECK(service.handle(q,r,hooks,100,true));CHECK(r.payload[0]==Ok&&app.commands==1);
    CHECK(service.handle(q,r,hooks,1000,false));CHECK(r.payload[0]==Ok&&app.commands==1);
    q.payload[0]=Stop;CHECK(service.handle(q,r,hooks,1000,false));CHECK(r.payload[0]==Conflict);
    q=request(Command,2,100);q.length=1;q.payload[0]=Arm;CHECK(service.handle(q,r,hooks,400,true));CHECK(r.payload[0]==Stale&&app.commands==1);
    q=request(Command,3);q.length=1;q.payload[0]=SaveParameters;CHECK(service.handle(q,r,hooks,100,true));CHECK(r.payload[0]==Queued);
    CHECK(service.complete(3,Ok,120));CHECK(service.handle(q,r,hooks,1000,true));CHECK(r.payload[0]==Ok&&app.commands==2);
    q=request(OperationStatus,3000);q.length=2;put16(q.payload,3);CHECK(service.handle(q,r,hooks,1000,true));CHECK(r.payload[0]==Ok);
    MissionPlan p;p.count=3;p.waypoint[0]=Vec3(1,0,.477f);p.waypoint[1]=Vec3(1,1,.477f);p.waypoint[2]=Vec3(0,0,.477f);
    q=request(PlanBegin,4);q.length=14;Service::pack_head(p,q.payload);
    CHECK(service.handle(q,r,hooks,100,true));CHECK(r.payload[0]==Ok);
    for(uint8_t i=0;i<2;++i){q=request(PlanPoint,uint16_t(5+i));q.length=11;Service::pack_point(p,i,q.payload);CHECK(service.handle(q,r,hooks,110,true));CHECK(r.payload[0]==Ok);}
    q=request(PlanCommit,7);q.length=2;put16(q.payload,Service::plan_crc(p));CHECK(service.handle(q,r,hooks,110,true));CHECK(r.payload[0]==Incomplete&&app.plans==0);
    q=request(PlanPoint,8);q.length=11;Service::pack_point(p,2,q.payload);CHECK(service.handle(q,r,hooks,110,true));CHECK(r.payload[0]==Ok);
    q=request(PlanCommit,9);q.length=2;put16(q.payload,uint16_t(Service::plan_crc(p)^1));CHECK(service.handle(q,r,hooks,110,true));CHECK(r.payload[0]==Invalid&&app.plans==0);
    q=request(PlanCommit,10);q.length=2;put16(q.payload,Service::plan_crc(p));CHECK(service.handle(q,r,hooks,110,true));CHECK(r.payload[0]==Ok&&app.plans==1&&app.plan.count==3);
    CHECK(service.handle(q,r,hooks,4000,true));CHECK(r.payload[0]==Ok&&app.plans==1);
    q=request(PlanBegin,11);q.length=14;Service::pack_head(p,q.payload);CHECK(service.handle(q,r,hooks,100,false));CHECK(r.payload[0]==Denied);
    q=request(Poll,1);q.session=99;q.length=1;q.payload[0]=StatusGroup;CHECK(service.handle(q,r,hooks,100,false));CHECK(r.kind==Telemetry&&r.session==99&&r.time_ms==80);
    q=request(ReadPlan,1);q.length=1;q.payload[0]=0xff;CHECK(service.handle(q,r,hooks,100,true));CHECK(r.payload[0]==Ok&&r.length==17&&get16(r.payload+15)==Service::plan_crc(p));
    q=request(ExternalPosition,1);q.length=18;put16(q.payload+12,50);put16(q.payload+14,900);q.payload[16]=1;
    CHECK(service.handle(q,r,hooks,140,false));CHECK(r.payload[0]==Ok&&app.observations==1);
    CHECK(service.handle(q,r,hooks,150,false));CHECK(r.payload[0]==Ok&&app.observations==1);
    q.payload[0]=1;CHECK(service.handle(q,r,hooks,150,false));CHECK(r.payload[0]==Conflict);
    q.sequence=2;q.time_ms=10;CHECK(service.handle(q,r,hooks,200,false));CHECK(r.payload[0]==Stale&&app.observations==1);
    q=request(PlanBegin,12,1000);q.length=14;Service::pack_head(p,q.payload);CHECK(service.handle(q,r,hooks,1000,true));
    q=request(PlanPoint,13,7000);q.length=11;Service::pack_point(p,0,q.payload);CHECK(service.handle(q,r,hooks,7000,true));CHECK(r.payload[0]==Incomplete);
    printf("PASS service/configuration: %u checks; Service object %lu bytes\n",checks,(unsigned long)sizeof(Service));return 0;
}
