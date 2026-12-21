#include "FlightLink.h"
#include "FlightCore.h"
#include "Core/Service.hpp"
#include "Core/NavigationWorker.hpp"
#include "../sim/nav_trace.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
using namespace g9;
using namespace g9::wire;
typedef NavigationWorker W;
static unsigned checks,commands,stops;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL deferred external %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static uint8_t Flight_ProtocolCommand(uint8_t command,uint16_t){
    ++commands;if(command==Stop){++stops;FC_StopMission();}return Ok;
}
static uint8_t Flight_ProtocolTelemetry(uint8_t group,uint8_t* p,uint8_t* length,uint32_t* sample){
    if(group!=StatusGroup && group!=FlightGroup)return 0;*length=1;p[0]=73;*sample=100;return 1;
}
static Frame request(uint8_t type,uint16_t sequence,uint32_t sample=100,uint16_t session=42){
    Frame q;q.type=type;q.sequence=sequence;q.time_ms=sample;q.session=session;return q;
}
static Frame observation(uint16_t sequence,uint32_t sample=100,uint16_t session=42){
    Frame q=request(ExternalPosition,sequence,sample,session);q.length=18;
    put32(q.payload,10);put32(q.payload+4,20);put16(q.payload+8,477);put16(q.payload+10,9000);
    put16(q.payload+12,20);put16(q.payload+14,900);q.payload[16]=3;return q;
}
static Frame process(const Frame& q,uint32_t now=100,bool stopped=true){
    uint8_t bytes[32],response[32];CHECK(encode(q,bytes));CHECK(FL_Process(bytes,response,now,stopped?1:0));
    Frame r;CHECK(decode(response,r));return r;
}
static void initialize(uint32_t now=100,uint16_t session=42){
    FC_Init();
    FL_Bind(Flight_ProtocolCommand, Flight_ProtocolTelemetry);
    FL_Init();commands=stops=0;Frame r=process(request(Hello,0,now,session),now);
    CHECK(r.payload[0]==Ok&&FL_Session()==session&&!FL_ExternalBusy());
}
static unsigned begin(const Frame& q,FL_ExternalJob_t& job,Frame& reply,uint32_t now=100){
    uint8_t bytes[32],response[32];std::memset(response,0xa5,sizeof(response));CHECK(encode(q,bytes));
    unsigned status=FL_BeginExternal(bytes,response,&job,now);
    if(status==FL_EXTERNAL_REPLY){CHECK(decode(response,reply));CHECK(reply.type==ExternalPosition);}
    else for(unsigned i=0;i<32;++i)CHECK(response[i]==0xa5);
    return status;
}
static Frame complete(uint32_t token,bool accepted,uint32_t now){
    uint8_t bytes[32];CHECK(FL_CompleteExternal(token,accepted?1:0,bytes,now));Frame r;CHECK(decode(bytes,r));return r;
}
static void binding() {
    Frame poll = request(Poll, 1), cmd = request(Command, 2);
    poll.length = cmd.length = 1;
    poll.payload[0] = StatusGroup;
    cmd.payload[0] = Stop;

    FL_Bind(0, 0);
    FL_Init();
    CHECK(process(request(Hello, 0)).payload[0] == Ok);
    CHECK(process(poll).payload[0] == Invalid);
    CHECK(process(cmd).payload[0] == Denied);

    initialize();
    FL_Init();
    CHECK(process(request(Hello, 0)).payload[0] == Ok);
    CHECK(process(poll).payload[0] == 73);
    CHECK(process(cmd).payload[0] == Ok && stops == 1);

    FL_Bind(0, 0);
    ++cmd.sequence;
    CHECK(process(poll).payload[0] == Invalid);
    CHECK(process(cmd).payload[0] == Denied && stops == 1);
}

static void lifecycle(){
    initialize();Frame q=observation(12),r;FL_ExternalJob_t job;
    CHECK(begin(q,job,r)==FL_EXTERNAL_EXECUTE&&FL_ExternalBusy());uint32_t token=job.token;
    CHECK(token&&job.sample_ms==100&&job.received_ms==100&&job.heading==1);
    CHECK(fabsf(job.x-.01f)<1e-7f&&fabsf(job.y-.02f)<1e-7f&&fabsf(job.height-.477f)<1e-7f);
    CHECK(fabsf(job.variance-.0004f)<1e-9f&&fabsf(job.yaw-pi/2)<1e-6f);
    job.token=0x12345678;CHECK(begin(q,job,r,104)==FL_EXTERNAL_WAITING&&job.token==0x12345678);
    uint8_t bytes[32],response[32];CHECK(encode(q,bytes));CHECK(!FL_Process(bytes,response,104,1));
    Frame conflict=q;conflict.payload[0]^=1;CHECK(begin(conflict,job,r,104)==FL_EXTERNAL_REPLY&&r.payload[0]==Conflict);
    Frame newer=observation(13);CHECK(begin(newer,job,r,104)==FL_EXTERNAL_REPLY&&r.payload[0]==Busy);
    Frame foreign=observation(13,100,43);CHECK(begin(foreign,job,r,104)==FL_EXTERNAL_REPLY&&r.payload[0]==BadSession);
    Frame hello=request(Hello,0,104,43);CHECK(process(hello,104).payload[0]==Busy&&FL_Session()==42);
    CHECK(process(request(Hello,0,104),104).payload[0]==Ok&&FL_ExternalBusy());
    Frame poll=request(Poll,900,104,43);poll.length=1;poll.payload[0]=StatusGroup;
    CHECK(process(poll,104).kind==Telemetry&&FL_ExternalBusy());
    Frame arm=request(Command,100,104);arm.length=1;arm.payload[0]=Arm;
    CHECK(process(arm,104).payload[0]==Busy&&commands==0);
    Frame stop=request(Command,90,104);stop.length=1;stop.payload[0]=Stop;
    CHECK(process(stop,104,false).payload[0]==Ok&&stops==1&&FL_ExternalBusy());
    CHECK(process(stop,105,false).payload[0]==Ok&&stops==1);
    CHECK(!FL_CompleteExternal(token+1,1,response,106));CHECK(!FL_CompleteExternal(token,2,response,106));
    CHECK(FL_ExternalBusy());r=complete(token,true,108);
    CHECK(r.payload[0]==Ok&&r.sequence==12&&r.session==42&&r.time_ms==108&&!FL_ExternalBusy());
    CHECK(!FL_CompleteExternal(token,1,response,109)); // duplicate completion cannot publish twice
    Frame cached;CHECK(begin(q,job,cached,1000)==FL_EXTERNAL_REPLY);
    uint8_t before[32],after[32];CHECK(encode(r,before)&&encode(cached,after));CHECK(std::memcmp(before,after,32)==0);
    CHECK(process(arm,110).payload[0]==Ok&&commands==2); // Busy was not put into the mutation cache
    CHECK(begin(conflict,job,r,110)==FL_EXTERNAL_REPLY&&r.payload[0]==Conflict);
    Frame older=observation(11);CHECK(begin(older,job,r,110)==FL_EXTERNAL_REPLY&&r.payload[0]==Stale);
    newer.time_ms=110;CHECK(begin(newer,job,r,110)==FL_EXTERNAL_EXECUTE);uint32_t second=job.token;
    CHECK(begin(q,job,r,112)==FL_EXTERNAL_REPLY&&r.payload[0]==Ok&&FL_ExternalBusy());
    CHECK(complete(second,false,112).payload[0]==Denied&&!FL_ExternalBusy());
    CHECK(begin(newer,job,r,112)==FL_EXTERNAL_EXECUTE&&job.token!=second); // rejected work remains retryable
    uint32_t cancelled=job.token;FL_Init();CHECK(!FL_CompleteExternal(cancelled,1,response,112));
    CHECK(process(request(Hello,0,112),112).payload[0]==Ok);
    CHECK(begin(newer,job,r,112)==FL_EXTERNAL_EXECUTE&&job.token!=cancelled);
    CHECK(!FL_CompleteExternal(cancelled,1,response,112)&&FL_ExternalBusy());
    CHECK(complete(job.token,true,112).payload[0]==Ok);
}
static void boundaries(){
    initialize(0xfffffff0U);FL_ExternalJob_t job;Frame r,q=observation(65535,0xfffffff0U);
    CHECK(begin(q,job,r,0x10U)==FL_EXTERNAL_EXECUTE);CHECK(complete(job.token,true,0x12U).payload[0]==Ok);
    q=observation(0,0x10U);CHECK(begin(q,job,r,0x14U)==FL_EXTERNAL_EXECUTE);CHECK(complete(job.token,true,0x15U).payload[0]==Ok);
    q=observation(1,0);CHECK(begin(q,job,r,100)==FL_EXTERNAL_EXECUTE);CHECK(complete(job.token,false,100).payload[0]==Denied);
    CHECK(begin(q,job,r,101)==FL_EXTERNAL_REPLY&&r.payload[0]==Stale);
    q.time_ms=102;CHECK(begin(q,job,r,101)==FL_EXTERNAL_REPLY&&r.payload[0]==Stale);
    for(unsigned variant=0;variant<9;++variant){
        q=observation(1,100);
        switch(variant){
        case 0:q.length=17;break;case 1:q.payload[17]=1;break;case 2:q.payload[16]=4;break;
        case 3:q.payload[16]=2;break;case 4:put16(q.payload+14,599);break;case 5:put16(q.payload+14,1001);break;
        case 6:put16(q.payload+12,9);break;case 7:put16(q.payload+12,1001);break;default:q.session=0;break;
        }
        unsigned admission=begin(q,job,r,100);
        CHECK(admission==(variant==8?FL_EXTERNAL_IGNORED:FL_EXTERNAL_REPLY));
        if(variant!=8)CHECK(r.payload[0]==Invalid);CHECK(!FL_ExternalBusy());
    }
    uint8_t bytes[32],reply[32];q=observation(1);CHECK(encode(q,bytes));bytes[15]^=128;
    CHECK(FL_BeginExternal(bytes,reply,&job,100)==FL_EXTERNAL_IGNORED&&!FL_ExternalBusy());
    CHECK(encode(q,bytes));CHECK(FL_BeginExternal(bytes,reply,0,100)==FL_EXTERNAL_IGNORED&&!FL_ExternalBusy());
    q=request(Poll,1);CHECK(begin(q,job,r)==FL_EXTERNAL_IGNORED);
}
static W::Frame input(uint32_t now){
    W::Frame f;f.time=now;f.range_ms=now-4;f.slant=.477f;f.flags=W::Range|W::Flow;
    f.optical.quality=100;f.optical.observation=63;f.optical.shutter=100;f.optical.dt=.008f;return f;
}
static void compute(W& w){unsigned n=0;while(w.phase()!=W::Ready){w.step();CHECK(++n<=6);}}
static W::Publication read_pub(W& w,uint32_t now){W::Publication p;w.read_pub(now,p);return p;}
struct Preemption {W* worker;uint32_t token;unsigned action,calls;};
static void duringFuse(void* opaque,unsigned kind,const void*,const void*,unsigned,unsigned,const G9_NavTraceInfo*){
    Preemption& irq=*static_cast<Preemption*>(opaque);if(kind!=G9_TRACE_FUSE_BEFORE||irq.calls)return;++irq.calls;
    Frame q=request(Command,1,256);q.length=1;q.payload[0]=Stop;
    CHECK(process(q,256,false).payload[0]==Ok&&stops==1&&FL_ExternalBusy());
    CHECK(!read_pub(*irq.worker,256).ext_token); // no early external ACK
    if(irq.action==1){W::Config c;CHECK(irq.worker->req_reset(c));}
    if(irq.action==2)CHECK(!irq.worker->check_age(273));
}
// Join the actual wire Service/FlightLink and worker publication interfaces.
// This harness is explicitly not actual main scheduling or hardware timing.
static void publication_transaction(unsigned action){
    initialize(8);W w;
    for(uint32_t t=8;t<256;t+=8){CHECK(w.submit(input(t),t)&&w.begin(t));compute(w);CHECK(w.finish(t));}
    Frame q=observation(1,216),r;q.payload[16]=1;FL_ExternalJob_t job;
    CHECK(begin(q,job,r,256)==FL_EXTERNAL_EXECUTE);W::Frame f=input(256);f.flags|=W::External;
    f.ext_pos=Vec3(job.x,job.y,job.height);f.ext_var=job.variance;f.ext_ms=job.sample_ms;f.ext_token=job.token;
    CHECK(w.submit(f,256)&&w.begin(256));Preemption irq={&w,job.token,action,0};
    G9_HostSetNavTrace(duringFuse,&irq);compute(w);G9_HostSetNavTrace(0,0);CHECK(irq.calls==1&&FL_ExternalBusy());
    uint32_t now=action==2?273U:259U;bool committed=w.finish(now);W::Publication p=read_pub(w,now);
    bool accepted=committed&&p.ext_token==job.token&&p.ext_res;
    r=complete(job.token,accepted,now);CHECK(r.payload[0]==(action==0?Ok:Denied));CHECK(!FL_ExternalBusy());
    if(action==0){
        CHECK(p.ext_ok==1);CHECK(begin(q,job,r,1000)==FL_EXTERNAL_REPLY&&r.payload[0]==Ok);
        CHECK(read_pub(w,now).ext_ok==1);
    }else{
        CHECK(!committed&&!p.present);CHECK(begin(q,job,r,1000)==FL_EXTERNAL_REPLY&&r.payload[0]==Stale);
        CHECK(process(request(Hello,0,now,43),now).payload[0]==Ok&&FL_Session()==43);
    }
}
static void transition_delivery() {
    initialize();
    Frame q=request(Subscribe,1);
    q.length=2;
    q.payload[0]=0;
    q.payload[1]=20;
    CHECK(process(q).payload[0]==Ok);
    FL_FlightChanged();
    FL_FlightChanged();
    CHECK(!FL_StreamTick(119) && !FL_StreamTake(0));
    CHECK(!FL_StreamTick(120) && FL_StreamTake(0));
    uint8_t packet[32];
    FL_StreamEncode(packet);
    Frame r;
    CHECK(decode(packet,r) && r.type==FlightGroup && r.sequence==1);
    CHECK(!FL_StreamTick(140) && FL_StreamTake(0));
    FL_StreamEncode(packet);
    CHECK(decode(packet,r) && r.type==StatusGroup && r.sequence==2);
}

int main(){
    transition_delivery();
    binding();
    lifecycle();boundaries();for(unsigned action=0;action<3;++action)publication_transaction(action);
    std::printf("PASS %u deferred external checks; Service=%u C job=%u bytes\n",checks,unsigned(sizeof(Service)),unsigned(sizeof(FL_ExternalJob_t)));return 0;
}
