#include "Core/NavigationWorker.hpp"
#include "FlightCore.h"
#include "../sim/nav_trace.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstddef>
#include <limits>
using namespace g9;
typedef NavigationWorker W;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL worker %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static W::Publication read(W& w,uint32_t now){W::Publication p;w.read_pub(now,p);return p;}
static W::Status status(W& w){W::Status s;w.status(s);return s;}
static W::Frame frame(uint32_t t){
    W::Frame f;f.time=t;f.range_ms=t-4;f.slant=.477f;f.flags=W::Range|W::Flow;
    f.optical.quality=100;f.optical.observation=63;f.optical.shutter=100;f.optical.dt=.008f;
    return f;
}
static void compute(W& w){unsigned n=0;while(w.phase()!=W::Ready){w.step();CHECK(++n<=6);}}
static W::Publication run(W& w,const W::Frame& f,uint32_t finish){
    CHECK(w.submit(f,f.time));CHECK(w.begin(f.time));compute(w);CHECK(w.finish(finish));return read(w,finish);
}
// Independently exercise the existing public synchronous C ABI as the oracle.
// This is not a second copy of the worker estimator implementation.
static void synchronous_reference(unsigned delay,unsigned lag,uint32_t start,float yaw=0){
    W w;W::Config c;c.img_lag=uint16_t(delay);c.pos_lag=uint16_t(lag);c.require_confidence=true;CHECK(w.req_reset(c));
    FC_Init();CHECK(FC_SetParameter(21,1));CHECK(FC_SetParameter(22,float(delay)));CHECK(FC_SetParameter(23,float(lag)));
    CHECK(FC_ApplyParameters());FC_SeedAttitude(0,0,1,yaw);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));
    Quaternion q;q.seed(Vec3(0,0,1),yaw);q.integrate(Vec3(),.004f);
    for(unsigned k=1;k<=1600;++k){
        W::Frame f=frame(start+k*8U);f.flags=W::Flow;
        if(k%5==1)f.flags|=W::Range;
        if(k%8==0){f.flags|=W::Barometer;f.baro_ms=f.time-4;f.barometer=.01f*sinf(float(k)*.1f);}
        Vec3 raw(.0001f*sinf(float(k)*.02f),.0002f*cosf(float(k)*.013f),1+.0001f*sinf(float(k)*.03f));
        // The estimator uses inertial heading. Published launch-frame yaw
        // has already been wrapped and may differ by a rounding step.
        f.world_down=q.rotate(raw);f.yaw=q.euler().z;f.range_tilt=f.tilt=q.down_body().z;
        f.optical.dx=int16_t(int(k%3)-1);f.optical.dy=int16_t(int(k%5)-2);f.optical.motion=128;
        if(k%367==0)f.optical.quality=0;
        if(k%13==0&&k>20){
            f.flags|=W::External;f.ext_ms=f.time-40;f.ext_token=k;
            f.ext_pos=Vec3(.01f*sinf(float(k)*.1f),.01f*cosf(float(k)*.1f),.477f);
            if(k%39==0)f.ext_pos.y=10; // X can pass, Y must roll back XYZ
            if(k%65==0)f.ext_pos.z=20; // height rejects before XY changes
        }
        unsigned range=0,baro=0,ext=0;
        if(f.flags&W::Range)range=FC_Range(f.slant-FC_Parameter(17),f.range_ms);
        if(f.flags&W::Barometer)baro=FC_Barometer(f.barometer,f.baro_ms);
        unsigned prediction=FC_PredictAt(raw.x,raw.y,raw.z,f.time);
        if(f.flags&W::External)ext=FC_External(f.ext_pos.x,f.ext_pos.y,f.ext_pos.z,
                                            f.ext_var,f.ext_ms,f.time);
        unsigned flow=FC_Flow(f.optical.dx,f.optical.dy,f.optical.quality,f.optical.observation,f.optical.motion,
                             f.optical.shutter,.008f,0,0,0,f.time);
        FC_Refresh(f.time);FC_NavDiagnostics_t d;FC_NavigationDiagnostics(f.time,&d);
        W::Publication p=run(w,f,f.time+3);
        CHECK(p.present&&p.sequence==k&&p.time==f.time&&p.epoch==status(w).epoch);
        CHECK(p.pred_res==prediction&&p.range_res==range&&p.baro_res==baro&&p.ext_res==ext&&p.flow_res==flow);
        CHECK(p.position.x==FC_State.x&&p.position.y==FC_State.y&&p.position.z==FC_State.height);
        CHECK(p.velocity.x==FC_State.vx&&p.velocity.y==FC_State.vy&&p.velocity.z==FC_State.climb);
        Vec3 body=to_body(p.world_vel,f.yaw);
        CHECK(body.x==FC_State.flow_forward&&body.y==FC_State.flow_right);
        CHECK(p.pos_var==FC_State.position_variance&&p.vel_var==FC_State.velocity_variance);
        CHECK(p.valid_xy==FC_State.horizontal_valid&&p.valid_z==FC_State.vertical_valid);
        CHECK(p.rej_flow==FC_State.rejected_flow&&p.rej_range==FC_State.rejected_range&&p.rej_ext==FC_State.rejected_external);
        CHECK(p.flow_ok==d.accepted_flow&&p.ext_ok==d.accepted_external&&p.rej_queue==d.rejected_queue&&p.pend_flow==d.pending_flow);
        CHECK((p.has_flow?uint32_t(f.time-p.flow_ms):0xffffffffU)==FC_State.flow_age_ms);
        CHECK((p.has_range?uint32_t(f.time-p.range_ms):0xffffffffU)==FC_State.range_age_ms);
        CHECK((p.has_baro?uint32_t(f.time-p.baro_ms):0xffffffffU)==FC_State.baro_age_ms);
        CHECK(p.ext_token==((f.flags&W::External)?k:0));
    }
    CHECK(status(w).fault==W::NoFault&&status(w).published==1600);
    CHECK(read(w,start+1600U*8U+3U).flow_ok>0);
}
static void confidence_gaps(){
    W w;W::Config c;c.require_confidence=true;CHECK(w.req_reset(c));
    uint32_t t=0;W::Publication p;
    for(unsigned fault=0;fault<5;++fault){
        unsigned before=p.flow_ok;
        for(unsigned k=0;k<150;++k){
            t+=8;W::Frame good=frame(t);
            if(fault==3)good.optical.shutter=65520;
            p=run(w,good,t);
            if(k<126)CHECK(!p.valid_xy&&p.pend_flow==0&&p.flow_ok==before);
        }
        CHECK(p.valid_xy&&p.flow_ok>before&&p.pend_flow==13&&p.vel_var>0);
        before=p.flow_ok;
        t+=8;W::Frame bad=frame(t);
        if(fault==0)bad.flags=W::Range;
        if(fault==1)bad.optical.quality=0;
        if(fault==2)bad.opt_span=12;
        if(fault==3){bad.optical.shutter=65520;bad.optical.quality=84;}
        if(fault==4){t+=8;bad=frame(t);}
        p=run(w,bad,t);
        CHECK(!p.valid_xy&&p.pred_res&&p.valid_z&&p.pend_flow==0&&p.flow_ok==before);
    }
    // An isolated rejected innovation leaves younger queued exposures intact.
    DelayedHorizontal h;CHECK(h.configure(c.flow,0,c.acc_lim,100));h.require_confidence(true);
    for(t=8;t<=1200;t+=8){
        CHECK(h.predict(t,0,0,.477f,0,1,t,true));
        FlowSample s=frame(t).optical;
        if(t==1200){s.dx=16;s.motion=128;}
        h.observe(s,t,8);
    }
    CHECK(h.valid_xy(1200)&&h.pend_flow()==13);
    for(t=1208;t<=1304;t+=8){
        CHECK(h.predict(t,0,0,.477f,0,1,t,true));
        h.observe(frame(t).optical,t,8);
    }
    CHECK(h.valid_xy(1304)&&h.rej_innov==1&&h.pend_flow()==13&&h.flow_read_ms()==1192);
    unsigned before=h.accepted;
    CHECK(h.predict(1312,0,0,.477f,0,1,1312,true));
    h.observe(frame(1312).optical,1312,8);
    CHECK(h.valid_xy(1312)&&h.accepted==before+1&&h.flow_read_ms()==1208);
    CHECK(h.external(.01f,0,.01f,1296));
    // The 104 ms queue delay counts against the same 200 ms freshness limit.
    for(t=1320;t<=1520;t+=8){
        CHECK(h.predict(t,0,0,.477f,0,1,t,true));
        FlowSample bad=frame(t).optical;
        bad.dx=16;bad.motion=128;
        h.observe(bad,t,8);
        if(t>=1424)CHECK(h.flow_read_ms()==1312&&h.valid_xy(t)==(t-1312<=200));
    }
    CHECK(h.valid()&&h.rej_innov==14&&h.pend_flow()==0);
}
static void cancellation_at_every_phase(){
    for(unsigned phase=0;phase<=6;++phase){
        W w;W::Config c;W::Frame f=frame(8);f.flags|=W::External;f.ext_ms=8;f.ext_token=123;f.ext_pos=Vec3(0,0,.477f);
        CHECK(w.submit(f,8)&&w.begin(8));
        for(unsigned i=0;i<phase;++i)w.step();
        // Emulate an ISR Apply/reset while the foreground owns a partial job.
        CHECK(w.req_reset(c));CHECK(!read(w,8).present);CHECK(w.submit(frame(16),16));
        CHECK(!w.begin(16)); // second consumer cannot overwrite live working data
        compute(w);CHECK(!w.finish(16));CHECK(status(w).cancelled==1&&!read(w,16).present);
        CHECK(w.begin(16));compute(w);CHECK(w.finish(16));
        W::Publication p=read(w,16);CHECK(p.present&&p.time==16&&p.ext_token==0&&p.ext_ok==0);
        CHECK(p.flow_ok==0&&p.rej_ext==0&&p.range_res==1);
    }
}
static void snapshot_and_queue(){
    W w;W::Publication first=run(w,frame(8),8);W::Frame f=frame(16);
    f.flags|=W::External;f.ext_ms=16;f.ext_token=42;f.ext_pos=Vec3(0,0,.477f);
    CHECK(w.submit(f,16));f.ext_token=99;f.slant=3; // caller storage is not retained
    CHECK(w.begin(16));
    CHECK(!w.finish(16)); // incomplete compute cannot leak a partial result/ACK
    for(unsigned i=0;i<6;++i){
        w.step();W::Publication p=read(w,16);
        CHECK(std::memcmp(&p,&first,offsetof(W::Publication,pend_flow)+1)==0); // exclude tail padding
    }
    CHECK(w.submit(frame(24),24));CHECK(w.submit(frame(32),32));
    CHECK(w.finish(32));W::Publication p=read(w,32);
    CHECK(p.ext_token==42&&p.ext_res==1&&p.ext_ok==1&&p.time==16);
    CHECK(w.begin(32));compute(w);CHECK(w.finish(32));CHECK(read(w,32).time==24);
    CHECK(w.begin(32));compute(w);CHECK(w.finish(32));CHECK(read(w,32).time==32);
    CHECK(!w.begin(32)&&status(w).queued==0&&status(w).published==4);
    // Completed external results become visible only at finish, not at submit,
    // Position, Snapshot, or Ready. The protocol integration must retain this.
}
static void overflow_and_deadlines(){
    W w;CHECK(w.submit(frame(8),8)&&w.begin(8));
    CHECK(w.submit(frame(16),16)&&w.submit(frame(24),24));CHECK(!w.submit(frame(32),32));
    CHECK(status(w).fault==W::QueueOverflow&&status(w).queued==0&&status(w).overflows==1);
    compute(w);CHECK(!w.finish(32)&&!read(w,32).present);CHECK(!w.submit(frame(40),40));
    W::Config c;CHECK(w.req_reset(c));CHECK(run(w,frame(40),56).present); // inclusive 16ms
    CHECK(!read(w,57).valid_z&&read(w,57).time==40);CHECK(!w.check_age(57));
    CHECK(status(w).fault==W::Deadline&&status(w).deadlines==1&&!read(w,57).present);
    CHECK(w.req_reset(c));CHECK(w.submit(frame(64),64));CHECK(!w.begin(81));CHECK(status(w).deadlines==2);
    CHECK(w.req_reset(c));CHECK(w.submit(frame(88),88)&&w.begin(88));compute(w);CHECK(!w.finish(105));
    CHECK(status(w).deadlines==3&&!read(w,105).present);
    CHECK(w.req_reset(c));CHECK(w.submit(frame(112),112)&&w.begin(112));CHECK(!w.check_age(129));
    compute(w);CHECK(!w.finish(129));CHECK(status(w).deadlines==4);
    // A cancelled old job's time must not poison the new epoch's watchdog.
    CHECK(w.req_reset(c));CHECK(w.submit(frame(136),136)&&w.begin(136));CHECK(w.req_reset(c));
    CHECK(w.submit(frame(1000),1000)&&w.check_age(1000));compute(w);CHECK(!w.finish(1000));
    CHECK(w.begin(1000));compute(w);CHECK(w.finish(1000));CHECK(read(w,1000).valid_z);
}
static void validation_and_freshness(){
    W w;W::Config c;c.img_lag=201;CHECK(!w.req_reset(c)&&status(w).resets==0);
    c.img_lag=48;CHECK(w.req_reset(c));
    CHECK(!w.submit(frame(9),8));CHECK(!w.submit(frame(8),25));
    W::Frame f=frame(8);f.range_ms=9;CHECK(!w.submit(f,8));f=frame(8);f.flags=128;CHECK(!w.submit(f,8));
    CHECK(w.submit(frame(8),8));CHECK(!w.submit(frame(8),8)&&!w.submit(frame(7),8));
    CHECK(status(w).rej_input==6&&status(w).queued==1&&status(w).fault==W::NoFault);
    CHECK(w.begin(8));compute(w);CHECK(w.finish(8));
    for(unsigned t=16;t<=256;t+=8)run(w,frame(t),t);
    CHECK(read(w,256).valid_xy&&read(w,256).valid_z);
    for(unsigned t=264;t<=480;t+=8){f=frame(t);f.flags=0;run(w,f,t);}
    CHECK(!read(w,480).valid_xy&&!read(w,480).valid_z);CHECK(read(w,480).range_ms==252);
    // A bad acceleration invalidates horizontal history instead of inventing a
    // fresh prediction, and recovery still requires explicit estimator reset.
    f=frame(488);f.world_down.x=std::numeric_limits<float>::quiet_NaN();
    W::Publication p=run(w,f,488);CHECK(!p.pred_res&&!p.valid_xy&&!p.valid_z);
    p=run(w,frame(496),496);CHECK(!p.pred_res&&!p.valid_xy&&!p.valid_z);
    c= W::Config();CHECK(w.req_reset(c));CHECK(run(w,frame(504),504).pred_res);
    CHECK(w.submit(frame(512),512)&&w.begin(512));
    W::Status before=status(w);c.pos_lag=101;
    CHECK(!w.req_reset(c)&&status(w).epoch==before.epoch&&status(w).resets==before.resets);
    compute(w);CHECK(w.finish(512));CHECK(read(w,512).pred_res);
}
struct Interrupt {
    W* worker;unsigned kind,action,calls;
    W::Publication prior;
};
static void preempt(void* opaque,unsigned kind,const void* object,const void*,unsigned,unsigned,const G9_NavTraceInfo* info){
    Interrupt& irq=*static_cast<Interrupt*>(opaque);
    if(kind!=irq.kind||irq.calls)return;
    ++irq.calls;W& w=*irq.worker;unsigned char before[2768];
    CHECK(info->object_bytes==sizeof(before));std::memcpy(before,object,sizeof(before));
    W::Publication p=read(w,256);CHECK(p.sequence==irq.prior.sequence&&p.time==irq.prior.time);
    CHECK(p.ext_token==0); // current frame's token must remain private
    if(irq.action==0){
        W::Config c;c.img_lag=48;CHECK(w.req_reset(c));CHECK(w.submit(frame(264),264));
        CHECK(w.check_age(264)&&!read(w,264).present);
    }else if(irq.action==1){
        CHECK(w.submit(frame(264),264)&&w.submit(frame(272),272));CHECK(!w.submit(frame(280),280));
        CHECK(status(w).fault==W::QueueOverflow);
    }else{
        CHECK(!w.check_age(273)&&status(w).fault==W::Deadline);
    }
    // Reset/overflow/watchdog must never touch a live covariance/history array,
    // even when invoked between fuse entry and the return from predict().
    CHECK(std::memcmp(before,object,sizeof(before))==0);
}
static void preempt_fusion(){
    for(unsigned kind=G9_TRACE_FUSE_BEFORE;kind<=G9_TRACE_FUSE_AFTER;++kind)for(unsigned action=0;action<3;++action){
        W w;for(unsigned t=8;t<256;t+=8)run(w,frame(t),t);
        Interrupt irq;irq.worker=&w;irq.kind=kind;irq.action=action;irq.calls=0;irq.prior=read(w,248);
        W::Frame f=frame(256);f.flags|=W::External;f.ext_ms=216;f.ext_token=765;f.ext_pos=Vec3(0,0,.477f);
        CHECK(w.submit(f,256)&&w.begin(256));G9_HostSetNavTrace(preempt,&irq);compute(w);G9_HostSetNavTrace(0,0);
        uint32_t completed=action==0?264U:(action==1?280U:273U);
        CHECK(irq.calls==1);CHECK(!w.finish(completed)&&!read(w,completed).present&&status(w).cancelled==1);
        if(action==0){
            CHECK(w.begin(264));compute(w);CHECK(w.finish(264));W::Publication p=read(w,264);
            CHECK(p.ext_token==0&&p.ext_ok==0&&p.flow_ok==0&&p.pred_res);
        }else{CHECK(!w.submit(frame(288),288));}
    }
}
int main(){
    synchronous_reference(0,100,0);synchronous_reference(48,100,0xfffffc00U);synchronous_reference(48,0,0,.7f);
    confidence_gaps();cancellation_at_every_phase();snapshot_and_queue();overflow_and_deadlines();validation_and_freshness();preempt_fusion();
    std::printf("PASS %u worker checks; worker=%u frame=%u publication=%u bytes\n",checks,
                unsigned(sizeof(W)),unsigned(sizeof(W::Frame)),unsigned(sizeof(W::Publication)));return 0;
}
