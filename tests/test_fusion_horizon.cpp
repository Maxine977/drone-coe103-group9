#include "DelayedHorizontal.hpp"
#include <cstdio>
#include <cstdlib>
using namespace g9;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL horizon %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static FlowSample optical(int dx=0){
    FlowSample s;s.dx=int16_t(dx);s.dy=0;s.quality=100;s.observation=63;s.motion=128;s.shutter=100;
    s.dt=.008f;s.height=.5f;s.tilt_cos=1;s.range_age=0;s.gyro=Vec3();return s;
}
static void begin(DelayedHorizontal& h,unsigned lag,unsigned image=0,uint32_t epoch=0){
    h.reset(epoch);FlowConfig c;c.rad_count=.001f;CHECK(h.configure(c,uint16_t(image),2,uint16_t(lag)));
}
static void prediction(DelayedHorizontal& h,uint32_t now){CHECK(h.predict(now,0,0,.5f,0,1,now,true));}
static void same(const AxisFilter& a,const AxisFilter& b){
    CHECK(fabsf(a.position-b.position)<2e-6f&&fabsf(a.velocity-b.velocity)<2e-6f&&fabsf(a.bias-b.bias)<2e-6f);
    for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)CHECK(fabsf(a.P[i][j]-b.P[i][j])<2e-7f);
}
int main(){
    DelayedHorizontal h,reference;FlowConfig config;h.reset(0);CHECK(!h.configure(config,0,2,101));
    begin(h,100);prediction(h,8);prediction(h,16);
    CHECK(h.observe(optical(),16,8)==DelayedHorizontal::ObservationQueued);CHECK(h.pend_flow()==1&&!h.has_flow()&&!h.valid_xy(16));
    for(unsigned t=24;t<=112;t+=8)prediction(h,t);
    prediction(h,116);CHECK(h.accepted==0&&h.pend_flow()==1);
    CHECK(h.external(0,0,.01f,16)); // exact 100ms age arrives after prediction on boundary tick
    prediction(h,120);CHECK(h.accepted==1&&h.pend_flow()==0&&h.has_flow());
    CHECK(h.flow_read_ms()==16&&h.flow_end_ms()==16&&h.valid_xy(120));
    CHECK(!h.external(0,0,.01f,19));CHECK(h.rej_ext==1); // exceeds configured age by 1ms
    for(unsigned t=128;t<=216;t+=8)prediction(h,t);
    CHECK(h.valid_xy(216));prediction(h,224);CHECK(!h.valid_xy(224)); // original sample age, not dequeue time
    // A rejected queued innovation must not block the next window indefinitely.
    begin(h,100);prediction(h,8);prediction(h,16);
    CHECK(h.observe(optical(-32),16,8,.01f)==DelayedHorizontal::ObservationQueued);
    prediction(h,24);CHECK(h.observe(optical(),24,8)==DelayedHorizontal::ObservationQueued);
    for(unsigned t=32;t<=120;t+=8)prediction(h,t);
    CHECK(h.rej_innov==1&&h.accepted==0&&!h.has_flow()&&h.pend_flow()==1);
    prediction(h,128);CHECK(h.accepted==1&&h.pend_flow()==0&&h.flow_read_ms()==24);
    CHECK(h.observe(optical(),24,8)==DelayedHorizontal::ObservationRejected);CHECK(h.rej_queue==1);
    // Bounded queue; fast prediction deliberately supplies less temporal history
    // than a 100ms horizon. Admission overflow must remain explicit.
    begin(h,100);for(unsigned t=2;t<=200;t+=2)prediction(h,t);
    for(unsigned t=170;t<=200;t+=2)CHECK(h.observe(optical(),t,2)==DelayedHorizontal::ObservationQueued);
    CHECK(h.pend_flow()==16);prediction(h,202);
    CHECK(h.observe(optical(),202,2)==DelayedHorizontal::ObservationRejected);
    CHECK(h.pend_flow()==16&&h.rej_queue==1&&h.pushed==16);
    for(unsigned t=204;t<=320;t+=2)prediction(h,t);
    CHECK(h.pend_flow()==0&&h.rej_innov==16&&h.accepted==0); // expired history rejects, never stalls
    // Geometry is converted on admission; invalid later geometry cannot erase it.
    begin(h,100);prediction(h,8);prediction(h,16);CHECK(h.observe(optical(),16,8)==DelayedHorizontal::ObservationQueued);
    for(unsigned t=24;t<=120;t+=8)CHECK(h.predict(t,0,0,.5f,0,.76f,t,true));
    CHECK(h.accepted==1&&h.rej_geom==0);
    // With image delay already greater than the reservation, don't add it again.
    begin(h,100,160);for(unsigned t=8;t<=240;t+=8)prediction(h,t);
    CHECK(h.observe(optical(),240,32)==DelayedHorizontal::ObservationFused);CHECK(h.pend_flow()==0&&h.flow_end_ms()==80);
    // Continuous ingestion and dropout: compare to explicit chronological
    // delivery into the immediate candidate, after waiting for external samples.
    begin(h,100);begin(reference,0);
    for(unsigned t=8;t<=2000;t+=8){
        prediction(h,t);prediction(reference,t);
        if(t>=120&&t<=1704){unsigned read=t-104;CHECK(reference.observe(optical(int(read/8%3)-1),read,8)==DelayedHorizontal::ObservationFused);}
        if(t>=120&&t<=1600&&t%40==0){CHECK(h.external(.01f,0,.01f,t-96));CHECK(reference.external(.01f,0,.01f,t-96));}
        if(t>=16&&t<=1600)CHECK(h.observe(optical(int(t/8%3)-1),t,8)==DelayedHorizontal::ObservationQueued);
        same(h.fwd_axis().current,reference.fwd_axis().current);same(h.right_axis().current,reference.right_axis().current);
        CHECK(h.pend_flow()<=13&&h.pushed==h.accepted+h.rej_innov+h.pend_flow());
    }
    CHECK(h.accepted==199&&h.pend_flow()==0&&!h.valid_xy(2000));CHECK(h.ext_ok==reference.ext_ok);
    uint32_t epoch=0xfffffff0UL;begin(h,100,0,epoch);
    for(unsigned t=8;t<=128;t+=8){prediction(h,epoch+t);if(t==16)CHECK(h.observe(optical(),epoch+t,8)==DelayedHorizontal::ObservationQueued);}
    CHECK(h.accepted==1&&h.flow_read_ms()==epoch+16);
    begin(h,100);prediction(h,8);prediction(h,16);CHECK(h.observe(optical(),16,8)==DelayedHorizontal::ObservationQueued);
    CHECK(!h.predict(40,0,0,.5f,0,1,40,true));CHECK(!h.valid_xy(40));
    h.reset(40);CHECK(h.pend_flow()==0&&h.pushed==0&&!h.has_flow()&&!h.valid());
    std::printf("PASS %u horizon checks; horizontal=%lu bytes\n",checks,(unsigned long)sizeof(DelayedHorizontal));return 0;
}
