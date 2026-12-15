#include "DelayedHorizontal.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
using namespace g9;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL external %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static bool near(float a,float b,float tol=1.e-6f){return fabsf(a-b)<=tol;}
static void same(const AxisFilter& a,const AxisFilter& b){
    CHECK(near(a.position,b.position)&&near(a.velocity,b.velocity)&&near(a.bias,b.bias));
    for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)CHECK(near(a.P[i][j],b.P[i][j]));
}
int main(){
    DelayedAxis lag;CHECK(lag.obs_pos(.1f,.01f,0));CHECK(lag.horizon()==0&&lag.pos_len()==0);
    CHECK(near(lag.current.position,.05f));CHECK(!lag.obs_pos(.1f,.01f,0));
    for(unsigned t=8;t<=320;t+=8)CHECK(lag.predict(t,0));
    CHECK(!lag.obs_pos(.1f,.01f,321));CHECK(!lag.obs_pos(.1f,.01f,219));
    CHECK(lag.obs_pos(.11f,.01f,280));CHECK(lag.pos_len()==1);
    AxisFilter saved=lag.current;uint32_t horizon=lag.horizon();
    CHECK(!lag.obs_pos(100,.0001f,288));same(saved,lag.current);
    CHECK(lag.pos_len()==1&&lag.horizon()==horizon&&lag.acceptedPositions==2);
    CHECK(!lag.obs_pos(0,0,288));CHECK(!lag.obs_pos(0,.01f,279));
    CHECK(lag.obs_pos(.12f,.01f,288));CHECK(lag.pos_len()==2);
    CHECK(lag.obs_avg(0,.01f,264,32));CHECK(lag.pos_len()==2);
    CHECK(lag.obs_avg(0,.01f,296,32));CHECK(lag.pos_len()==0);
    CHECK(!lag.obs_pos(.1f,.01f,295)); // cannot rewrite a committed optical window
    CHECK(lag.obs_pos(.1f,.01f,296)); // exact anchor is a valid new position sample
    CHECK(lag.pos_len()==0);
    // Accepted points in a retired input segment must be folded into anchor.
    DelayedAxis explicitRetire;lag.reset(0);explicitRetire.reset(0);
    for(unsigned t=8;t<=800;t+=8){
        CHECK(lag.predict(t,0)&&explicitRetire.predict(t,0));
        if(t<=64){CHECK(lag.obs_pos(.03f,.005f,t));CHECK(explicitRetire.obs_pos(.03f,.005f,t));}
        if(t==72){saved=lag.current;CHECK(!lag.obs_pos(.03f,.005f,t));same(saved,lag.current);}
        if(t==400){CHECK(lag.pos_len()==0);CHECK(lag.obs_pos(.03f,.005f,t));CHECK(explicitRetire.obs_pos(.03f,.005f,t));}
    }
    same(lag.current,explicitRetire.current); // rejected full queue did not mutate state
    CHECK(lag.obs_avg(0,.005f,768,32));CHECK(lag.valid);
    CHECK(lag.maximumReplaySteps<=DelayedAxis::MaximumReplayPredictions);
    lag.reset(0);for(unsigned t=8;t<=320;t+=8)CHECK(lag.predict(t,0));
    for(unsigned t=225;t<=281;t+=8)CHECK(lag.obs_pos(0,.01f,t));
    CHECK(lag.obs_avg(0,.01f,310,49));
    CHECK(lag.maximumReplaySteps==DelayedAxis::MaximumReplayPredictions); // eight point cuts plus three covariance runs split by optical boundaries
    // A future position already accepted must survive an older optical update.
    DelayedAxis first,second;
    for(unsigned t=8;t<=160;t+=8){CHECK(first.predict(t,0)&&second.predict(t,0));}
    CHECK(first.obs_pos(.08f,.002f,140));CHECK(first.obs_avg(.05f,.002f,112,32));
    CHECK(second.obs_avg(.05f,.002f,112,32));CHECK(second.obs_pos(.08f,.002f,140));
    same(first.current,second.current);CHECK(first.pos_len()==1);
    // Positions inside a completed window are compacted; independent dense
    // four-state tests verify their effect on displacement and cross-covariance.
    first.reset(0);for(unsigned t=8;t<=160;t+=8)CHECK(first.predict(t,.1f));
    CHECK(first.obs_pos(.01f,.01f,96));CHECK(first.obs_avg(.01f,.01f,112,32));
    CHECK(first.pos_len()==0);
    uint32_t epoch=0xfffffff0UL;lag.reset(epoch);
    for(unsigned t=8;t<=400;t+=8){CHECK(lag.predict(epoch+t,0));if(t%40==0)CHECK(lag.obs_pos(0,.01f,epoch+t));}
    CHECK(lag.obs_avg(0,.01f,epoch+360,32));CHECK(lag.last_pos_ms()==epoch+400);
    DelayedHorizontal h;h.reset(0);FlowConfig c;CHECK(h.configure(c,72,2));
    for(unsigned t=8;t<=160;t+=8)CHECK(h.predict(t,0,0,.5f,0,1,t,true));
    AxisFilter sx=h.fwd_axis().current,sy=h.right_axis().current;
    CHECK(!h.external(.02f,2,.001f,140));same(sx,h.fwd_axis().current);same(sy,h.right_axis().current);
    CHECK(h.fwd_axis().acceptedPositions==0&&h.right_axis().acceptedPositions==0&&h.ext_ok==0);
    CHECK(h.fwd_axis().pos_len()==0&&h.right_axis().pos_len()==0);
    CHECK(h.external(.02f,.01f,.001f,140));CHECK(h.ext_ok==1&&h.rej_ext==1);
    CHECK(h.fwd_axis().last_pos_ms()==140&&h.right_axis().last_pos_ms()==140);
    CHECK(!h.external(std::numeric_limits<float>::quiet_NaN(),0,.001f,144));
    h.reset(0);CHECK(h.ext_ok==0&&h.rej_ext==0);
    CHECK(h.fwd_axis().pos_len()==0&&!h.fwd_axis().has_pos());
    CHECK(h.configure(c,0,2));
    for(unsigned t=8;t<=160;t+=8)CHECK(h.predict(t,0,0,.5f,0,1,t,true));
    FlowSample optical;optical.dx=optical.dy=0;optical.quality=100;optical.observation=63;optical.motion=0;
    optical.shutter=100;optical.dt=.008f;optical.height=.5f;optical.tilt_cos=1;optical.range_age=0;optical.gyro=Vec3();
    CHECK(h.observe(optical,160,8));
    CHECK(!h.external(0,0,.01f,136)); // late relative to committed flow; needs upstream common horizon
    CHECK(h.rej_ext==1&&h.ext_ok==0);
    std::printf("PASS %u external timeline checks; axis=%lu horizontal=%lu bytes\n",checks,
        (unsigned long)sizeof(DelayedAxis),(unsigned long)sizeof(DelayedHorizontal));return 0;
}
