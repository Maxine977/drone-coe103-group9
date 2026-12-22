#include "DelayedHorizontal.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
using namespace g9;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL horizontal %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static bool near(float a,float b,float tol=2.e-6f){return fabsf(a-b)<=tol;}
static FlowSample sample(int dx=0,int dy=0){
    FlowSample s;s.dx=int16_t(dx);s.dy=int16_t(dy);s.dt=.032f;s.height=.5f;s.tilt_cos=1;
    s.range_age=0;s.quality=100;s.observation=63;s.motion=128;s.shutter=100;s.gyro=Vec3();return s;
}
static void fill(DelayedHorizontal& h,uint32_t epoch=0,unsigned end=320){
    h.reset(epoch);FlowConfig c;c.rad_count=.001f;CHECK(h.configure(c,0,10));
    for(unsigned t=8;t<=end;t+=8)CHECK(h.predict(epoch+t,0,0,.5f,0,1,epoch+t,true));
}
// Identical covariance is required before sharing XY propagation. Exercise
// different means, asynchronous observations, joint rejection and ring retirement.
static void pairedCovarianceInvariant(){
    for(unsigned scenario=0;scenario<6;++scenario){
        uint32_t epoch=scenario&1U?0xffffff00UL:0;
        DelayedHorizontal h;FlowConfig c;c.rad_count=.001f;h.reset(epoch);
        CHECK(h.configure(c,uint16_t((scenario/2)*72),10,100));
        for(unsigned n=1;n<=700;++n){
            uint32_t t=epoch+n*8;
            CHECK(h.predict(t,.08f*sinf(float(n)*.017f),-.06f*cosf(float(n)*.029f),.5f,.2f*sinf(float(n)*.011f),1,t,true));
            if(n>15&&n%5==0)h.external(.01f*sinf(float(n)*.02f),.02f*cosf(float(n)*.03f),.0025f,t-47);
            if(n>15&&n%31==0)h.external(0,5,.0001f,t-45); // only Y should fail its innovation gate
            if(n>8&&!(n>250&&n<310)){
                FlowSample optical=sample(-2,1);
                if(n%29==0)optical.dy=500;
                if(n%17==0)optical.quality=0;
                h.observe(optical,t,8);
            }
            const DelayedAxis& x=h.fwd_axis();const DelayedAxis& y=h.right_axis();
            CHECK(std::memcmp(x.current.P,y.current.P,sizeof(x.current.P))==0);
            CHECK(x.horizon()==y.horizon()&&x.time()==y.time());
            CHECK(x.hist_len()==y.hist_len()&&x.pos_len()==y.pos_len());
            CHECK(x.accepted==y.accepted&&x.acceptedPositions==y.acceptedPositions);
        }
        CHECK(h.fwd_axis().current.position!=h.right_axis().current.position);
    }
}
int main(){
    pairedCovarianceInvariant();
    FlowGeometry g;FlowGeometryMean m;
    for(unsigned t=0;t<=320;t+=8)CHECK(g.push(t,.5f,3.13f,1,t,true));
    CHECK(g.mean(320,50,200,m));CHECK(near(m.eff_alt,.5f));CHECK(m.var_ratio<2.e-6f);
    Vec3 world=m.world(Vec3(.3f,-.2f));Vec3 expected=to_world(Vec3(.3f,-.2f),3.13f);
    CHECK(near(world.x,expected.x)&&near(world.y,expected.y));
    FlowGeometryMean saved=m;CHECK(!g.mean(320,51,0,m));CHECK(std::memcmp(&m,&saved,sizeof(m))==0);
    CHECK(!g.mean(320,2,201,m));CHECK(!g.mean(56,50,0,m)); // oldest sample overwritten
    CHECK(g.mean(322,8,0,m));CHECK(!g.mean(323,8,0,m));
    CHECK(!g.push(320,.2f,0,1,320,true));CHECK(!g.push(319,.2f,0,1,319,true));
    // Height endpoints at many headings must not fail due to single precision.
    for(unsigned h=0;h<2;++h)for(unsigned n=0;n<180;++n){
        float height=h?2.5f:.08f,yaw=float(n)*.035f;g.reset();
        CHECK(g.push(0,height,yaw,1,0,true));CHECK(g.push(8,height,yaw,1,8,true));
        CHECK(g.mean(8,8,0,m));CHECK(near(m.eff_alt,height));
    }
    // A wrap through +/-pi interpolates coefficients, not the discontinuous angle.
    g.reset();CHECK(g.push(0,1,pi-.01f,1,0,true));CHECK(g.push(8,1,-pi+.01f,1,8,true));
    CHECK(g.mean(8,8,0,m));CHECK(m.cos_div_h<-.9999f&&fabsf(m.sin_div_h)<1.e-6f);
    CHECK(!g.mean(6,2,0,m)); // future t=8 cannot complete a causal window
    CHECK(g.push(16,1,-pi+.03f,1,16,true));CHECK(g.mean(10,6,0,m));
    g.reset();CHECK(g.push(0,.5f,0,1,0,true));CHECK(g.push(24,.5f,0,1,24,true));
    CHECK(!g.mean(24,8,0,m)); // gap too large
    for(unsigned bad=0;bad<6;++bad){
        g.reset();CHECK(g.push(0,.5f,0,1,0,true));
        float height=bad==0?.07f:bad==1?2.6f:.5f;
        CHECK(!g.push(8,height,bad==2?std::numeric_limits<float>::quiet_NaN():0,
            bad==3?.76f:1,bad==4?uint32_t(8-101):8,bad!=5));
        CHECK(g.push(16,.5f,0,1,16,true));CHECK(!g.mean(16,8,0,m));
        CHECK(g.push(24,.5f,0,1,24,true));CHECK(g.mean(24,8,0,m));
    }
    // Fast rotation causes excessive geometry variation even with legal samples.
    g.reset();CHECK(g.push(0,.5f,0,1,0,true));CHECK(g.push(8,.5f,pi,1,8,true));CHECK(!g.mean(8,8,0,m));
    uint32_t epoch=0xfffffff0UL;g.reset();
    for(unsigned t=0;t<=80;t+=8)CHECK(g.push(epoch+t,.5f,.2f,1,epoch+t,true));
    CHECK(g.mean(epoch+80,32,24,m));CHECK(near(m.eff_alt,.5f));
    DelayedHorizontal h;FlowConfig c;c.rad_count=.001f;
    CHECK(!h.valid());CHECK(!h.predict(8,0,0,.5f,0,1,8,true));
    CHECK(!h.configure(c,201,10));CHECK(!h.configure(c,0,-1));CHECK(h.configure(c,0,10));
    CHECK(h.predict(8,0,0,.5f,0,1,8,true));CHECK(!h.observe(sample(),8,8));
    CHECK(!h.configure(c,0,10)); // cannot reinterpret retained geometry/inputs
    fill(h);AxisFilter beforeX=h.fwd_axis().current,beforeY=h.right_axis().current;
    uint32_t horizon=h.fwd_axis().horizon();
    CHECK(!h.observe(sample(-13,-128),320,32)); // x gate passes, y fails; both must roll back
    CHECK(h.rej_innov==1&&h.fwd_axis().rejectedObservations==0&&h.right_axis().rejectedObservations==1);
    CHECK(h.fwd_axis().horizon()==horizon&&h.right_axis().horizon()==horizon);
    CHECK(h.fwd_axis().accepted==0&&h.right_axis().accepted==0);
    CHECK(std::memcmp(&beforeX,&h.fwd_axis().current,sizeof(beforeX))==0);
    CHECK(std::memcmp(&beforeY,&h.right_axis().current,sizeof(beforeY))==0);
    CHECK(h.observe(sample(-4,-3),320,32));CHECK(h.accepted==1);
    float sigma=.02f+.1f*.5f/5,quantum=.5f*.001f/.032f;
    CHECK(near(h.meas_vel.x,4*quantum*1.08f)&&near(h.meas_vel.y,3*quantum*.85f));
    CHECK(near(h.meas_var,sigma*sigma+quantum*quantum/6));
    // The delayed path uses climb during exposure, not at packet receipt.
    DelayedHorizontal rise;
    CHECK(rise.configure(c,48,10));
    for(unsigned t=8;t<=96;t+=8)
        CHECK(rise.predict(t,0,0,.5f,0,1,t,true,false,FlowView(0,0,t<=48?.5f:0)));
    CHECK(rise.observe(sample(),96,32));
    CHECK(near(rise.meas_var-h.meas_var,.01f));
    CHECK(h.fwd_axis().obs_end()==320&&h.right_axis().obs_end()==320);
    CHECK(!h.observe(sample(-4,-3),320,32));CHECK(h.accepted==1);
    CHECK(!h.predict(320,0,0,.5f,0,1,320,true)&&h.valid());
    CHECK(!h.predict(319,0,0,.5f,0,1,319,true)&&h.valid());
    CHECK(!h.predict(341,0,0,.5f,0,1,341,true)&&!h.valid());
    fill(h,epoch);CHECK(h.observe(sample(),epoch+320,50)); // 50ms float gate and uint32 wrap
    CHECK(!h.predict(epoch+328,0,std::numeric_limits<float>::quiet_NaN(),.5f,0,1,epoch+328,true));
    CHECK(!h.valid()&&!h.fwd_axis().valid&&!h.right_axis().valid);
    fill(h);FlowSample noMotion=sample(327,123);noMotion.motion=0;
    CHECK(h.observe(noMotion,320,32));CHECK(h.meas_vel.norm()==0);
    for(unsigned bad=0;bad<5;++bad){
        fill(h);FlowSample s=sample();
        if(bad==0)s.quality=0;if(bad==1)s.motion=1;if(bad==2)s.dx=32767;
        if(bad==3)s.observation=255;if(bad==4)s.gyro.x=5;
        CHECK(!h.observe(s,320,32));CHECK(h.rej_opt==1&&h.accepted==0);
    }
    h.reset(0);CHECK(h.configure(c,72,10));
    for(unsigned t=8;t<=320;t+=8)CHECK(h.predict(t,0,0,.5f,0,1,t,true));
    CHECK(!h.observe(sample(),328,32)); // future read time cannot borrow an old window
    CHECK(h.observe(sample(),320,32));
    h.reset(0);CHECK(h.configure(c,72,10));
    for(unsigned t=8;t<=320;t+=8)CHECK(h.predict(t,0,0,.5f,0,t==320?.76f:1,t,true));
    CHECK(h.observe(sample(),320,32)); // invalid CURRENT tilt cannot invalidate covered historical geometry
    h.reset(0);CHECK(h.configure(c,0,10));
    for(unsigned t=8;t<=64;t+=8)CHECK(h.predict(t,0,0,.5f,0,1,t-100,true));
    CHECK(h.observe(sample(),64,32)); // range age at exactly 100ms survives float conversion
    h.reset(0);CHECK(h.configure(c,0,100));
    for(unsigned t=8;t<=64;t+=8)CHECK(h.predict(t,0,0,.5f+float(t)*.004f,0,1,t,true));
    CHECK(!h.observe(sample(),64,48));CHECK(h.rej_geom==1); // conditional model error bound > .05m/s
    fill(h);CHECK(h.predict(328,0,0,.5f,0,.76f,328,true)); // bad geometry is a barrier, not inertial failure
    CHECK(h.valid()&&!h.observe(sample(),328,8));CHECK(h.rej_geom==1);
    // A stopped, carried board keeps its accumulated position uncertainty.
    h.reset(0);CHECK(h.configure(c,0,10));
    for(unsigned t=8;t<=800;t+=8) CHECK(h.predict(t,.1f,0,.5f,0,.8f,t,true));
    float var=h.fwd_axis().current.P[0][0];
    CHECK(var>.02f&&h.predict(808,0,0,.5f,0,.8f,808,true,true));
    CHECK(h.fwd_axis().current.P[0][0]>=var&&h.fwd_axis().current.velocity==0);
    CHECK(h.observe(sample(),808,8));
    CHECK(h.fwd_axis().current.P[0][0]>=var);
    h.reset(100);CHECK(!h.valid()&&h.accepted==0&&h.rej_geom==0);
    std::printf("PASS %u geometry/pipeline checks; geometry=%lu horizontal=%lu bytes\n",checks,
        (unsigned long)sizeof(FlowGeometry),(unsigned long)sizeof(DelayedHorizontal));return 0;
}
