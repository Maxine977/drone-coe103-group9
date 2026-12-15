#include "DelayedAxis.hpp"
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cstring>
using namespace g9;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL delayed axis %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static bool near(float a,float b,float tolerance=1.e-6f){return fabsf(a-b)<=tolerance;}
int main(){
    AxisFilter once,split;CHECK(pred_cont(once,2,.008f));
    CHECK(pred_cont(split,2,.003f));CHECK(pred_cont(split,2,.005f));
    CHECK(near(once.position,split.position)&&near(once.velocity,split.velocity));
    for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)CHECK(near(once.P[i][j],split.P[i][j],1.e-8f));
    AxisFilter initial;initial.reset(0,.1f);WindowAxis w(initial);
    CHECK(w.predict(2,.008f));CHECK(w.predict(2,.024f));
    CHECK(near(w.disp,.132f*.032f));CHECK(w.obs_avg(.132f,.000001f));
    CHECK(near(w.state.velocity,.164f));CHECK(!w.obs_avg(.132f,.001f));CHECK(!w.predict(2,.008f));
    initial.P[0][0]=1.e8f;w.begin(initial);CHECK(w.predict(2,.032f));CHECK(w.obs_avg(.132f,.000001f));
    CHECK(near(w.state.velocity,.164f));CHECK(w.state.P[1][1]<.0001f); // no cancellation of large absolute-position variance
    DelayedAxis lag;uint32_t epoch=0xfffffff0UL;lag.reset(epoch);
    for(unsigned t=8;t<=2000;t+=8){
        CHECK(lag.predict(epoch+t,1));CHECK(lag.hist_len()<=DelayedAxis::Capacity);
        if(t>=80&&(t-48)%32==0){
            CHECK(lag.obs_avg(float(t-48-16)*.001f,.0001f,epoch+t-48,32));
            CHECK(near(lag.current.velocity,float(t)*.001f,2.e-5f));
        }
    }
    CHECK(lag.valid&&lag.has_obs()&&lag.accepted>50);CHECK(lag.maximumReplaySteps<=DelayedAxis::MaximumReplayPredictions);
    AxisFilter unchanged=lag.current;uint32_t horizon=lag.horizon();
    CHECK(!lag.obs_avg(1,.001f,lag.obs_end(),32));
    CHECK(!lag.obs_avg(1,.001f,lag.time()+1,8));
    CHECK(!lag.obs_avg(1,.001f,lag.time()-201,8));
    CHECK(!lag.obs_avg(1,.001f,lag.time(),51));
    CHECK(!lag.obs_avg(-3,.000001f,lag.time(),8,.01f));
    CHECK(lag.horizon()==horizon&&std::memcmp(&unchanged,&lag.current,sizeof(unchanged))==0);
    CHECK(!lag.predict(lag.time(),1)&&lag.valid);CHECK(!lag.predict(lag.time()-1,1)&&lag.valid);
    CHECK(!lag.predict(lag.time()+21,1)&&!lag.valid);CHECK(!lag.predict(lag.time()+8,1));
    unsigned exercisedReplayMaximum=lag.maximumReplaySteps;
    lag.reset(0);for(unsigned t=1;t<=100;++t)CHECK(lag.predict(t,0));
    CHECK(!lag.obs_avg(0,.001f,59,8)); // fast input overwrote the older required history
    CHECK(lag.obs_avg(0,.001f,100,8));
    CHECK(!lag.predict(108,std::numeric_limits<float>::quiet_NaN())&&!lag.valid);
    lag.reset(200);CHECK(lag.valid&&!lag.has_obs()&&lag.accepted==0&&lag.hist_len()==0);
    std::printf("PASS %u delayed/window checks; WindowAxis=%lu DelayedAxis=%lu bytes; maximum replay=%u\n",checks,
        (unsigned long)sizeof(WindowAxis),(unsigned long)sizeof(DelayedAxis),exercisedReplayMaximum);return 0;
}
