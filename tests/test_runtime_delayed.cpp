#include "FlightCore.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL delayed runtime %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static void seed(){FC_SeedAttitude(0,0,1,0);CHECK(FC_Attitude(0,0,1,0,0,0,.004f));CHECK(FC_Range(.477f,0));}
static FC_NavDiagnostics_t diagnostic(unsigned now){FC_NavDiagnostics_t d;FC_NavigationDiagnostics(now,&d);return d;}
int main(){
    FC_Init();CHECK(FC_Parameter(21)==0&&FC_Parameter(22)==0&&FC_Parameter(23)==100&&FC_Parameter(24)==40);
    CHECK(FC_SetParameter(21,1));CHECK(FC_ApplyParameters());seed();
    CHECK(diagnostic(0).enabled&&!diagnostic(0).valid);CHECK(!FC_Predict(0,0,1,.008f));
    // First geometry at 8 ms, first complete window at 16 ms. Exactly one
    // second is insufficient. The first qualified image waits for the horizon.
    for(unsigned t=8;t<=1320;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(FC_PredictAt(0,0,1,t));
        unsigned result=FC_Flow(0,0,100,63,0,100,.008f,0,0,0,t);
        CHECK(result==(t<1024?0U:2U));FC_Refresh(t);
        if(t<1128)CHECK(!FC_State.horizontal_valid&&diagnostic(t).accepted_flow==0);
        if(t>=1128){CHECK(FC_State.horizontal_valid);CHECK(FC_State.flow_age_ms>=100&&FC_State.flow_age_ms<=108);}
        if(t>=120&&t%40==0)CHECK(FC_External(0,0,.477f,.01f,t-100,t));
    }
    CHECK(diagnostic(1320).pending_flow==13&&diagnostic(1320).flow_result==2);
    FC_Refresh(1320);FC_State_t before=FC_State;
    CHECK(!FC_External(.01f,10,.477f,.0001f,1280,1320));FC_Refresh(1320);
    CHECK(FC_State.x==before.x&&FC_State.y==before.y&&FC_State.height==before.height);
    CHECK(!FC_External(.01f,.01f,20,.0001f,1280,1320));FC_Refresh(1320);
    CHECK(FC_State.x==before.x&&FC_State.y==before.y&&FC_State.height==before.height);
    CHECK(FC_External(.01f,.01f,.477f,.01f,1280,1320));CHECK(!FC_External(0,0,.477f,.01f,1321,1320));
    CHECK(!FC_PredictAt(0,0,1,1320));CHECK(!FC_PredictAt(0,0,1,1319));CHECK(diagnostic(1320).valid);
    CHECK(FC_StartMission(1320,0));CHECK(!FC_SetParameter(21,0)&&!FC_ApplyParameters());FC_StopMission();
    unsigned accepted=diagnostic(1320).accepted_flow;
    for(unsigned t=1328;t<=1528;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(FC_PredictAt(0,0,1,t));FC_FlowGap();FC_Refresh(t);
        CHECK(diagnostic(t).pending_flow==0&&!FC_State.horizontal_valid&&diagnostic(t).accepted_flow==accepted);
    }
    CHECK(FC_State.flow_age_ms==312);
    CHECK(!FC_PredictAt(0,0,1,1552));CHECK(!diagnostic(1552).valid);
    FC_ResetEstimator();CHECK(diagnostic(1552).pending_flow==0&&diagnostic(1552).accepted_flow==0);seed();
    CHECK(FC_PredictAt(0,0,1,1000));CHECK(!FC_PredictAt(std::numeric_limits<float>::quiet_NaN(),0,1,1008));
    CHECK(!diagnostic(1008).valid);
    CHECK(FC_SetParameter(21,0));CHECK(FC_ApplyParameters());CHECK(!diagnostic(1008).enabled);
    CHECK(FC_Predict(0,0,1,.008f));
    std::printf("PASS %u delayed FlightCore ABI checks\n",checks);return 0;
}
