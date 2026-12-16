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
    for(unsigned t=8;t<=320;t+=8){
        if(t%40==0)CHECK(FC_Range(.477f,t));
        CHECK(FC_PredictAt(0,0,1,t));
        unsigned result=FC_Flow(0,0,100,63,0,100,.008f,0,0,0,t);
        CHECK(result==(t==8?0U:2U));FC_Refresh(t);
        if(t<=112)CHECK(!FC_State.horizontal_valid&&diagnostic(t).accepted_flow==0);
        if(t>=120){CHECK(FC_State.horizontal_valid);CHECK(FC_State.flow_age_ms>=100&&FC_State.flow_age_ms<=108);}
        if(t>=120&&t%40==0)CHECK(FC_External(0,0,.477f,.01f,t-100,t));
    }
    CHECK(diagnostic(320).pending_flow==13&&diagnostic(320).flow_result==2);
    FC_Refresh(320);FC_State_t before=FC_State;
    CHECK(!FC_External(.01f,10,.477f,.0001f,280,320));FC_Refresh(320);
    CHECK(FC_State.x==before.x&&FC_State.y==before.y&&FC_State.height==before.height);
    CHECK(!FC_External(.01f,.01f,20,.0001f,280,320));FC_Refresh(320);
    CHECK(FC_State.x==before.x&&FC_State.y==before.y&&FC_State.height==before.height);
    CHECK(FC_External(.01f,.01f,.477f,.01f,280,320));CHECK(!FC_External(0,0,.477f,.01f,321,320));
    CHECK(!FC_PredictAt(0,0,1,320));CHECK(!FC_PredictAt(0,0,1,319));CHECK(diagnostic(320).valid);
    CHECK(FC_StartMission(320,0));CHECK(!FC_SetParameter(21,0)&&!FC_ApplyParameters());FC_StopMission();
    for(unsigned t=328;t<=528;t+=8){if(t%40==0)CHECK(FC_Range(.477f,t));CHECK(FC_PredictAt(0,0,1,t));FC_Refresh(t);}
    CHECK(diagnostic(528).pending_flow==0&&!FC_State.horizontal_valid);CHECK(FC_State.flow_age_ms==208);
    CHECK(!FC_PredictAt(0,0,1,552));CHECK(!diagnostic(552).valid);
    FC_ResetEstimator();CHECK(diagnostic(552).pending_flow==0&&diagnostic(552).accepted_flow==0);seed();
    CHECK(FC_PredictAt(0,0,1,1000));CHECK(!FC_PredictAt(std::numeric_limits<float>::quiet_NaN(),0,1,1008));
    CHECK(!diagnostic(1008).valid);
    CHECK(FC_SetParameter(21,0));CHECK(FC_ApplyParameters());CHECK(!diagnostic(1008).enabled);
    CHECK(FC_Predict(0,0,1,.008f));
    std::printf("PASS %u delayed FlightCore ABI checks\n",checks);return 0;
}
