/* Compiled only by host CMake; observes, never changes, the flight core. */
#include "DelayedHorizontal.hpp"
#include "../sim/nav_trace.h"
static G9_NavTraceCallback subscriber;
static void* subscriberContext;
extern "C" void G9_HostSetNavTrace(G9_NavTraceCallback callback,void* context){subscriber=callback;subscriberContext=context;}
extern "C" void G9_HostNavigationTrace(unsigned kind,const void* object,const void* input,unsigned inputBytes,unsigned accepted){
    if(!subscriber)return;
    const g9::DelayedHorizontal& h=*static_cast<const g9::DelayedHorizontal*>(object);
    const g9::DelayedAxis& x=h.fwd_axis();
    G9_NavTraceInfo info;
    info.object_bytes=sizeof(h);
    info.x_offset=unsigned(reinterpret_cast<const char*>(&x)-reinterpret_cast<const char*>(&h));
    info.y_offset=unsigned(reinterpret_cast<const char*>(&h.right_axis())-reinterpret_cast<const char*>(&h));
    info.replay_offset=unsigned(reinterpret_cast<const char*>(&x.lastReplaySteps)-reinterpret_cast<const char*>(&x));
    info.inputs=x.hist_len();info.positions=x.pos_len();info.replays=x.lastReplaySteps;
    subscriber(subscriberContext,kind,object,input,inputBytes,accepted,&info);
}
