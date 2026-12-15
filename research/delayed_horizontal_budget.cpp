/* Link-only resource probe. Never part of a flight or capture project. Keeping
 * this section forces real candidate methods and one instance into the image. */
#include "DelayedHorizontal.hpp"
extern "C" void G9_CandidateResourceProbe(uint32_t now,const g9::FlowSample* optical,float* output){
    static g9::DelayedHorizontal candidate;
    g9::FlowConfig config;
    candidate.reset(now-8);candidate.configure(config,72,2,100);
    candidate.predict(now,0,0,.5f,0,1,now,true);
    candidate.observe(*optical,now,8);
    candidate.external(float(optical->dx)*.001f,float(optical->dy)*.001f,.01f,now);
    output[0]=candidate.fwd_axis().current.position;
    output[1]=candidate.right_axis().current.position;
    output[2]=candidate.valid_xy(now)?1.0f:0.0f;
}
