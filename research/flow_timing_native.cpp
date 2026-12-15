/* Isolate optical conversion/filter coordinates, using authoritative FlowVelocity.
 * The midpoint geometry is an oracle diagnostic, not deployed navigation. */
#include "Flow.hpp"
#include <iostream>
#include <cstdio>
#include <cmath>
using namespace g9;
int main(){
    float scale,cutoff;if(!(std::cin>>scale>>cutoff))return 2;
    FlowVelocity baseline,current,midpoint;
    FlowVelocity *filters[]={&baseline,&current,&midpoint};
    for(unsigned i=0;i<3;++i){filters[i]->config.rad_count=scale;filters[i]->config.rot_gain=0;filters[i]->config.cut_hz=cutoff;}
    float dt,h,yaw,hm,ym;int dx,dy;unsigned rows=0;
    while(std::cin>>dt){
        if(!(std::cin>>dx>>dy>>h>>yaw>>hm>>ym)||dx < -32768||dx>32767||dy < -32768||dy>32767)return 3;
        FlowSample s;s.dt=dt;s.dx=int16_t(dx);s.dy=int16_t(dy);s.height=h;s.tilt_cos=1;
        s.quality=100;s.observation=63;s.motion=128;s.shutter=100;s.range_age=0;s.gyro=Vec3();
        if(!baseline.update(s)||!current.update(s,yaw))return 4;
        s.height=hm;if(!midpoint.update(s,ym))return 4;
        Vec3 values[]={to_world(current.raw,yaw),to_world(baseline.filtered,yaw),
                       to_world(current.filtered,yaw),to_world(midpoint.raw,ym),to_world(midpoint.filtered,ym)};
        for(unsigned i=0;i<5;++i)std::printf("%s%.9g %.9g",i?" ":"",values[i].x,values[i].y);
        std::printf("\n");++rows;
    }
    if(!std::cin.eof()||!rows)return 5;
    std::fprintf(stderr,"{\"rows\":%u,\"flow_state_bytes\":%lu}\n",rows,(unsigned long)sizeof(FlowVelocity));return 0;
}
