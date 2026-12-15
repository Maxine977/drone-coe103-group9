/* Host event driver for the bounded C++98 candidate, not FlightCore integration. */
#include "DelayedAxis.hpp"
#include <iostream>
#include <cstdio>
#include <string>
#include <chrono>
using namespace g9;
static void printState(const AxisFilter& s){
    std::printf(" %.9g %.9g %.9g",s.position,s.velocity,s.bias);
    for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)std::printf(" %.9g",s.P[i][j]);
}
int main(){
    std::string mode;if(!(std::cin>>mode))return 2;
    long long ns=0;unsigned operations=0;
    if(mode=="window"){
        AxisFilter initial;if(!(std::cin>>initial.position>>initial.velocity>>initial.bias))return 2;
        for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)if(!(std::cin>>initial.P[i][j]))return 2;
        WindowAxis w(initial);char op;
        while(std::cin>>op){
            float a=0,b=0,c=0;if(op=='P'){if(!(std::cin>>a>>b))return 3;}
            else if(op=='O'||op=='E'){if(!(std::cin>>a>>b>>c))return 3;}else if(op!='B')return 3;
            auto begin=std::chrono::steady_clock::now();bool ok=true;
            if(op=='P')ok=w.predict(a,b);else if(op=='O')ok=w.obs_avg(a,b,c);
            else if(op=='E')ok=w.obs_pos(a,b,c);else w.begin(w.state);
            ns+=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count();
            std::printf("%u",ok?1U:0U);printState(w.state);std::printf(" %.9g",w.disp);
            for(unsigned i=0;i<3;++i)std::printf(" %.9g",w.cross[i]);
            std::printf(" %.9g %.9g %u\n",w.disp_var,w.elapsed,w.consumed?1U:0U);++operations;
        }
    }else if(mode=="delay"||mode=="point"||mode=="external"){
        uint32_t now;float p,v;if(!(std::cin>>now>>p>>v))return 2;
        DelayedAxis lag;lag.reset(now,p,v);AxisFilter point;point.reset(p,v);uint32_t last=now;unsigned accepted=0,rejected=0;
        char op;
        while(std::cin>>op){
            uint32_t stamp;float a,b=0,c=0;unsigned width=0;
            if(op=='P'){if(!(std::cin>>stamp>>a))return 3;}
            else if(op=='O'){if(!(std::cin>>stamp>>width>>a>>b>>c)||width>65535)return 3;}
            else if(op=='E'&&mode=="external"){if(!(std::cin>>stamp>>a>>b>>c))return 3;}else return 3;
            auto begin=std::chrono::steady_clock::now();bool ok;
            if(mode!="point")ok=op=='P'?lag.predict(stamp,a):op=='O'?lag.obs_avg(a,b,stamp,uint16_t(width),c):lag.obs_pos(a,b,stamp,c);
            else if(op=='P'){ok=pred_cont(point,a,float(stamp-last)*.001f);if(ok)last=stamp;}
            else{ok=point.observe(a,b,1,c);if(ok)++accepted;else ++rejected;}
            ns+=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count();
            if(mode!="point"){
                std::printf("%u %u %u %u %u %u %u %u",ok?1U:0U,lag.valid?1U:0U,lag.time(),lag.accepted,lag.rejectedPredictions,lag.rejectedObservations,unsigned(lag.lastReplaySteps),unsigned(lag.maximumReplaySteps));
                printState(lag.current);
                if(mode=="external")std::printf(" %u %u %u %u %u",lag.acceptedPositions,lag.rejectedPositions,lag.pos_len(),lag.horizon(),lag.last_pos_ms());
            }else{std::printf("%u 1 %u %u 0 %u 0 0",ok?1U:0U,last,accepted,rejected);printState(point);}
            std::printf("\n");++operations;
        }
    }else return 2;
    if(!std::cin.eof()||!operations)return 4;
    std::fprintf(stderr,"{\"operations\":%u,\"host_core_total_ns\":%lld,\"window_bytes\":%zu,\"delayed_axis_bytes\":%zu,\"history_capacity\":%u}\n",operations,ns,sizeof(WindowAxis),sizeof(DelayedAxis),unsigned(DelayedAxis::Capacity));return 0;
}
