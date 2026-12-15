/* Portable candidate replay. Geometry and acceleration inputs may be analytic
 * or measured; this driver does not estimate attitude or execute actual main. */
#include "DelayedHorizontal.hpp"
#include <iostream>
#include <cstdio>
#include <string>
using namespace g9;
int main(){
    std::string mode;if(!(std::cin>>mode))return 2;unsigned rows=0;
    unsigned ext_count=0,externalRejected=0,baselineExternalAccepted=0,baselineExternalRejected=0;
    unsigned pending=0,pushed=0,queueRejected=0,fusedCount=0,maximumPending=0,innovationRejected=0,healthy=0;
    uint32_t evaluatedTime=0,fuse_read=0;
    if(mode=="geometry"){
        FlowGeometry history;char op;
        while(std::cin>>op){
            uint32_t t;float h,yaw,tilt;unsigned age,seen,width,delay;
            if(op=='S'){
                if(!(std::cin>>t>>h>>yaw>>tilt>>age>>seen))return 3;
                history.push(t,h,yaw,tilt,t-age,seen!=0);
            }else if(op=='Q'){
                if(!(std::cin>>t>>width>>delay)||width>65535||delay>65535)return 3;
                FlowGeometryMean m={0,0,0,0,0};bool ok=history.mean(t,uint16_t(width),uint16_t(delay),m);
                std::printf("%u %.9g %.9g %.9g %.9g %.9g\n",ok?1U:0U,m.cos_div_h,m.sin_div_h,m.eff_alt,m.var_ratio,m.range_age);++rows;
            }else return 3;
        }
    }else if(mode=="pipeline"||mode=="horizon"){
        unsigned delay,gyroDelay,pos_lag=0;float scale,rotation,bound;
        if(!(std::cin>>delay>>gyroDelay>>scale>>rotation>>bound)||delay>200||gyroDelay>80)return 3;
        if(mode=="horizon"&&(!(std::cin>>pos_lag)||pos_lag>100))return 3;
        FlowConfig config;config.rad_count=scale;config.rot_gain=rotation;
        DelayedHorizontal candidate;candidate.reset(0);if(!candidate.configure(config,uint16_t(delay),bound,uint16_t(pos_lag)))return 3;
        GyroWindow gyro;FlowVelocity baseline;baseline.config=config;AxisFilter px,py;
        uint32_t now=0;float height=.5f,yaw=0;unsigned baselineAccepted=0,baselineRejected=0,gyroRejected=0;char op;
        while(std::cin>>op){
            uint32_t stamp;float ax,ay,gx,gy;unsigned width,quality;int dx,dy;
            if(op=='G'){
                if(!(std::cin>>stamp>>gx>>gy))return 3;
                if(!gyro.push(stamp,gx,gy))return 4;
            }else if(op=='P'){
                if(!(std::cin>>stamp>>ax>>ay>>height>>yaw))return 3;
                float dt=float(stamp-now)/1000.0f;
                if(!pred_cont(px,ax,dt)||!pred_cont(py,ay,dt)||!candidate.predict(stamp,ax,ay,height,yaw,1,stamp,true))return 4;
                now=stamp;
            }else if(op=='O'){
                if(!(std::cin>>stamp>>width>>dx>>dy>>quality)||width>50||width<2||quality>255||dx<-32768||dx>32767||dy<-32768||dy>32767)return 3;
                FlowSample s;s.dx=int16_t(dx);s.dy=int16_t(dy);s.quality=uint8_t(quality);s.observation=63;s.motion=128;s.shutter=100;
                s.dt=float(width)/1000.0f;s.height=height;s.tilt_cos=1;s.range_age=0;s.gyro=Vec3();
                bool gyroOk=gyro.mean(stamp,float(width),uint16_t(gyroDelay),s.gyro.x,s.gyro.y),baseOk=false;unsigned outcome=0;
                if(gyroOk){
                    outcome=unsigned(candidate.observe(s,stamp,uint16_t(width)));
                    if(baseline.update(s,yaw)){
                        Vec3 v=to_world(baseline.filtered,yaw);
                        float count_vel=height*scale/s.dt,variance=baseline.variance+count_vel*count_vel/6;
                        bool a=px.observe(v.x,variance,1),b=py.observe(v.y,variance,1);baseOk=a&&b;
                    }
                    if(baseOk)++baselineAccepted;else ++baselineRejected;
                }else ++gyroRejected;
                const AxisFilter& x=candidate.fwd_axis().current;const AxisFilter& y=candidate.right_axis().current;
                std::printf("%u %u %u %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %u %u %u %u %u %u %u %u\n",
                    stamp,outcome,baseOk?1U:0U,x.position,y.position,x.velocity,y.velocity,x.bias,y.bias,
                    px.position,py.position,px.velocity,py.velocity,candidate.meas_vel.x,candidate.meas_vel.y,candidate.model_lim,candidate.meas_var,
                    candidate.accepted,candidate.rej_geom,candidate.rej_opt,candidate.rej_innov,baselineAccepted,baselineRejected,gyroRejected,
                    unsigned(candidate.fwd_axis().maximumReplaySteps));++rows;
            }else if(op=='E'){
                float x,y,variance;if(!(std::cin>>stamp>>x>>y>>variance))return 3;
                if(candidate.external(x,y,variance,stamp))++ext_count;else ++externalRejected;
                bool baseOk=false;if(uint32_t(now-stamp)<=100){
                    float age=float(now-stamp)/1000.0f;AxisFilter a=px,b=py;
                    if(a.observe(x+px.velocity*age,variance+.25f*age*age,0)&&b.observe(y+py.velocity*age,variance+.25f*age*age,0)){px=a;py=b;baseOk=true;}
                }
                if(baseOk)++baselineExternalAccepted;else ++baselineExternalRejected;
            }else return 3;
            if(candidate.pend_flow()>maximumPending)maximumPending=candidate.pend_flow();
        }
        pending=candidate.pend_flow();pushed=candidate.pushed;queueRejected=candidate.rej_queue;fusedCount=candidate.accepted;
        innovationRejected=candidate.rej_innov;healthy=candidate.valid_xy(now)?1U:0U;evaluatedTime=now;fuse_read=candidate.flow_read_ms();
    }else return 2;
    if(!std::cin.eof()||!rows)return 5;
    std::fprintf(stderr,"{\"rows\":%u,\"geometry_bytes\":%lu,\"horizontal_bytes\":%lu,\"external_accepted\":%u,\"external_rejected\":%u,\"baseline_external_accepted\":%u,\"baseline_external_rejected\":%u,\"pending_flow\":%u,\"submitted_flow\":%u,\"rejected_queue\":%u,\"fused_flow\":%u,\"maximum_pending_flow\":%u,\"rejected_innovation_total\":%u,\"evaluated_ms\":%u,\"fused_read_ms\":%u,\"horizontal_healthy\":%u}\n",
        rows,(unsigned long)sizeof(FlowGeometry),(unsigned long)sizeof(DelayedHorizontal),ext_count,externalRejected,baselineExternalAccepted,baselineExternalRejected,
        pending,pushed,queueRejected,fusedCount,maximumPending,innovationRejected,evaluatedTime,fuse_read,healthy);return 0;
}
