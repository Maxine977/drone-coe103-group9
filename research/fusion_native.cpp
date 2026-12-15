/* Algorithm/event replay, not a replacement board scheduler. The two flight
 * pipelines run the authoritative Attitude, Navigation and FlowVelocity code.
 * FixedGain is a separately labelled host research candidate, NOT factory C. */
#include "Estimation.hpp"
#include "Flow.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
using namespace g9;
struct FixedGain {
    Vec3 p,v,bias;bool initialized=false,baro=false;float baro_bias=0;
    uint32_t flow_ms=0,heightTime=0,range_ms=0,ext_ms=0;bool flow=false,height=false,seen_range=false,externalSeen=false;
    void predict(const Vec3& a,float dt){Vec3 c=a-bias;p=p+v*dt+c*(.5f*dt*dt);v=v+c*dt;}
    void observeHeight(float h,bool range,uint32_t now){
        if(!finite(h)||fabsf(h)>100)return;
        if(!range){if(!baro){baro_bias=h-p.z;baro=true;}h-=baro_bias;}
        if(!initialized){p.z=h;initialized=true;}
        float error=clamp(h-p.z,-.5f,.5f),dt=height?clamp(float(now-heightTime)*.001f,.002f,.2f):.04f;
        float alpha=range?.25f:.04f;p.z+=alpha*error;v.z+=.08f*alpha*error/dt;
        bias.z=clamp(bias.z-.04f*error*dt,-1,1);height=true;heightTime=now;
        if(range){seen_range=true;range_ms=now;}
    }
    void observeFlow(const Vec3& meas,uint32_t now){
        float dt=flow?clamp(float(now-flow_ms)*.001f,.002f,.2f):.008f;
        Vec3 error=meas-Vec3(v.x,v.y,0);float alpha=dt/(.12f+dt);
        v.x+=alpha*error.x;v.y+=alpha*error.y;
        bias.x=clamp(bias.x-.15f*error.x*dt,-1,1);bias.y=clamp(bias.y-.15f*error.y*dt,-1,1);flow=true;flow_ms=now;
    }
};
struct Pipeline {
    Attitude attitude;Navigation nav;FlowVelocity flow;uint32_t rejectedTime=0,lastMag=0;bool magSeen=false;
    uint32_t observationTime[3]={0,0,0};bool observationSeen[3]={false,false,false};
    bool newSample(unsigned sensor,uint32_t stamp,uint32_t now,uint32_t age){
        if(!fresh(now,stamp,age)||(observationSeen[sensor]&&int32_t(stamp-observationTime[sensor])<=0)){++rejectedTime;return false;}
        observationTime[sensor]=stamp;observationSeen[sensor]=true;return true;
    }
};
int main(){
    float scale,rotation,cutoff,reference,decl;unsigned delay;
    if(!(std::cin>>scale>>rotation>>cutoff>>delay>>reference>>decl))return 2;
    Pipeline pipe[2];FixedGain candidate;FlowVelocity candidateFlow;GyroWindow history;
    for(auto& p:pipe){p.flow.config.rad_count=scale;p.flow.config.rot_gain=rotation;p.flow.config.cut_hz=cutoff;}
    candidateFlow.config=pipe[0].flow.config;
    std::string line;std::getline(std::cin,line);unsigned rows=0;long long ns=0;uint32_t extCandidateRejected=0;
    while(std::getline(std::cin,line)){
        std::istringstream stream(line);double a[34];for(auto& v:a)if(!(stream>>v)||!std::isfinite(v))return 3;
        std::string extra;if(stream>>extra)return 3;
        uint32_t now=uint32_t(a[0]);float dt=float(a[1]);Vec3 down{float(a[2]),float(a[3]),float(a[4])},gyro{float(a[5]),float(a[6]),float(a[7])};
        if(dt<=0||dt>.02f)return 4;
        if(!rows)for(auto& p:pipe)p.attitude.reset(down);
        history.push(now,gyro.x,gyro.y);
        auto before=std::chrono::steady_clock::now();
        bool magAccepted=false;
        for(unsigned index=0;index<2;++index){
            Pipeline& p=pipe[index];p.attitude.update(down,gyro,dt);
            if(index==1&&a[23]){
                uint32_t stamp=uint32_t(a[24]);
                if(fresh(now,stamp,120)&&(!p.magSeen||int32_t(stamp-p.lastMag)>0)){
                    float md=p.magSeen?clamp(float(stamp-p.lastMag)*.001f,.001f,.2f):.04f;
                    magAccepted=p.attitude.magnetic(Vec3(float(a[25]),float(a[26]),float(a[27])),reference,decl,md);
                    p.lastMag=stamp;p.magSeen=true;
                }else ++p.rejectedTime;
            }
            p.nav.predict(p.attitude.q,down,dt);
            if(index==0){Vec3 w=p.attitude.q.rotate(down);candidate.predict(Vec3(-gravity*w.x,-gravity*w.y,gravity*(w.z-1)),dt);}
            if(a[8]){
                uint32_t stamp=uint32_t(a[9]);
                if(p.newSample(0,stamp,now,120)){
                    p.nav.range(float(a[10]),p.attitude.q.down_body().z,stamp);
                    if(index==0&&a[10]>=.04&&a[10]<=4&&p.attitude.q.down_body().z>=.7f)candidate.observeHeight(float(a[10])*p.attitude.q.down_body().z,true,stamp);
                }
            }
            if(a[11]){
                uint32_t stamp=uint32_t(a[12]);
                if(p.newSample(1,stamp,now,200)){
                    p.nav.barometer(float(a[13]),stamp);
                    if(index==0)candidate.observeHeight(float(a[13]),false,stamp);
                }
            }
            if(a[14]){
                uint32_t stamp=uint32_t(a[15]);Vec3 rotationGyro;
                uint32_t previousFlow=p.observationTime[2];bool hadFlow=p.observationSeen[2];
                bool newFlow=p.newSample(2,stamp,now,100);
                if(newFlow&&hadFlow&&float(stamp-previousFlow)>float(a[22])*1000+1){
                    p.flow.gap();if(index==0)candidateFlow.gap();
                }
                if(newFlow&&history.mean(stamp,float(a[22])*1000,uint16_t(delay),rotationGyro.x,rotationGyro.y)){
                    FlowSample s;s.dx=int16_t(a[16]);s.dy=int16_t(a[17]);s.quality=uint8_t(a[18]);s.observation=uint8_t(a[19]);s.motion=uint8_t(a[20]);s.shutter=uint32_t(a[21]);
                    s.dt=float(a[22]);s.height=p.nav.height.position;s.tilt_cos=p.attitude.q.down_body().z;
                    s.range_age=p.nav.hasTof?float(now-p.nav.tof_ms)*.001f:1.e6f;s.gyro=rotationGyro;
                    float yaw=p.attitude.q.euler().z;
                    if(p.flow.update(s,yaw))p.nav.flow(p.flow.filtered,yaw,p.flow.variance,stamp);
                    if(index==0){s.height=candidate.p.z;s.range_age=candidate.seen_range?float(now-candidate.range_ms)*.001f:1.e6f;
                        if(candidateFlow.update(s,yaw))candidate.observeFlow(to_world(candidateFlow.filtered,yaw),stamp);}
                }else if(newFlow){++p.rejectedTime;p.flow.gap();if(index==0)candidateFlow.gap();}
            }
            if(a[28]){
                Vec3 z{float(a[30]),float(a[31]),float(a[32])};uint32_t stamp=uint32_t(a[29]);float variance=float(a[33]);
                p.nav.external(z,variance,stamp,now);
                if(index==0){
                    Vec3 innovation=z-candidate.p;
                    if(fresh(now,stamp,100)&&(!candidate.externalSeen||int32_t(stamp-candidate.ext_ms)>0)&&variance>=.0001f&&variance<=1&&innovation.norm()<2){
                        candidate.p=candidate.p+innovation*.25f;candidate.externalSeen=true;candidate.ext_ms=stamp;
                    }
                    else ++extCandidateRejected;
                }
            }
        }
        ns+=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-before).count();
        for(auto& p:pipe){Vec3 xyz=p.nav.position(),v=p.nav.velocity(),e=p.attitude.q.euler();
            std::printf("%.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %u %u %.9g %.9g %.9g ",xyz.x,xyz.y,xyz.z,v.x,v.y,v.z,e.x,e.y,e.z,
                p.nav.valid_xy(now)?1:0,p.nav.valid_z(now)?1:0,p.nav.x.bias,p.nav.y.bias,p.nav.height.bias);
        }
        std::printf("%.9g %.9g %.9g %.9g %.9g %.9g %u %u %u\n",candidate.p.x,candidate.p.y,candidate.p.z,candidate.v.x,candidate.v.y,candidate.v.z,
            candidate.flow&&fresh(now,candidate.flow_ms,200)?1:0,candidate.height&&fresh(now,candidate.heightTime,200)?1:0,magAccepted?1:0);
        ++rows;
    }
    if(!rows)return 5;
    std::fprintf(stderr,"{\"samples\":%u,\"host_total_ns\":%lld,\"pipeline_state_bytes\":%zu,\"fixed_gain_state_bytes\":%zu,\"pipelines\":[",rows,ns,sizeof(Pipeline),sizeof(candidate));
    for(unsigned i=0;i<2;++i){auto& p=pipe[i];std::fprintf(stderr,"%s{\"time_rejected\":%u,\"flow_rejected\":%u,\"range_rejected\":%u,\"external_rejected\":%u,\"magnetic_rejected\":%u,\"acceleration_rejected\":%u,\"gyro_rejected\":%u}",
        i?",":"",p.rejectedTime,p.flow.rejected+p.nav.rej_flow,p.nav.rej_range,p.nav.rej_ext,p.attitude.rej_mag,p.attitude.rej_acc,p.attitude.rej_gyro);}
    std::fprintf(stderr,"],\"candidate_flow_rejected\":%u,\"candidate_external_rejected\":%u}\n",candidateFlow.rejected,extCandidateRejected);
    return 0;
}
