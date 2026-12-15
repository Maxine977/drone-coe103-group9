/* Fresh process per capture: original C function-local integrals cannot be reset
 * by IMU_InitQuaternion. Do not alter that source to make a comparison easier.
 */
#include "Baseline.hpp"
#include "Estimation.hpp"
extern "C" {
#include "IMU.h"
}
#include <chrono>
#include <cstdio>
#include <cmath>
using Clock=std::chrono::steady_clock;
int main(){
    g9::BaselineAttitude reproduced;g9::Attitude improved;
    float ax,ay,az,gx,gy,gz,dt,roll=0,pitch=0,yaw=0;unsigned samples=0;long long elapsed[3]={0,0,0};
    while(std::scanf("%f %f %f %f %f %f %f",&ax,&ay,&az,&gx,&gy,&gz,&dt)==7){
        if(!std::isfinite(ax)||!std::isfinite(ay)||!std::isfinite(az)||!std::isfinite(gx)||!std::isfinite(gy)||!std::isfinite(gz)||dt<=0||dt>.02f)return 2;
        const g9::Vec3 down(ax,ay,az),degrees=g9::Vec3(gx,gy,gz)*(180/g9::pi);
        if(!samples){IMU_InitQuaternion(ax,ay,az);reproduced.seed(down);improved.reset(down);}
        auto before=Clock::now();
        IMU_6Axis_Gyro_Acc(ax,ay,az,degrees.x,degrees.y,degrees.z,&roll,&pitch,&yaw,dt);
        auto after=Clock::now();elapsed[0]+=std::chrono::duration_cast<std::chrono::nanoseconds>(after-before).count();
        before=Clock::now();g9::Vec3 b=reproduced.update(down,degrees,dt);after=Clock::now();
        elapsed[1]+=std::chrono::duration_cast<std::chrono::nanoseconds>(after-before).count();
        before=Clock::now();bool accepted=improved.update(down,g9::Vec3(gx,gy,gz),dt);g9::Vec3 e=improved.q.euler()*(180/g9::pi);after=Clock::now();
        elapsed[2]+=std::chrono::duration_cast<std::chrono::nanoseconds>(after-before).count();
        std::printf("%.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %u %.9g\n",roll,pitch,yaw,b.x,b.y,b.z,e.x,e.y,e.z,accepted?1:0,improved.acc_wgt);
        ++samples;
    }
    if(!std::feof(stdin)||!samples)return 3;
    std::fprintf(stderr,"{\"samples\":%u,\"host_total_ns\":[%lld,%lld,%lld],\"state_bytes\":{\"reproduced\":%zu,\"improved\":%zu}}\n",
                 samples,elapsed[0],elapsed[1],elapsed[2],sizeof(reproduced),sizeof(improved));
    return 0;
}
