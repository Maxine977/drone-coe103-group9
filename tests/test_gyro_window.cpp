#include "Flow.hpp"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <cstring>
using namespace g9;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){std::fprintf(stderr,"FAIL gyro window line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static bool near(float a,float b,float tolerance=.00001f){return std::fabs(a-b)<=tolerance;}
int main(int argc,char **argv){
    if(argc==2&&std::strcmp(argv[1],"--vectors")==0){
        GyroWindow history;
        for(unsigned t=0;t<=250;t+=2)if(t<150||t>162)history.push(t,std::sin(float(t)*.001f*17),1-float(t)*.001f*.5f);
        const unsigned times[6]={6,250,251,252,253,254},windows[4]={2,8,32,50};
        for(unsigned i=0;i<6;++i)for(unsigned d=0;d<=80;d+=8)for(unsigned w=0;w<4;++w){
            float x=123,y=-123;bool good=history.mean(times[i],float(windows[w]),uint16_t(d),x,y);
            std::printf("%u %u %u %u %.9g %.9g\n",times[i],windows[w],d,good?1U:0U,x,y);
        }
        return 0;
    }

    GyroWindow h;float x=123,y=-123,z=100;
    BoardGyro board;
    for(unsigned t=0;t<=400;t+=2)
        CHECK(board.push(uint32_t(0xffffff00UL+t),1,2,.005f*t-1));
    CHECK(board.mean(144,50,80,x,y,&z,true)&&near(z,.475f));
    CHECK(!board.mean(145,8,0,x,y,&z,true)&&near(z,.475f));
    CHECK(!board.push(146,0,0,std::numeric_limits<float>::quiet_NaN()));
    CHECK(!board.mean(144,8,48,x,y,&z)&&near(z,.475f));
    x=123;y=-123;
    CHECK(!h.mean(0,8,48,x,y)&&x==123&&y==-123);
    for(unsigned t=0;t<=1000;t+=2)CHECK(h.push(t,float(t)*.001f,2-float(t)*.002f));
    // Analytic integral of a ramp, including endpoints between samples and
    // longest configured delay/window after several ring-buffer revolutions.
    for(unsigned delay=0;delay<=80;delay+=8)for(unsigned window=2;window<=50;++window){
        CHECK(h.mean(999,float(window),uint16_t(delay),x,y));
        float midpoint=(999-float(delay)-float(window)*.5f)*.001f;
        CHECK(near(x,midpoint)&&near(y,2-2*midpoint));
    }
    CHECK(!h.push(1000,20,20));CHECK(!h.push(998,20,20));
    CHECK(h.mean(1001,8,0,x,y));CHECK(near(x,.997f-.0000625f)); // 1ms held newest tail
    CHECK(!h.mean(1003,8,0,x,y));
    CHECK(!h.mean(1000,1,0,x,y));CHECK(!h.mean(1000,51,0,x,y));CHECK(!h.mean(1000,8,81,x,y));
    h.reset();CHECK(!h.mean(1000,8,0,x,y));
    for(unsigned t=0;t<=200;++t)CHECK(h.push(t,float(t)*.001f,0));
    CHECK(h.mean(200,50,80,x,y)&&near(x,.095f)); // capacity also covers 1kHz input
    CHECK(!h.mean(100,50,80,x,y)); // oldest overwritten, no back extrapolation
    h.reset();
    for(unsigned t=0;t<=200;t+=2)if(t<80||t>90)CHECK(h.push(t,1,-2));
    CHECK(h.mean(200,8,48,x,y)&&x==1&&y==-2); // old gap outside query is irrelevant
    x=123;y=-123;CHECK(!h.mean(140,16,48,x,y)&&x==123&&y==-123);
    CHECK(!h.push(202,std::numeric_limits<float>::quiet_NaN(),0));CHECK(!h.mean(200,8,48,x,y));
    h.reset();for(unsigned t=0;t<=200;t+=2)CHECK(h.push(uint32_t(0xffffffc0UL+t),float(t)*.001f,0));
    CHECK(h.mean(uint32_t(0xffffffc0UL+200),32,48,x,y)&&near(x,.136f)); // clock wrap
    h.reset();const float omega=2*pi/.1f;
    for(unsigned t=0;t<=1000;t+=2)CHECK(h.push(t,.6f*std::sin(omega*float(t)*.001f),0));
    const unsigned windows[4]={2,8,32,50};
    for(unsigned i=0;i<4;++i){float w=float(windows[i])*.001f,end=.952f;
        CHECK(h.mean(1000,float(windows[i]),48,x,y));
        float exact=.6f*(std::cos(omega*(end-w))-std::cos(omega*end))/(omega*w);
        CHECK(near(x,exact,.002f));
    }
    // Pure optical rotation: a zero-translation ramp has average gyro 0.88rad/s
    // over [864,896]ms. A single endpoint would incorrectly leave -0.016m/s.
    h.reset();for(unsigned t=0;t<=944;t+=2)CHECK(h.push(t,0,float(t)*.001f));
    CHECK(h.mean(944,32,48,x,y)&&near(y,.88f));
    FlowVelocity flow;flow.config.rad_count=.001f;flow.config.rot_gain=1;
    FlowSample sample;sample.dx=-28;sample.dy=0;sample.quality=100;sample.observation=63;
    sample.motion=128;sample.shutter=100;sample.dt=.032f;sample.height=1;sample.tilt_cos=1;sample.range_age=0;sample.gyro=Vec3(x,y,0);
    CHECK(flow.update(sample));
    // Pure image rotation at the lens implies a translating IMU behind it.
    CHECK(std::fabs(flow.raw.x+1.08f*y*.012f)<1.08f*.006f);
    std::printf("PASS %u gyro integration checks; %lu bytes static state\n",checks,(unsigned long)sizeof(h));return 0;
}
