#ifndef G9_FACTORY_NAVIGATION_HPP
#define G9_FACTORY_NAVIGATION_HPP
#include "Baseline.hpp"
namespace g9 {
/* Reproduction only: factory units, gains, clipping, stale-range reuse and
   ordering retained. Not the improved navigation or a flight-mode option. */
class BaselineNavigation {
public:
    BaselineNavigation(){reset();}
    void reset();
    void step(const float in[18],float out[23]);
private:
    float a[3],height,position,velocity,bias,downAcceleration,baroOffset,baroHeight,laserHeight;
    float forwardVelocity,rightVelocity,forwardAcceleration,rightAcceleration,forwardBias,rightBias;
    float xHistory[3],yHistory[3],heightHistory[3],gxHistory[6],gyHistory[6];
    float forwardLpf,rightLpf,heightLpf,pitchTarget,rollTarget;
    int16_t throttle;
    uint8_t baroFlag,redefineFlag;
    BaselinePid vertical,forward,right;
};
}
#endif
