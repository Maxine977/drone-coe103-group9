#ifndef G9_BASELINE_HPP
#define G9_BASELINE_HPP
#include "Math.hpp"

namespace g9 {
// Deliberately retains factory arithmetic, including sequential quaternion updates.
// Reference only; improvements live in Attitude/Pid and are tested separately.
class BaselineAttitude {
public:
    Quaternion q;
    Vec3 integral;
    void seed (const Vec3& down);
    Vec3 update (Vec3 down, Vec3 deg_sec, float dt);
};

struct BaselinePid {
    float target, actual, out, kp, ki, kd, error0, error1, integral, maximum, minimum;
    void reset ();
    float update (float dt);
};

void base_mix (float throttle, float roll, float pitch, float yaw, int16_t pwm[4]);
}
#endif
