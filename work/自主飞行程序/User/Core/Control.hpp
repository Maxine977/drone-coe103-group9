#ifndef G9_CONTROL_HPP
#define G9_CONTROL_HPP
#include "Math.hpp"

namespace g9 {
struct PidConfig {
    float kp, ki, kd, min_val, max_val, diff_hz;

    PidConfig (float p = 0, float i = 0, float d = 0, float lo = -1, float hi = 1, float hz = 20)
        : kp (p), ki (i), kd (d), min_val (lo), max_val (hi), diff_hz (hz) {}
};

class Pid {
public:
    PidConfig config;
    float sum_i, deriv, output;

    Pid () { reset (); }

    void reset (float meas = 0, float init_out = 0);
    float update (float target, float meas, float dt, bool sum_on = true,
                  float integral_limit = 0);
    void track (float applied, float dt); // downstream mixer saturation feedback
    // Exposed for the C ABI state adapter; never shared between controllers.
    float prev_meas;
    bool primed;
};

struct MixResult {
    float motor[4];
    float roll, pitch, yaw, throttle;
    bool saturated;
};

MixResult mix (float throttle, float roll, float pitch, float yaw);

const float MissionMaxSpeed = .4f;

struct PositionConfig {
    float kp, speed, acc, climb, descent, alt_kp;

    PositionConfig ()
        : kp (.8f), speed (MissionMaxSpeed), acc (.3f), climb (MissionMaxSpeed),
          descent (.20f), alt_kp (.8f) {}

    bool valid () const;
};

enum PositionResponse { StandardResponse, FastRecovery };

class PositionControl {
public:
    PositionConfig config;
    Vec3 world_cmd, body_cmd;

    void reset () { world_cmd = body_cmd = Vec3 (); }

    PositionControl () { reset (); }

    bool update (const Vec3& position, const Vec3& target, float yaw, float dt,
                 const Vec3* velocity = 0, const Vec3* leg_start = 0, bool joining = false,
                 PositionResponse response = StandardResponse);
};

float fwd_limit (float range, float margin, float brake, float lag);
}
#endif
