#include "Control.hpp"

namespace g9 {
void Pid::reset (float meas, float init_out) {
    sum_i = deriv = 0;
    output = init_out;
    prev_meas = meas;
    primed = false;
}

float Pid::update (float target, float meas, float dt, bool sum_on) {
    if (!finite (target) || !finite (meas) || !finite (dt) || dt <= 0 || dt > .1f ||
        !finite (config.kp) || !finite (config.ki) || !finite (config.kd) || config.ki < 0 ||
        !finite (config.min_val) || !finite (config.max_val) || config.min_val > config.max_val ||
        !finite (config.diff_hz) || config.diff_hz < 0) {
        reset ();
        return 0;
    }

    float error = target - meas;
    if (!finite (error)) {
        reset ();
        return 0;
    }

    // Differentiate the measurement to avoid a kick on setpoint changes.
    float raw = primed ? -(meas - prev_meas) / dt : 0;
    float alpha = config.diff_hz > 0 ? dt / (dt + 1 / (2 * pi * config.diff_hz)) : 1;
    deriv += alpha * (raw - deriv);
    prev_meas = meas;
    primed = true;

    if (config.ki == 0) sum_i = 0;
    float cand = sum_i + (sum_on ? config.ki * error * dt : 0);
    float pd = config.kp * error + config.kd * deriv;
    float trial = pd + cand;
    if (!finite (pd) || !finite (cand) || !finite (trial)) {
        reset ();
        return 0;
    }

    // Permit unwinding, reject integration pushing further into saturation.
    if (!((trial > config.max_val && error > 0) || (trial < config.min_val && error < 0)))
        sum_i = cand;
    sum_i = clamp (sum_i, config.min_val, config.max_val);
    output = clamp (pd + sum_i, config.min_val, config.max_val);
    return output;
}

void Pid::track (float applied, float dt) {
    if (config.ki > 0 && finite (applied) && finite (dt) && dt > 0 && dt <= .1f)
        sum_i = clamp (sum_i + clamp (5 * dt, 0, 1) * (applied - output), config.min_val,
                       config.max_val);
}

MixResult mix (float t, float r, float p, float y) {
    MixResult o = {{0, 0, 0, 0}, 0, 0, 0, 0, false};
    if (!finite (t) || !finite (r) || !finite (p) || !finite (y)) {
        o.saturated = true;
        return o;
    }
    float u[4] = {t + r + p + y, t - r + p - y, t + r - p - y, t - r - p + y};
    for (unsigned i = 0; i < 4; ++i) {
        o.motor[i] = clamp (u[i], 0, 100);
        if (o.motor[i] != u[i]) o.saturated = true;
    }
    o.throttle = (o.motor[0] + o.motor[1] + o.motor[2] + o.motor[3]) * .25f;
    o.roll = (o.motor[0] - o.motor[1] + o.motor[2] - o.motor[3]) * .25f;
    o.pitch = (o.motor[0] + o.motor[1] - o.motor[2] - o.motor[3]) * .25f;
    o.yaw = (o.motor[0] - o.motor[1] - o.motor[2] + o.motor[3]) * .25f;
    return o;
}

bool PositionConfig::valid () const {
    return finite (kp) && kp > 0 && kp <= 5 && finite (speed) && speed > 0 && speed <= .5f &&
           finite (acc) && acc >= .05f && acc <= 1 && finite (climb) && climb > 0 && climb <= .5f &&
           finite (descent) && descent > 0 && descent <= .5f && finite (alt_kp) && alt_kp > 0 &&
           alt_kp <= 5;
}

bool PositionControl::update (const Vec3& p, const Vec3& target, float yaw, float dt) {
    if (!p.valid () || !target.valid () || !finite (yaw) || !finite (dt) || dt <= 0 || dt > .05f ||
        !config.valid ()) {
        reset ();
        return false;
    }

    // Limit speed by stopping distance, then limit the change per tick.
    Vec3 e = target - p;
    float dist = sqrtf (e.x * e.x + e.y * e.y);
    float vmax = fminf (config.speed, sqrtf (2 * config.acc * dist));
    Vec3 goal = limit (Vec3 (e.x, e.y, 0) * config.kp, vmax);
    Vec3 delta = limit (goal - Vec3 (world_cmd.x, world_cmd.y, 0), config.acc * dt);
    world_cmd.x += delta.x;
    world_cmd.y += delta.y;

    float vh = clamp (e.z * config.alt_kp, -config.descent, config.climb);
    world_cmd.z += clamp (vh - world_cmd.z, -config.acc * dt, config.acc * dt);
    body_cmd = to_body (world_cmd, yaw);
    return true;
}

float fwd_limit (float range, float margin, float brake, float lag) {
    if (!finite (range) || !finite (margin) || !finite (brake) || !finite (lag) || margin < 0 ||
        brake <= 0 || lag < 0)
        return 0;
    float aL = brake * lag;
    return fmaxf (0, sqrtf (aL * aL + 2 * brake * fmaxf (0, range - margin)) - aL);
}
}
