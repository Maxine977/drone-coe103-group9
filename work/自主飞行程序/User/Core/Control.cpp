#include "Control.hpp"

namespace g9 {
void Pid::reset (float meas, float init_out) {
    sum_i = deriv = 0;
    output = init_out;
    prev_meas = meas;
    primed = false;
}

float Pid::update (float target, float meas, float dt, bool sum_on, float integral_limit) {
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
    if (config.kd != 0) {
        float raw = primed ? -(meas - prev_meas) / dt : 0;
        float alpha = config.diff_hz > 0 ? dt / (dt + 1 / (2 * pi * config.diff_hz)) : 1;
        deriv += alpha * (raw - deriv);
    } else
        deriv = 0;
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
    if (integral_limit > 0) sum_i = clamp (sum_i, -integral_limit, integral_limit);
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
    float u[4];
    quad_demands (t, r, p, y, u);
    for (unsigned i = 0; i < 4; ++i) {
        o.motor[i] = clamp (u[i], 0, 100);
        if (o.motor[i] != u[i]) o.saturated = true;
    }
    o.throttle = (o.motor[0] + o.motor[1] + o.motor[2] + o.motor[3]) * .25f;
    Vec3 actual = quad_axes (o.motor);
    o.roll = actual.x;
    o.pitch = actual.y;
    o.yaw = actual.z;
    return o;
}

bool PositionConfig::valid () const {
    return finite (kp) && kp > 0 && kp <= 5 && finite (speed) && speed > 0 &&
           speed <= MissionMaxSpeed && finite (acc) && acc >= .05f && acc <= 1 &&
           finite (climb) && climb > 0 && climb <= MissionMaxSpeed &&
           finite (descent) && descent > 0 && descent <= MissionMaxSpeed &&
           finite (alt_kp) && alt_kp > 0 && alt_kp <= 5;
}

// Solve |request| = v + K*v^2/(2a), preserving sign near zero.
static float approach_speed (float request, float k, float acc) {
    return 2 * request / (1 + sqrtf (1 + 2 * k * fabsf (request) / acc));
}

// Keep the same velocity damping when a waypoint changes from dwell to turn.
static Vec3 capture_velocity (const Vec3& error, const Vec3& velocity, const PositionConfig& cfg) {
    return limit (Vec3 (1.6f * cfg.kp * error.x - 0.8f * velocity.x,
                        1.6f * cfg.kp * error.y - 0.8f * velocity.y, 0), cfg.speed);
}

bool PositionControl::update (const Vec3& p, const Vec3& target, float yaw, float dt,
                              const Vec3* velocity, const Vec3* leg_start, bool joining,
                              PositionResponse response) {
    if (!p.valid () || !target.valid () || !finite (yaw) || !finite (dt) || dt <= 0 || dt > .05f ||
        !config.valid () || (velocity && !velocity->valid ()) || (leg_start && !leg_start->valid ())) {
        reset ();
        return false;
    }

    Vec3 e = target - p;
    Vec3 goal (e.x, e.y, 0);
    float length = leg_start ? planar_distance (target, *leg_start) : 0;
    // D on measured velocity avoids differentiating optical position fixes.
    // For v' = b*(cmd-v), s^2 + b*(1+D)*s + b*K has a double root
    // when D = 2*sqrt(K/b)-1. The nominal speed gain is 2.41 /s.
    const float k = 3 * config.kp;
    const float damping = fmaxf (0, 2 * sqrtf (k / 2.41f) - 1);
    const float correction = .375f * k;
    if (length > .001f && velocity) {
        Vec3 along ((target.x - leg_start->x) / length, (target.y - leg_start->y) / length, 0);
        Vec3 side (-along.y, along.x, 0);
        float cross = approach_speed (k * e.dot (side) - damping * velocity->dot (side),
                                      response == FastRecovery ? correction : .75f * k, config.acc);
        // At the largest cross-track errors leave room for forward progress
        // (lateral:forward = 2:1). Do not force motion past the centre.
        const float lateral = .89442719f * config.speed;
        cross = clamp (cross, -lateral, lateral);
        float room = sqrtf (fmaxf (0, config.speed * config.speed - cross * cross));
        // Budget for the lag between velocity command and actual braking.
        // At 0.4 m/s and 0.3 m/s^2 this reserves another 18 cm.
        float closing = velocity->dot (along);
        // Include command/airframe delay on the later legs. A speed error
        // at a corner still needs braking before the near-point blend.
        float stop_distance = closing * fabsf (closing) / config.acc;
        if (response == FastRecovery) e = e - along * (.5f * stop_distance);
        float remaining = e.dot (along) - .65f * stop_distance;
        float forward = approach_speed (k * remaining - damping * closing, k, config.acc);
        goal = side * cross + along * clamp (forward, -room, room);
        // At the corner, brake tangential motion even when the radial
        // pull is limited. Blend over 20 cm so the next leg stays smooth.
        float radius = planar_distance (target, p);
        if (radius < .5f) {
            Vec3 capture = capture_velocity (e, *velocity, config);
            goal = goal + (capture - goal) *
                              clamp ((.5f - radius) * 5, 0, 1);
        }
        if (joining) {
            // Keep the pad correction, except for motion away from the first waypoint.
            float previous = world_cmd.dot (along);
            if (previous * e.dot (along) < 0) world_cmd = world_cmd - along * previous;
        }
    } else if (velocity && response == FastRecovery) {
        goal = capture_velocity (e, *velocity, config);
    } else if (velocity) {
        // Pad hold has no preferred axis.
        Vec3 request = goal * k - Vec3 (velocity->x, velocity->y, 0) * damping;
        goal = limit (request, fminf (config.speed, approach_speed (request.norm (), k, config.acc)));
    } else {
        // Touchdown keeps the original position-only law.
        float brake = sqrtf (2 * config.acc * goal.norm ());
        goal = limit (goal * config.kp, fminf (config.speed, brake));
    }
    Vec3 delta = limit (goal - Vec3 (world_cmd.x, world_cmd.y, 0), config.acc * dt);
    world_cmd.x += delta.x;
    world_cmd.y += delta.y;

    float vh = clamp (e.z * config.alt_kp, -config.descent, config.climb);
    world_cmd.z += clamp (vh - world_cmd.z, -config.acc * dt, config.acc * dt);
    world_cmd = limit (world_cmd, MissionMaxSpeed);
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
