#include "PID.h"
#include "Core/Control.hpp"

using g9::Pid;
using g9::PidConfig;

// Keep C storage POD. The core owns integration, derivative filtering and anti-windup.
static void load_pid (Pid& pid, const PID_t& s) {
    pid.config = PidConfig (s.Kp, s.Ki, s.Kd, s.OutMin, s.OutMax);
    pid.sum_i = s.Integral;
    pid.output = s.Out;
}

void PID_Init (PID_t *s) {
    s->Target = s->Actual = s->Out = 0;
    s->Integral = 0;
    s->PreviousActual = s->Derivative = 0;
    s->Primed = 0;
}

static void update (PID_t *s, float dt, float diff_hz, float trim_gain = 0,
                    float trim_limit = 0, bool integrate = true, float boost = 0,
                    float output_limit = 0, bool launch = false) {
    Pid pid;
    load_pid (pid, *s);
    pid.config.diff_hz = diff_hz;
    pid.deriv = s->Derivative;
    pid.prev_meas = s->PreviousActual;
    pid.primed = s->Primed != 0;

    if (launch) {
        pid.config.kp = .04f;
        pid.config.ki = .6f;
        pid.config.kd = .0016f;
    } else {
        pid.config.kp += boost;
        pid.config.ki += trim_gain;
    }
    if (output_limit > 0) {
        pid.config.max_val = output_limit;
        pid.config.min_val = -output_limit;
    }
    s->Out = pid.update (s->Target, s->Actual, dt, integrate, trim_limit);

    s->Integral = pid.sum_i;
    s->PreviousActual = pid.prev_meas;
    s->Derivative = pid.deriv;
    s->Primed = pid.primed;
}

void PID_Update (PID_t *s, float dt) {
    update (s, dt, 20.0f);
}

void PID_UpdateVel (PID_t *s) {
    // One decade below the 125 Hz update rate; only D sees this filter.
    update (s, .008f, 12.5f);
}

void G9_PID_Track (PID_t *s, float applied, float dt) {
    Pid pid;
    load_pid (pid, *s);
    pid.track (applied, dt);
    s->Integral = pid.sum_i;
}

// Parameter IDs 96..122, telemetry and the scope all follow LoopId order.
void PID_Configure (ControlBank *bank, const float gains[27]) {
    static const int16_t limits[LoopCount] = {100, 100, 100, 1000, 1000, 1000, 10, 10, 100};
    for (unsigned i = 0; i < LoopCount; ++i) {
        PID_t& p = bank->axis[i];
        p.Kp = gains[i * 3];
        p.Ki = gains[i * 3 + 1];
        p.Kd = gains[i * 3 + 2];
        p.OutMax = limits[i];
        p.OutMin = -p.OutMax;
    }
    PID_ResetBank (bank, 0);
}

void PID_ResetBank (ControlBank *bank, float heading) {
    bank->clipped = 0;
    bank->pos_mode = 0;
    bank->launch = 0;
    bank->trim[0] = bank->trim[1] = bank->trim_travel = 0;
    memset (bank->remainder, 0, sizeof (bank->remainder));
    for (unsigned i = 0; i < LoopCount; ++i) PID_Init (&bank->axis[i]);
    bank->axis[AngleYaw].Target = heading;
}

void PID_BeginLaunch (ControlBank *bank) {
    for (unsigned i = RateRoll; i <= RatePitch; ++i) {
        const PID_t& rate = bank->axis[i];
        if (rate.Kp == .055f && rate.Ki == .04f && rate.Kd == .0012f)
            bank->launch |= uint8_t (1U << i);
    }
}

static const float LaunchTrimTravel = 6;

void PID_EndLaunch (ControlBank *bank) {
    for (unsigned i = RateRoll; i <= RatePitch; ++i) {
        if (!(bank->launch & (1U << i))) continue;
        PID_t& rate = bank->axis[i];
        // Keep the learned torque while still off level. When returning
        // faster than requested, shed the excess in proportion to speed.
        float weight = 0;
        if (bank->trim_travel >= LaunchTrimTravel && rate.Target * rate.Integral > 0) {
            weight = .75f;
            if (fabsf (rate.Actual) > fabsf (rate.Target) && rate.Target * rate.Actual > 0)
                weight *= rate.Target / rate.Actual;
        }
        rate.Integral = bank->trim[i] + weight * (rate.Integral - bank->trim[i]);
    }
    bank->launch = 0;
}

void PID_Angles (ControlBank *bank, float roll, float pitch, float yaw, float stick) {
    PID_t *p = bank->axis;
    PID_t& heading = p[AngleYaw];
    p[AngleRoll].Actual = roll;
    p[AnglePitch].Actual = pitch;
    heading.Actual = yaw;
    if (heading.Target - yaw < -180) heading.Actual -= 360;
    if (heading.Target - yaw > 180) heading.Actual += 360;
    for (unsigned i = 0; i < 3; ++i) {
        PID_Update (&p[AngleRoll + i], .004f);
        p[RateRoll + i].Target = p[AngleRoll + i].Out;
    }
    heading.Target += stick * 1.8f * .004f;
    if (heading.Target > 180) heading.Target -= 360;
    if (heading.Target < -180) heading.Target += 360;
}

void PID_Rates (ControlBank *bank, float gx, float gy, float gz, int16_t collective,
                int16_t pwm[4]) {
    PID_t *p = bank->axis;
    p[RateRoll].Actual = gx;
    p[RatePitch].Actual = gy;
    p[RateYaw].Actual = gz;
    float travel = 0;
    for (unsigned i = RateRoll; i <= RatePitch; ++i) {
        PID_t& rate = p[i];
        bool loaded = collective >= 30 && collective < 90;
        bool start = (bank->launch & (1U << i)) != 0;
        float before = rate.Integral;
        update (&rate, .002f, 20, 0, 6, loaded && !bank->clipped, 0, 0, start);
        if (start) {
            // Transfer only the slow trim. At 2.1 Hz this pole passes 29%
            // of the oscillatory component, while preserving DC bias.
            bank->trim[i] += .008f * (rate.Integral - bank->trim[i]);
            travel = fmaxf (travel, fabsf (rate.Integral - before));
        }
    }
    // One integral limit of travel, including reversals. No re-entry
    // on later gyro zero crossings or temporary sensor loss.
    if (bank->launch) {
        bank->trim_travel += travel;
        if (bank->trim_travel >= LaunchTrimTravel) PID_EndLaunch (bank);
    }
    PID_Update (&p[RateYaw], .002f);
    float u[4];
    g9::quad_demands (float (collective), p[RateRoll].Out, p[RatePitch].Out, p[RateYaw].Out, u);
    // Above the usual 90% ceiling, preserve attitude authority by
    // lowering the common component when a motor needs positive trim.
    if (collective > 90) {
        float peak = fmaxf (fmaxf (u[0], u[1]), fmaxf (u[2], u[3]));
        float shift = g9::clamp (peak - 100, 0, float (collective - 90));
        for (unsigned i = 0; i < 4; ++i) u[i] -= shift;
    }
    bool clipped = false;
    for (unsigned i = 0; i < 4; ++i) {
        float applied = g9::finite (u[i]) ? g9::clamp (u[i], 0, 100) : 0;
        if (applied != u[i]) clipped = true;
        u[i] = applied;
        // Preserve fractional requests in the time average. Never replay
        // clipped effort or transfer one motor's residual to another.
        bool active = applied > 0 && applied < 100 && collective > 0;
        float demand = applied + (active ? bank->remainder[i] : 0);
        pwm[i] = int16_t (demand + .5f);
        bank->remainder[i] = active ? demand - pwm[i] : 0;
    }
    bank->clipped = clipped;
    if (clipped) {
        g9::Vec3 actual = g9::quad_axes (u);
        G9_PID_Track (&p[RateRoll], actual.x, .002f);
        G9_PID_Track (&p[RatePitch], actual.y, .002f);
        G9_PID_Track (&p[RateYaw], actual.z, .002f);
        for (unsigned i = RateRoll; i <= RatePitch; ++i)
            p[i].Integral = g9::clamp (p[i].Integral, -6, 6);
    }
}

void PID_Horizontal (ControlBank *bank, float forward, float right, uint8_t learn, float limit_deg) {
    PID_t *p = bank->axis;
    p[SpeedForward].Actual = forward;
    p[SpeedRight].Actual = right;
    for (unsigned i = SpeedForward; i <= SpeedRight; ++i) {
        PID_t& speed = p[i];
        float previous = speed.Out;
        // Resume from the angle actually requested during the dropout.
        if (bank->pos_mode && !speed.Primed)
            previous = i == SpeedRight ? p[AngleRoll].Target : -p[AnglePitch].Target;
        bool tracking = learn && !bank->clipped && fabsf (speed.Target) < 10 &&
                        fabsf (speed.Actual) < 120;
        float extra = tracking ? g9::clamp (10 * speed.Ki, 0, .01f) : 0;
        // At rest 120 controller units correspond to about 0.32 m/s.
        float boost = tracking ? g9::clamp (.02f - speed.Kp, 0, speed.Kp / 3) : 0;
        // Both sources of POS velocity commands use the same gain.
        if (bank->pos_mode)
            boost = speed.Kp * (float (ManualTilt) / (FullSpeedUnits * .02f) - 1);
        bool integrate = learn && !bank->clipped;
        bank->applied_kp[i - SpeedForward] = speed.Kp + boost;
        bank->applied_ki[i - SpeedForward] = integrate ? speed.Ki + extra : 0;
        update (&speed, .008f, 12.5f, extra, 1.5f, integrate, boost, limit_deg);
        if (speed.Primed) {
            const float step = ManualTiltRate * .008f;
            float applied = previous + g9::clamp (speed.Out - previous, -step, step);
            speed.Out = g9::clamp (applied, -limit_deg, limit_deg);
        }
    }
    p[AnglePitch].Target = -p[SpeedForward].Out;
    p[AngleRoll].Target = p[SpeedRight].Out;
}

int16_t PID_Climb (ControlBank *bank, float climb, int16_t ceiling) {
    PID_t& p = bank->axis[SpeedClimb];
    p.Actual = climb;
    // A transient rise-rate ceiling may be below the learned equilibrium.
    // Let negative error unwind it, but never integrate farther into the
    // limit. Apply the actual ceiling to the motor request on every tick.
    p.OutMax = fmaxf (float (ceiling), p.Integral);
    PID_UpdateVel (&p);
    p.OutMax = float (ceiling);
    p.Out = fminf (p.Out, p.OutMax);
    return int16_t (p.Out);
}
