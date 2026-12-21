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

static void update (PID_t *s, float dt, float diff_hz) {
    Pid pid;
    load_pid (pid, *s);
    pid.config.diff_hz = diff_hz;
    pid.deriv = s->Derivative;
    pid.prev_meas = s->PreviousActual;
    pid.primed = s->Primed != 0;

    s->Out = pid.update (s->Target, s->Actual, dt);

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
        PID_Init (&p);
    }
}

void PID_ResetBank (ControlBank *bank, float heading) {
    for (unsigned i = 0; i < LoopCount; ++i) PID_Init (&bank->axis[i]);
    bank->axis[AngleYaw].Target = heading;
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
    for (unsigned i = 0; i < 3; ++i) PID_Update (&p[RateRoll + i], .002f);
    float roll_ff = p[AngleRoll].Target * .1f, pitch_ff = p[AnglePitch].Target * .1f;
    float u[4];
    g9::quad_demands (float (collective), p[RateRoll].Out + roll_ff, p[RatePitch].Out + pitch_ff,
                      p[RateYaw].Out, u);
    for (unsigned i = 0; i < 4; ++i)
        pwm[i] = g9::finite (u[i]) ? int16_t (g9::clamp (u[i], 0, 100)) : 0;
    // Feed back the quantized actuator result, excluding feed-forward.
    g9::Vec3 actual = g9::quad_axes (pwm);
    G9_PID_Track (&p[RateRoll], actual.x - roll_ff, .002f);
    G9_PID_Track (&p[RatePitch], actual.y - pitch_ff, .002f);
    G9_PID_Track (&p[RateYaw], actual.z, .002f);
}

void PID_Horizontal (ControlBank *bank, float forward, float right) {
    PID_t *p = bank->axis;
    p[SpeedForward].Actual = forward;
    p[SpeedRight].Actual = right;
    PID_UpdateVel (&p[SpeedForward]);
    PID_UpdateVel (&p[SpeedRight]);
    p[AnglePitch].Target = -p[SpeedForward].Out;
    p[AngleRoll].Target = p[SpeedRight].Out;
}

int16_t PID_Climb (ControlBank *bank, float climb, int16_t ceiling) {
    PID_t& p = bank->axis[SpeedClimb];
    p.Actual = climb;
    p.OutMax = float (ceiling);
    PID_UpdateVel (&p);
    return int16_t (p.Out);
}
