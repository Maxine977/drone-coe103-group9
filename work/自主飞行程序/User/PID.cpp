#include "PID.h"
#include "Core/Control.hpp"

using g9::Pid;
using g9::PidConfig;

// C stores the accumulated error. The controller stores its contribution to output.
static void load_pid (Pid& pid, const PID_t& s) {
    pid.config = PidConfig (s.Kp, s.Ki, s.Kd, s.OutMin, s.OutMax);
    pid.sum_i = s.ErrorInt * s.Ki;
    pid.output = s.Out;
}

static float read_sum (const Pid& pid, float ki) {
    return ki > 0 ? pid.sum_i / ki : 0;
}

void PID_Init (PID_t *s) {
    s->Target = s->Actual = s->Out = 0;
    s->Error0 = s->Error1 = s->ErrorInt = 0;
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

    s->Error1 = s->Error0;
    s->Error0 = s->Target - s->Actual;
    s->Out = pid.update (s->Target, s->Actual, dt);

    s->ErrorInt = read_sum (pid, s->Ki);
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
    s->ErrorInt = read_sum (pid, s->Ki);
}
