#ifndef G9_FLIGHT_SUPERVISOR_H
#define G9_FLIGHT_SUPERVISOR_H

#include <stdint.h>
#include "Pair.h"

/* Board-independent policy. Only the TIM1 owner submits events. Time in ms,
 * heights in metres. The old three-state status is a projection of phase. */
enum RunStatus { STATE_STOP, STATE_READY, STATE_RUNNING };

enum PilotMode { MODE_STAB, MODE_ALT, MODE_POS };

enum StopCause {
    StopNone,
    StopDeadline,
    StopNavAge,
    StopNavSubmit,
    StopImu,
    StopAttitude,
    StopTilt,
    StopVertical,
    StopRc,
    StopLanding,
    StopLowLanding,
    StopRcLanding,
    StopRemote,
    StopStation,
    StopMission,
    StopService
};

enum {
    LaunchMax = 80,
    AutoLaunchMax = 88,
    AutoLaunchStep = 2, /* percentage points per 8 ms climb update */
    FlightMax = 90,
    BlindDutyBudget = LaunchMax * LaunchMax * 1300,
    RawBaroMs = 64,
    RawRangeMs = 100,
    SafeLandMs = 30000,
    LimitedMs = 2000,
    ContactTicks = 63,
    LimitedMax = 30
};

typedef struct {
    uint32_t entered_ms, started_ms, blind_duty;
    float pad_baro;
    volatile uint8_t phase, selected, mode, cause, stop;
    uint8_t launch_allowed, contact_ticks, transitions;
    uint8_t auto_launch, takeover, spool_up;
} FlightSupervisor;

typedef struct {
    uint32_t now, baro_age, range_age;
    float height, range, baro, climb;
    int8_t lift;
    uint8_t connected, low, vertical, range_valid, horizontal, mission, landing;
} FlightInput;

static inline uint8_t flight_run (const FlightSupervisor *f) {
    return f->phase < PhaseTakeoff ? f->phase : STATE_RUNNING;
}

static inline void enter_phase (FlightSupervisor *f, uint32_t now, uint8_t phase, uint8_t cause) {
    if (f->phase != phase) {
        f->entered_ms = now;
        ++f->transitions;
        f->contact_ticks = 0;
        f->phase = phase;
    }
    f->cause = cause;
}

static inline void flight_stop (FlightSupervisor *f, uint32_t now, enum StopCause cause) {
    if (f->phase == PhaseStopped) return;
    f->stop = (uint8_t)cause;
    f->mode = f->selected;
    f->launch_allowed = 0;
    enter_phase (f, now, PhaseStopped, f->cause);
}

static inline void flight_prepare (FlightSupervisor *f, uint32_t now) {
    f->stop = StopNone;
    f->takeover = 0;
    enter_phase (f, now, PhaseReady, CauseNone);
}

static inline void flight_start (FlightSupervisor *f, uint32_t now, uint8_t autonomous,
                                 uint8_t blind, float baro) {
    f->started_ms = now;
    f->blind_duty = 0;
    f->pad_baro = baro;
    f->mode = autonomous ? MODE_POS : f->selected;
    f->launch_allowed = f->mode != MODE_STAB && blind;
    f->auto_launch = autonomous && blind;
    f->spool_up = autonomous;
    enter_phase (f, now, PhaseTakeoff, CauseNone);
}

static inline uint8_t flight_protected (const FlightSupervisor *f) {
    return f->phase == PhaseLimited || f->phase == PhaseSafeLand || f->phase == PhaseInertial;
}

/* A held stick is never permission to enter direct throttle. Only a liftoff
 * starting in a live range blind zone can use inertial velocity.
 * connected already applies the configured RC watchdog (parameter 16).
 * The initial 32 ms exclude publications from the pre-launch datum. */
static inline uint8_t can_bridge (const FlightSupervisor *f, const FlightInput *in) {
    uint8_t request = f->auto_launch ? in->mission && !in->landing : in->lift > 10;
    return f->launch_allowed && in->connected && !in->low && request &&
           in->baro_age <= RawBaroMs && in->range_age <= RawRangeMs &&
           in->range >= 0 && in->range < .20f && in->height >= -.10f && in->height < .15f &&
           in->climb > -.6f && in->climb < .8f &&
           (f->phase == PhaseInertial || in->baro < f->pad_baro - .20f);
}

/* Priority after hardware interlocks and STOP: latched protection, Z loss,
 * link/power, mission, pilot. Returns a terminal cause, never writes PWM. */
static inline enum StopCause flight_step (FlightSupervisor *f, const FlightInput *in) {
    uint32_t now = in->now;
    if (f->phase == PhaseReady && !in->connected) return StopRc;
    if (flight_run (f) != STATE_RUNNING) return StopNone;
    if (f->phase == PhaseLimited) {
        if (now - f->entered_ms < LimitedMs) return StopNone;
        if (f->cause == CauseRadio) return StopRc;
        return f->cause == CauseBattery ? StopLowLanding : StopVertical;
    }

    uint32_t age = now - f->started_ms;
    /* Blind starts have no recent accepted range at arming. Never promote
     * an expired observation, a baro-only estimate or elapsed time to a fix. */
    if (in->range_valid || f->mode == MODE_STAB) f->launch_allowed = 0;
    if (f->launch_allowed &&
        (f->blind_duty >= BlindDutyBudget || in->range >= .20f ||
         (age > 32 && (in->height < -.10f || in->height >= .15f ||
                       in->climb <= -.6f || in->climb >= .8f)) ||
         (f->auto_launch && in->connected && !in->low && (in->landing || !in->mission)))) {
        f->launch_allowed = 0;
        enter_phase (f, now, PhaseLimited, in->low ? CauseBattery :
                     !in->connected ? CauseRadio : CauseVertical);
        return StopNone;
    }
    if (f->mode != MODE_STAB && !in->vertical) {
        if (can_bridge (f, in)) {
            enter_phase (f, now, PhaseInertial, CausePressure);
            return StopNone;
        }
        f->launch_allowed = 0;
        enter_phase (f, now, PhaseLimited, in->low ? CauseBattery :
                     !in->connected ? CauseRadio : CauseVertical);
        return StopNone;
    }
    if (!in->connected || in->low || f->phase == PhaseSafeLand) {
        f->launch_allowed = 0;
        if (f->phase == PhaseSafeLand) {
            if (now - f->entered_ms >= SafeLandMs) enter_phase (f, now, PhaseLimited, f->cause);
        } else
            enter_phase (f, now, f->mode == MODE_STAB ? PhaseLimited : PhaseSafeLand,
                         in->low ? CauseBattery : CauseRadio);
        return StopNone;
    }

    // Optical availability changes the feedback source, not the selected
    // pilot mode. Reacquisition clears the indication without a key press.
    uint8_t reason = !in->mission && f->mode == MODE_POS && !in->horizontal &&
                     in->height > .20f ? CauseHorizontal : CauseNone;
    if (in->landing || (!in->mission && (f->mode == MODE_STAB ? in->lift <= 0 : in->lift < 0))) {
        f->launch_allowed = 0;
        enter_phase (f, now, PhaseDescent, in->landing ? CauseMission : reason);
    } else if ((f->phase == PhaseTakeoff || f->phase == PhaseInertial) &&
               (f->launch_allowed || age <= 32 || in->height < .15f)) {
        enter_phase (f, now, PhaseTakeoff, reason);
    } else {
        enter_phase (f, now, PhaseFlight, reason);
    }
    return StopNone;
}

/* Called only on the 125 Hz navigation tick. A hover correction is not a
 * landing request. Autonomous touchdown is owned by Mission::descend. */
static inline enum StopCause flight_contact (FlightSupervisor *f, uint8_t contact) {
    if (!contact || (f->phase != PhaseDescent && f->phase != PhaseSafeLand)) {
        f->contact_ticks = 0;
        return StopNone;
    }
    if (++f->contact_ticks < ContactTicks) return StopNone;
    return f->cause == CauseBattery ? StopLowLanding
           : f->cause == CauseRadio ? StopRcLanding
                                    : StopLanding;
}

#endif
