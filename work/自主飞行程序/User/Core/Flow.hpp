#ifndef G9_FLOW_HPP
#define G9_FLOW_HPP
#include "Math.hpp"

namespace g9 {
/* Calibrated body x/y gyro history, indexed by acquisition time. No allocation.
   Capacity covers 80ms delay + 50ms window even at 1kHz. */
class GyroWindow {
public:
    enum { Capacity = 144, MaximumGapMs = 8, MaximumTailMs = 2 };

    GyroWindow () { reset (); }

    void reset () { head = count = 0; }

    bool push (uint32_t time, float gx, float gy);
    // Mean over [opticalTime-delay-windowMs, opticalTime-delay].
    // Piecewise linear between samples; at most 2ms hold at the newest tail.
    // Failure leaves outputs untouched; no extrapolation before oldest sample.
    bool mean (uint32_t opt_ms, float win_ms, uint16_t lag_ms, float& gx, float& gy) const;

private:
    struct Sample {
        uint32_t time;
        float x, y;
    };

    Sample samples[Capacity];
    uint16_t head, count;
};

struct FlowConfig {
    float rad_count, rot_gain, min_alt, max_alt, cut_hz;
    uint8_t min_qual;

    FlowConfig ()
        : rad_count (.002131944f), rot_gain (1.526887f), min_alt (.08f), max_alt (2.5f), cut_hz (8),
          min_qual (25) {}
};

struct FlowSample {
    int16_t dx, dy;
    uint8_t quality, observation, motion;
    uint32_t shutter;
    float dt, height, tilt_cos, range_age;
    Vec3 gyro; // mean body gyro rad/s over the delayed optical interval
};

class FlowVelocity {
public:
    FlowConfig config;
    Vec3 raw, filtered;
    float variance;
    uint32_t accepted, rejected;
    bool primed;

    FlowVelocity () { reset (); }

    void reset () {
        raw = filtered = Vec3 ();
        variance = 1;
        accepted = rejected = 0;
        primed = false;
        filt_yaw = 0;
    }

    void gap () { primed = false; } // retain diagnostic counts; do not blend pre-gap motion

    // raw and filtered are in the CURRENT body heading. Rotate retained filter
    // state before blending so heading changes cannot mix different bases.
    bool update (const FlowSample& s, float yaw = 0);
    // Quality-gated raw conversion without mixing different measurement windows.
    // Updates raw/variance/counters; does not advance the low-pass state.
    bool convert (const FlowSample& s);

private:
    float filt_yaw;
};
}
#endif
