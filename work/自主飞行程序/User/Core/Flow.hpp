#ifndef G9_FLOW_HPP
#define G9_FLOW_HPP
#include "FlowGeometry.hpp"

namespace g9 {
/* Calibrated body gyro history, indexed by acquisition time. No allocation.
   Capacity covers 80ms delay + 50ms window even at 1kHz. */
template <unsigned Capacity> class GyroHistory {
public:
    enum { MaximumGapMs = 8, MaximumTailMs = 2 };

    GyroHistory () { reset (); }

    void reset () { head = count = 0; }

    bool push (uint32_t time, float gx, float gy, float gz = 0);
    // Mean over [opticalTime-delay-windowMs, opticalTime-delay].
    // Piecewise linear between samples; at most 2ms hold at the newest tail.
    // Failure leaves outputs untouched; no extrapolation before oldest sample.
    bool mean (uint32_t opt_ms, float win_ms, uint16_t lag_ms, float& gx, float& gy,
               float *gz = 0, bool complete = false) const;

private:
    struct Sample {
        uint32_t time;
        Vec3 rate;
    };

    Sample samples[Capacity];
    uint16_t head, count;
};

typedef GyroHistory<144> GyroWindow;
typedef GyroHistory<72> BoardGyro; // 500 Hz: 142 ms of history

// From the IMU to the optical centre, in metres, body axes (front/right/down).
// Photo estimates for the tail board. See research/mount_geometry.py.
inline Vec3 flow_arm () { return Vec3 (-.018f, -.0063f, .012f); }
inline Vec3 range_arm () { return Vec3 (-.018f, .0006f, .012f); }

const float FlowTiltMin = .76604444f; // cos(40 degrees), referenced to gravity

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

// Track consecutive usable exposures independently of the last fused fix.
// Missing frames and bad geometry reset acquisition at the caller.
class FlowConfidence {
    uint32_t last;
    uint16_t credit; // 0 before the first burst, then 1 plus measured milliseconds

public:
    FlowConfidence () { reset (); }
    void reset () { credit = 0; }
    bool ready () const { return credit > 1008; }
    uint8_t streak () const { return uint8_t ((credit + 7) / 8); }
    bool push (const FlowSample& s, uint32_t stamp, uint16_t span);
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
        gap ();
        filt_yaw = 0;
    }

    void gap () { primed = false; streak = 0; } // retain diagnostic counts; do not blend pre-gap motion

    // A rejected innovation is not a missing sensor frame. Keep the LPF,
    // but require a new streak before tightening its observation noise.
    void distrust () { streak = 0; }

    // raw and filtered are in the CURRENT body heading. Rotate retained filter
    // state before blending so heading changes cannot mix different bases.
    bool update (const FlowSample& s, float yaw = 0);
    // Quality-gated raw conversion without mixing different measurement windows.
    // Optional worst-axis speed per count for the caller's noise model.
    bool convert (const FlowSample& s, const Vec3& arm = flow_arm (),
                  const FlowView& view = FlowView (), float *step = 0,
                  bool allow_warning = false);

private:
    uint8_t streak;
    float filt_yaw;
};

// Only the real-time path filters velocity. The delayed path integrates raw
// counts over its own exposure window and already budgets quantization.
class FlowStream : private FlowVelocity {
    float quant_var;
    uint32_t last_ms;

public:
    using FlowVelocity::config;
    using FlowVelocity::filtered;
    using FlowVelocity::raw;
    using FlowVelocity::accepted;
    using FlowVelocity::rejected;
    using FlowVelocity::variance;
    using FlowVelocity::gap;
    using FlowVelocity::distrust;
    using FlowVelocity::reset;

    FlowStream () : quant_var (0), last_ms (0) {}
    // Keep the exposure clock advancing on a rejected innovation, but
    // prevent that velocity and its noise from leaking into the next fix.
    struct FilterState {
        Vec3 velocity;
        float noise;
    };
    FilterState filter_state () const {
        FilterState prior = {filtered, quant_var};
        return prior;
    }
    void reject (const FilterState& prior) {
        filtered = prior.velocity;
        quant_var = prior.noise;
        distrust ();
    }
    // The retained velocity here is world-relative; raw stays body-relative.
    bool ingest (const FlowSample& s, const struct FlowGeometryMean& geom, uint32_t stamp, uint16_t span,
                 bool allow_warning = false);
};
}
#endif
