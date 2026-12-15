#ifndef G9_FLOW_GEOMETRY_HPP
#define G9_FLOW_GEOMETRY_HPP
#include "Math.hpp"

namespace g9 {
struct FlowGeometryMean {
    float cos_div_h, sin_div_h, eff_alt, var_ratio, range_age;
    Vec3 world (const Vec3& eff_body_vel) const;
    // Squared deterministic bound for geometry/velocity covariance, conditional
    // on the supplied world-acceleration bound and the piecewise-linear model.
    float err_sq (float acc_lim, float span_sec) const;
};

class FlowGeometry {
public:
    enum { Capacity = 40, MaximumGapMs = 16, MaximumTailMs = 2 };

    FlowGeometry () { reset (); }

    void reset () { head = count = 0; }

    // Invalid geometry is retained as a coverage barrier. False also denotes
    // duplicate/backward timestamps (which do not overwrite existing history).
    bool push (uint32_t time, float height, float yaw, float tilt, uint32_t range_ms,
               bool seen_range);
    bool mean (uint32_t opt_ms, uint16_t win_ms, uint16_t img_lag_ms, FlowGeometryMean& out) const;

private:
    struct Sample {
        uint32_t time;
        float x, y;
        uint8_t age, valid;
    };

    Sample samples[Capacity];
    uint16_t head, count;
};
}
#endif
