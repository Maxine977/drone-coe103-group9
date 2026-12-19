#ifndef G9_FLOW_GEOMETRY_HPP
#define G9_FLOW_GEOMETRY_HPP
#include "Math.hpp"

namespace g9 {
// Components of gravity in the image plane plus vertical velocity (up, m/s).
struct FlowView {
    float dx, dy, climb;
    FlowView (float x = 0, float y = 0, float up = 0) : dx (x), dy (y), climb (up) {}
};

struct FlowGeometryMean {
    float cos_div_h, sin_div_h, eff_alt, var_ratio, range_age;
    FlowView view;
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
               bool seen_range, const FlowView& view = FlowView ());
    bool mean (uint32_t opt_ms, uint16_t win_ms, uint16_t img_lag_ms, FlowGeometryMean& out) const;

private:
    struct Sample {
        uint32_t time;
        float x, y;
        uint8_t age; // 255 marks invalid coverage
        int8_t dx, dy, climb; // preserve the 16-byte history slot
    };

    Sample samples[Capacity];
    uint16_t head, count;
};
}
#endif
