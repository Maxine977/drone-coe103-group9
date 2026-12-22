#ifndef G9_DELAYED_HORIZONTAL_HPP
#define G9_DELAYED_HORIZONTAL_HPP
#include "DelayedAxis.hpp"
#include "FlowGeometry.hpp"
#include "Flow.hpp"

namespace g9 {
/* Candidate pipeline. The caller supplies independently aligned mean gyro and
 * a physical acceleration bound; no image delay is inferred from parameter 18. */
class DelayedHorizontal {
public:
    enum { FlowQueueCapacity = 16 };

    enum ObservationResult { ObservationRejected = 0, ObservationFused = 1, ObservationQueued = 2 };

    uint32_t accepted, rej_geom, rej_opt, rej_innov;
    uint32_t ext_ok, rej_ext;
    uint32_t pushed, rej_queue;
    Vec3 meas_vel;
    float model_lim, meas_var;

    DelayedHorizontal () : configured (false), img_lag (0), acc_lim (0) { reset (0); }

    void reset (uint32_t now);
    // positionLagMs=0 retains immediate behavior. A positive lag reserves time
    // for external samples up to that age; only strictly older flow ends commit.
    bool configure (const FlowConfig& flow, uint16_t img_lag_ms, float world_acc_lim,
                    uint16_t pos_lag_ms = 0);
    void require_confidence (bool enabled);
    void flow_gap ();
    bool predict (uint32_t now, float ax, float ay, float height, float yaw, float tilt,
                  uint32_t range_ms, bool seen_range, bool hold = false,
                  const FlowView& view = FlowView ());
    ObservationResult observe (const FlowSample& optical, uint32_t opt_ms, uint16_t span_ms,
                               float gate = 5);
    bool external (float px, float py, float variance, uint32_t sample, float gate = 5);

    bool valid () const { return configured && x.valid && y.valid; }

    void invalidate () {
        x.valid = y.valid = false;
        flow_gap ();
    }

    const DelayedAxis& fwd_axis () const { return x; }

    const DelayedAxis& right_axis () const { return y; }

    unsigned pend_flow () const { return flow_cnt; }
    uint8_t flow_streak () const { return confidence.streak (); }

    bool has_flow () const { return fused; }

    uint32_t flow_read_ms () const { return fuse_read; }

    uint32_t flow_end_ms () const { return fuse_end; }

    bool valid_xy (uint32_t now) const;

private:
    friend struct DelayedPairAccess; // host reference/target-image fixtures

    struct Optical {
        float vx, vy, variance, bound, gate;
        uint32_t end, read;
        uint16_t width;
    };

    DelayedAxis x, y;
    FlowGeometry geometry;
    FlowVelocity conv;
    // Both delays are bounded to 200 ms. Keep the native capture record size.
    bool configured, gated;
    uint8_t img_lag, pos_lag;
    float acc_lim;
    Optical queue[FlowQueueCapacity];
    FlowConfidence confidence;
    uint32_t fuse_read, fuse_end;
    uint8_t flow_head, flow_cnt;
    bool has_push, fused;
    void discard_pending ();
    bool convert (FlowSample& optical, uint32_t time, uint16_t span, float gate,
                  Optical& result);
    bool fuse (const Optical& optical);
    bool proc_one ();
};
}
#endif
