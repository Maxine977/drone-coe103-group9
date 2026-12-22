#include "DelayedHorizontal.hpp"
#ifdef G9_HOST_NAV_TRACE
extern "C" void G9_HostNavigationTrace (unsigned, const void *, const void *, unsigned, unsigned);
#define G9_NAV_TRACE(kind, input, bytes, result)                                                   \
    G9_HostNavigationTrace (kind, this, input, bytes, result)
#else
#define G9_NAV_TRACE(kind, input, bytes, result)
#endif
namespace g9 {
typedef char DelayedHorizontalLayoutCheck[sizeof (DelayedHorizontal) == 2768 ? 1 : -1];

void DelayedHorizontal::reset (uint32_t now) {
    x.reset (now);
    y.reset (now);
    geometry.reset ();
    conv.reset ();
    configured = gated = false;
    confidence.reset ();
    accepted = rej_geom = rej_opt = rej_innov = 0;
    meas_vel = Vec3 ();
    model_lim = meas_var = 0;
    ext_ok = rej_ext = 0;
    pushed = rej_queue = 0;
    pos_lag = 0;
    flow_head = flow_cnt = 0;
    has_push = fused = false;
    fuse_read = fuse_end = now;
}

void DelayedHorizontal::discard_pending () {
    flow_head = flow_cnt = 0;
    has_push = false;
}

void DelayedHorizontal::require_confidence (bool enabled) {
    if (gated == enabled) return;
    gated = enabled;
    confidence.reset ();
    conv.gap ();
    discard_pending ();
}

void DelayedHorizontal::flow_gap () {
    conv.gap ();
    if (!gated) return;
    confidence.reset ();
    discard_pending ();
}

bool DelayedHorizontal::configure (const FlowConfig& flow, uint16_t delay, float bound,
                                   uint16_t lag) {
    if (x.hist_len () || y.hist_len () || delay > 200 || !finite (bound) || bound < 0 ||
        bound > 100 || !finite (flow.rad_count) || flow.rad_count <= 0 || flow.rad_count > .01f ||
        !finite (flow.rot_gain) || fabsf (flow.rot_gain) > 3 || !finite (flow.min_alt) ||
        !finite (flow.max_alt) || flow.min_alt < .08f || flow.max_alt > 2.5f ||
        flow.min_alt >= flow.max_alt || lag > 100)
        return false;
    conv.config = flow;
    conv.config.cut_hz = 0;
    img_lag = uint8_t (delay);
    acc_lim = bound;
    pos_lag = uint8_t (lag);
    configured = true;
    return true;
}

bool DelayedHorizontal::predict (uint32_t now, float ax, float ay, float h, float yaw, float tilt,
                                 uint32_t range_ms, bool seen, bool hold, const FlowView& view) {
    G9_NAV_TRACE (1, 0, 0, 0);
    if (!valid ()) return false;
    if (!finite (ax) || !finite (ay) || fabsf (ax) > 100 || fabsf (ay) > 100) {
        invalidate ();
        ++x.rejectedPredictions;
        ++y.rejectedPredictions;
        return false;
    }
    if (hold) {
        // Drop pre-stop motion once. Keep collecting history for the next image.
        if (x.current.velocity || y.current.velocity || x.current.bias || y.current.bias) {
            float var = x.current.P[0][0]; // paired axes share the covariance
            x.reset (x.time (), x.current.position);
            y.reset (y.time (), y.current.position);
            x.current.P[0][0] = x.anchor.P[0][0] = var;
            y.current.P[0][0] = y.anchor.P[0][0] = var;
            discard_pending ();
            if (gated) confidence.reset ();
        }
        ax = ay = 0;
    }
    if (!x.pred_pair (now, ax, &y, ay)) {
        if (!valid ()) flow_gap ();
        return false;
    }
    geometry.push (now, h, yaw, tilt, range_ms, seen, view);
    // Flight waits for this tick's optical check before committing a queued
    // sample. Library replay can keep draining after its input stream ends.
    if (!gated && pos_lag && flow_cnt) proc_one ();
    return true;
}

bool DelayedHorizontal::convert (FlowSample& s, uint32_t opt_ms, uint16_t width,
                                 float gate, Optical& result) {
    FlowGeometryMean mean;
    if (!valid () || !finite (gate) || gate <= 0 || int32_t (opt_ms - x.time ()) > 0 ||
        !geometry.mean (opt_ms, width, img_lag, mean)) {
        ++rej_geom;
        return false;
    }
    // Division rounds the 50ms boundary to the same float as Flow's .05f gate.
    float dt = float (width) / 1000.0f, bound2 = mean.err_sq (acc_lim, dt);
    if (!finite (bound2) || bound2 > .0025f) {
        ++rej_geom;
        return false;
    } // model covariance error bound <=.05m/s
    s.dt = dt;
    s.height = mean.eff_alt;
    s.tilt_cos = 1;
    s.range_age = mean.range_age;
    float count_vel;
    if (!conv.convert (s, flow_arm (), mean.view, &count_vel)) {
        ++rej_opt;
        return false;
    }
    // Increment = difference of two quantized endpoints: variance 1/6 count^2
    // if endpoint fractions are independent/uniform. Adjacent windows remain
    // temporally correlated; this diagonal inflation is not a full noise model.
    Vec3 velocity = mean.world (conv.raw);
    result.vx = velocity.x;
    result.vy = velocity.y;
    result.bound = sqrtf (bound2);
    result.variance = conv.variance + count_vel * count_vel / 6 + bound2;
    result.gate = gate;
    result.read = opt_ms;
    result.end = opt_ms - img_lag;
    result.width = width;
    return true;
}

bool DelayedHorizontal::fuse (const Optical& optical) {
    G9_NAV_TRACE (4, &optical, sizeof (optical), 0);
    meas_vel = Vec3 (optical.vx, optical.vy, 0);
    model_lim = optical.bound;
    meas_var = optical.variance;
    DelayedAxis::Prepared px, py;
    if (!x.prep_avg (optical.vx, optical.variance, optical.end, optical.width, optical.gate, px, &y,
                     optical.vy, &py)) {
        // Younger exposures are independent. Keep them while the last
        // successful fusion is fresh, including time spent in the queue.
        if (gated && valid_xy (x.time ())) conv.distrust ();
        else flow_gap ();
        ++rej_innov;
        G9_NAV_TRACE (5, &optical, sizeof (optical), 0);
        return false;
    }
    x.commit (px);
    y.commit (py);
    ++accepted;
    fused = true;
    fuse_read = optical.read;
    fuse_end = optical.end;
    G9_NAV_TRACE (5, &optical, sizeof (optical), 1);
    return true;
}

bool DelayedHorizontal::proc_one () {
    if (!valid () || !flow_cnt) return false;
    const Optical& first = queue[flow_head];
    // Strict > allows an external sample with exactly the maximum permitted
    // age to arrive in either order on the boundary tick.
    if (uint32_t (x.time () - first.end) <= pos_lag) return false;
    // Remove only this exposure before fuse() checks the previous fix.
    if (++flow_head == FlowQueueCapacity) flow_head = 0;
    --flow_cnt;
    return fuse (first);
}

DelayedHorizontal::ObservationResult
DelayedHorizontal::observe (const FlowSample& input, uint32_t time, uint16_t width, float gate) {
    G9_NAV_TRACE (3, 0, 0, 0);
    Optical optical;
    // Dequeuing leaves the last admitted slot intact even on rejection.
    unsigned index = unsigned (flow_head) + flow_cnt;
    if (index >= FlowQueueCapacity) index -= FlowQueueCapacity;
    uint32_t prev = has_push ? queue[index ? index - 1 : FlowQueueCapacity - 1].read : fuse_read;
    if (!gated && time - prev != 8U) conv.gap ();
    FlowSample s = input;
    if (!convert (s, time, width, gate, optical)) {
        flow_gap ();
        return ObservationRejected;
    }
    if (gated && !confidence.push (s, time, width)) {
        // push retains the new streak across good acquisition samples.
        discard_pending ();
        return ObservationRejected;
    }
    if (!pos_lag) return fuse (optical) ? ObservationFused : ObservationRejected;
    if (flow_cnt == FlowQueueCapacity ||
        (has_push && int32_t (time - width - prev) < 0)) {
        flow_gap ();
        ++rej_queue;
        return ObservationRejected;
    }
    queue[index] = optical;
    ++flow_cnt;
    ++pushed;
    has_push = true;
    bool first = flow_cnt == 1;
    uint32_t before = flow_cnt;
    bool ok = proc_one ();
    if (gated && !confidence.ready ()) return ObservationRejected;
    if (first && flow_cnt < before) return ok ? ObservationFused : ObservationRejected;
    return ObservationQueued;
}

bool DelayedHorizontal::external (float px, float py, float variance, uint32_t sample, float gate) {
    G9_NAV_TRACE (2, 0, 0, 0);
    if (!valid () || !finite (px) || !finite (py) || px * px + py * py > 10000 ||
        (pos_lag && uint32_t (x.time () - sample) > pos_lag)) {
        ++rej_ext;
        return false;
    }
    DelayedAxis::Prepared a, b;
    if (!x.prep_pos (px, variance, sample, gate, a, &y, py, &b)) {
        ++rej_ext;
        return false;
    }
    x.commit_pos (a, px, variance);
    y.commit_pos (b, py, variance);
    ++ext_ok;
    return true;
}

bool DelayedHorizontal::valid_xy (uint32_t now) const {
    return valid () && (!gated || confidence.ready ()) && fused &&
           uint32_t (now - fuse_read) <= 200 && finite (x.current.velocity) &&
           finite (y.current.velocity) && x.current.P[1][1] < .25f && y.current.P[1][1] < .25f;
}
}
