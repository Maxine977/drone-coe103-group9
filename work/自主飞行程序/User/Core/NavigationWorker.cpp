#include "NavigationWorker.hpp"
#include <string.h>

namespace g9 {
bool NavigationWorker::Config::valid () const {
    return img_lag <= 200 && pos_lag <= 100 && finite (acc_lim) && acc_lim >= 0 && acc_lim <= 100 &&
           finite (flow.rad_count) && flow.rad_count > 0 && flow.rad_count <= .01f &&
           finite (flow.rot_gain) && fabsf (flow.rot_gain) <= 3 && finite (flow.min_alt) &&
           finite (flow.max_alt) && flow.min_alt >= .08f && flow.max_alt <= 2.5f &&
           flow.min_alt < flow.max_alt;
}

NavigationWorker::Frame::Frame ()
    : time (0), range_ms (0), baro_ms (0), ext_ms (0), ext_token (0), world_down (0, 0, 1), yaw (0),
      tilt (1), slant (0), range_tilt (1), down_x (0), down_y (0), range_delta (0),
      barometer (0), ext_var (.01f), pressure_ref (0), optical (), opt_span (8),
      flags (0), start_on_pad (false) {
}

NavigationWorker::Publication::Publication ()
    : pos_var (0), vel_var (0), clearance (0), time (0), epoch (0), sequence (0), flow_ms (0), flow_end_ms (0), range_ms (0),
      baro_ms (0), ext_ms (0), ext_token (0), flow_ok (0), rej_flow (0), rej_queue (0), ext_ok (0),
      rej_ext (0), rej_range (0), present (0), valid_xy (0), valid_z (0), has_flow (0),
      has_range (0), has_baro (0), has_ext (0), pred_res (0), range_res (0), baro_res (0),
      flow_res (0), ext_res (0), flow_streak (0), pend_flow (0) {
}

NavigationWorker::NavigationWorker ()
    : last_push (0), run_epoch (0), run_seq (0), run_ms (0), head (0), count (0), has_push (false),
      busy (false), need_reset (true), run_reset (false), fault (NoFault), stage (Idle),
      has_pred (false), pred_ms (0), ext_count (0) {
    memset (&stats, 0, sizeof (stats));
    stats.epoch = 1;
}

bool NavigationWorker::req_reset (const Config& config) {
    if (!config.valid ()) return false;
    next_cfg = config;
    ++stats.epoch;
    ++stats.resets;
    head = count = 0;
    has_push = false;
    need_reset = true;
    fault = NoFault;
    published = Publication ();
    return true;
}

void NavigationWorker::fail (Fault reason) {
    fault = reason;
    ++stats.epoch;
    head = count = 0;
    published = Publication ();
    if (reason == QueueOverflow)
        ++stats.overflows;
    else
        ++stats.deadlines;
}

bool NavigationWorker::check_age (uint32_t now) {
    if (fault != NoFault) return false;
    if ((busy && run_epoch == stats.epoch && !fresh (now, run_ms, MaximumAgeMs)) ||
        (count && !fresh (now, queue[head].time, MaximumAgeMs)) ||
        (published.present && !fresh (now, published.time, MaximumAgeMs))) {
        fail (Deadline);
        return false;
    }
    return true;
}

bool NavigationWorker::submit (const Frame& frame, uint32_t now) {
    if (fault != NoFault) return false;
    if ((frame.flags & ~127U) || !fresh (now, frame.time, MaximumAgeMs) ||
        (has_push && int32_t (frame.time - last_push) <= 0) ||
        ((frame.flags & Range) && !fresh (frame.time, frame.range_ms, 120)) ||
        ((frame.flags & Barometer) && !fresh (frame.time, frame.baro_ms, 200))) {
        ++stats.rej_input;
        return false;
    }
    if (count == QueueCapacity) {
        fail (QueueOverflow);
        return false;
    }
    unsigned index = unsigned (head) + count;
    if (index >= QueueCapacity) index -= QueueCapacity;
    queue[index] = frame;
    ++count;
    ++stats.pushed;
    last_push = frame.time;
    has_push = true;
    return true;
}

bool NavigationWorker::begin (uint32_t now) {
    if (busy || !count || !check_age (now)) return false;
    work = queue[head];
    if (++head == QueueCapacity) head = 0;
    --count;

    // Snapshot the config and epoch together. A later reset cancels publication.
    run_cfg = next_cfg;
    run_reset = need_reset;
    need_reset = false;
    run_epoch = stats.epoch;
    run_seq = stats.published + 1;
    run_ms = work.time;
    result = Publication ();
    busy = true;
    stage = Reset;
    return true;
}

bool NavigationWorker::finish (uint32_t now, uint32_t *rejects) {
    if (!busy || stage != Ready) return false;
    busy = false;
    stage = Idle;

    if (run_epoch != stats.epoch) {
        ++stats.cancelled;
        return false;
    }
    if (!fresh (now, work.time, MaximumAgeMs)) {
        fail (Deadline);
        ++stats.cancelled;
        return false;
    }
    // Copy counters only on a successful commit, never from the ISR.
    if (rejects) {
        rejects[0] = delayed.rej_geom;
        rejects[1] = delayed.rej_opt;
        rejects[2] = delayed.rej_innov;
    }
    published = result;
    ++stats.published;
    return true;
}

void NavigationWorker::read_pub (uint32_t now, Publication& out) const {
    out = published;
    // Time of publication never refreshes sensor or estimator timestamps.
    if (fault != NoFault || !out.present || !fresh (now, out.time, MaximumAgeMs))
        out.valid_xy = out.valid_z = 0;
    if (!out.has_flow || !fresh (now, out.flow_ms, 200)) out.valid_xy = 0;
    if (!(out.has_range && fresh (now, out.range_ms, 120)) &&
        !(out.has_baro && fresh (now, out.baro_ms, 200)))
        out.valid_z = 0;
}

void NavigationWorker::status (Status& out) const {
    out = stats;
    out.queued = count;
    out.busy = busy ? 1 : 0;
    out.fault = uint8_t (fault);
}

void NavigationWorker::sync_xy () {
    nav.x = delayed.fwd_axis ().current;
    nav.y = delayed.right_axis ().current;
    nav.has_flow = delayed.has_flow ();
    nav.flow_ms = delayed.flow_read_ms ();
}

void NavigationWorker::predict () {
    const Vec3& world = work.world_down;
    uint32_t span = has_pred ? uint32_t (work.time - pred_ms) : 8U;
    if (has_pred && int32_t (span) <= 0) return;
    if (!world.valid () || world.norm () > 4) {
        delayed.invalidate ();
        return;
    }
    if (!has_pred) {
        delayed.reset (work.time - 8);
        delayed.configure (run_cfg.flow, run_cfg.img_lag, run_cfg.acc_lim, run_cfg.pos_lag);
        delayed.require_confidence (run_cfg.require_confidence);
        has_pred = true;
    }
    pred_ms = work.time;
    Vec3 a = navigation_acceleration (world);
    AxisFilter height = nav.height;
    if (!height.predict (a.z, float (span) / 1000.0f)) {
        delayed.invalidate ();
        return;
    }
    if (!delayed.predict (work.time, a.x, a.y, nav.flow_alt (height.position),
                          work.yaw, work.tilt, nav.tof_ms, nav.hasTof,
                          (work.flags & Stopped) && nav.unaided (work.time),
                          FlowView (work.down_x, work.down_y, height.velocity)))
        return;
    nav.height = height;
    sync_xy ();
    result.pred_res = 1;
}

void NavigationWorker::external () {
    const Vec3& p = work.ext_pos;
    float variance = work.ext_var;
    uint32_t sample = work.ext_ms, now = work.time;
    if (!has_pred || !p.valid () || p.norm () > 100 || !finite (variance) || variance < .0001f ||
        variance > 1 || !fresh (now, sample, 100) ||
        (nav.has_ext && int32_t (sample - nav.ext_ms) <= 0)) {
        ++nav.rej_ext;
        return;
    }

    // Commit height only if both horizontal axes accept the same fix.
    AxisFilter height = nav.height;
    float age = float (now - sample) / 1000.0f;
    if (!height.observe (p.z + height.velocity * age, variance + .25f * age * age, 0) ||
        !delayed.external (p.x, p.y, variance, sample)) {
        ++nav.rej_ext;
        return;
    }
    nav.height = height;
    nav.has_ext = true;
    nav.ext_ms = sample;
    ++ext_count;
    sync_xy ();
    result.ext_res = 1;
}

void NavigationWorker::snapshot () {
    result.clearance = nav.clearance;
    result.position = nav.position ();
    result.velocity = nav.velocity ();
    result.world_vel = delayed.meas_vel;
    result.pos_var = fmaxf (nav.x.P[0][0], nav.y.P[0][0]);
    result.vel_var = fmaxf (nav.x.P[1][1], nav.y.P[1][1]);

    result.time = work.time;
    result.epoch = run_epoch;
    result.sequence = run_seq;
    result.flow_ms = nav.flow_ms;
    result.flow_end_ms = delayed.flow_end_ms ();
    result.range_ms = nav.tof_ms;
    result.baro_ms = nav.baro_ms;
    result.ext_ms = nav.ext_ms;
    result.ext_token = (work.flags & External) ? work.ext_token : 0;

    result.flow_ok = delayed.accepted;
    result.rej_queue = delayed.rej_queue;
    result.rej_flow = delayed.rej_geom + delayed.rej_opt + delayed.rej_innov + delayed.rej_queue;
    result.ext_ok = ext_count;
    result.rej_ext = nav.rej_ext;
    result.rej_range = nav.rej_range;

    result.present = 1;
    result.valid_xy = delayed.valid_xy (work.time) ? 1 : 0;
    result.flow_streak = delayed.flow_streak ();
    // Fresh range timestamps cannot repair an invalid prediction chain.
    result.valid_z = result.pred_res && nav.valid_z (work.time) ? 1 : 0;
    result.has_flow = nav.has_flow ? 1 : 0;
    result.has_range = nav.hasTof ? 1 : 0;
    result.has_baro = nav.has_baro ? 1 : 0;
    result.has_ext = nav.has_ext ? 1 : 0;
    result.pend_flow = uint8_t (delayed.pend_flow ());
}

NavigationWorker::Phase NavigationWorker::step () {
    switch (stage) {
    case Reset:
        if (run_reset) {
            nav.reset ();
            delayed.reset (0);
            has_pred = false;
            pred_ms = ext_count = 0;
        }
        stage = Vertical;
        break;
    case Vertical:
        nav.pressure_mode (work.flags & PressureFirst, work.pressure_ref);
        if (work.start_on_pad) nav.start_on_pad (work.pressure_ref);
        if (work.flags & Range)
            result.range_res = nav.range (work.slant, work.range_tilt, work.range_ms, RangeVar,
                                          (work.flags & StableRange) && (work.flags & (Stopped | PressureFirst)),
                                          work.range_delta) ? 1 : 0;
        if (work.flags & Barometer)
            result.baro_res = nav.barometer (work.barometer, work.baro_ms) ? 1 : 0;
        stage = Predict;
        break;
    case Predict:
        predict ();
        stage = Position;
        break;
    case Position:
        if (work.flags & External) external ();
        stage = Optical;
        break;
    case Optical:
        if ((work.flags & Flow) && has_pred && work.opt_span >= 2 && work.opt_span <= 50) {
            result.flow_res = uint8_t (delayed.observe (work.optical, work.time, work.opt_span));
            sync_xy ();
        } else if (run_cfg.require_confidence)
            delayed.flow_gap ();
        stage = Snapshot;
        break;
    case Snapshot:
        snapshot ();
        stage = Ready;
        break;
    default:
        break;
    }
    return stage;
}
}
