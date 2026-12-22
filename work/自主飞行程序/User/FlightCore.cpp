#include "FlightCore.h"
#include "Core/Estimation.hpp"
#include "Core/Flow.hpp"
#include "Core/DelayedHorizontal.hpp"
#include "Core/NavigationWorker.hpp"
#include "FlightApi.hpp"
#include "Core/Config.hpp"
#include <string.h>
using namespace g9;
#ifndef G9_SYNCHRONOUS_DELAYED
#define G9_SYNCHRONOUS_DELAYED 1
#endif
static Attitude att;
static Navigation nav;
static FlowStream flow_vel;
static BoardGyro flow_gyro;
static FlowGeometry flow_geom;
static Vec3 prep_rate;
static uint32_t prep_ms;
static uint16_t prep_lag;
static bool prep_ok;
static uint32_t lost_flow, lost_win, work_rej[3], fused_flow;
static FlowConfidence confidence;
static uint16_t prepared;
#if G9_SYNCHRONOUS_DELAYED
static DelayedHorizontal delayed;
#endif
static NavigationWorker navigationWorker;
static NavigationWorker::Frame nav_frm;
static NavigationWorker::Publication nav_pub;
static bool use_worker, frm_ready;

// Only one external fix may be awaiting a reply. Reset can cancel a fix
// while the foreground is still computing an older frame.
static struct ExtFix {
    enum State { Free, Pending, Done };

    uint32_t token, running;
    State state;
    uint8_t accepted;

    void finish (uint8_t ok) {
        state = Done;
        accepted = ok;
    }

    void cancel () {
        if (state != Free) finish (0);
    }
} fix;

// One estimator per embedded image. The host runs both for comparison.
#if G9_COMPACT_NAV && G9_DELAYED_NAV
#error Conflicting navigation profiles
#elif G9_COMPACT_NAV
static const bool lag_on = false;
#elif G9_DELAYED_NAV
static const bool lag_on = true;
#else
static bool lag_on;
#endif
static bool has_pred, pressure_first;
static uint32_t pred_ms, ext_count;
static uint8_t flow_res;
static Mission mission;
static Configuration cfg, next_cfg;
static uint32_t cfg_rev;
FC_State_t FC_State;

// Keep the estimator and its delayed histories in the same inertial axes.
// Express the published trajectory and the mission in the launch frame.
static float inertial_yaw, field_zero, field_cos, field_sin;
static Vec3 pivot;

static Vec3 field_axes (const Vec3& v) {
    return Vec3 (field_cos * v.x + field_sin * v.y, field_cos * v.y - field_sin * v.x, v.z);
}

static struct {
    enum { Count = 75 };
    float x[Count], y[Count], sx, sy;
    uint32_t last;
    unsigned head, n;
} pad;

static void pad_sample (uint32_t now, bool stopped) {
    uint32_t age = now - pad.last;
    if (!stopped || age > 40) pad.n = 0;
    if (!stopped || (pad.n && age < 40)) return;
    if (!pad.n) {
        pad.sx = pad.sy = 0;
        pad.head = 0;
    }
    unsigned j = pad.head;
    if (pad.n == pad.Count) {
        pad.sx -= pad.x[j];
        pad.sy -= pad.y[j];
    } else ++pad.n;
    sin_cos (inertial_yaw, pad.y[j], pad.x[j]);
    pad.sx += pad.x[j];
    pad.sy += pad.y[j];
    pad.head = j + 1 == pad.Count ? 0 : j + 1;
    pad.last = now;
}

static struct {
    float angle, norm, correction;
    unsigned n;
} compass;

static bool worker_on () {
#if G9_DELAYED_NAV
    return true;
#else
    return use_worker && lag_on;
#endif
}

uint8_t FC_ProfileReady (void) {
    return (FC_Parameter (21) != 0) == lag_on;
}

static void read_nav (uint32_t now) {
    navigationWorker.read_pub (now, nav_pub);
}

static bool valid_xy (uint32_t now) {
#if G9_SYNCHRONOUS_DELAYED
    if (lag_on) return delayed.valid_xy (now);
#endif
    return !lag_on && confidence.ready () && nav.valid_xy (now);
}
#if G9_SYNCHRONOUS_DELAYED
static void sync_xy () {
    nav.x = delayed.fwd_axis ().current;
    nav.y = delayed.right_axis ().current;
    nav.has_flow = delayed.has_flow ();
    nav.flow_ms = delayed.flow_read_ms ();
}
#endif
static MissionInput input (uint32_t now, bool launching = false) {
    MissionInput i;
    if (worker_on ()) {
        read_nav (now);
        i.position = nav_pub.position;
        i.velocity = nav_pub.velocity;
        i.valid_xy = nav_pub.valid_xy != 0;
        i.flow_streak = nav_pub.flow_streak;
        i.valid_z = nav_pub.valid_z != 0;
    } else {
        i.position = nav.position ();
        i.velocity = nav.velocity ();
        i.valid_xy = valid_xy (now);
        i.flow_streak = confidence.streak ();
#if G9_SYNCHRONOUS_DELAYED
        if (lag_on) i.flow_streak = delayed.flow_streak ();
#endif
        i.valid_z = nav.valid_z (now);
    }
    if (!launching) {
        i.position = field_axes (i.position - pivot);
        i.velocity = field_axes (i.velocity);
    }
    i.yaw = FC_State.yaw;
    i.ground_start = true;
    i.clearance_above_floor = pressure_first && FC_State.range_age_ms <= 120U &&
                              (worker_on () ? nav_pub.clearance : nav.clearance) >= .10f;
    return i;
}

// C entry points for estimator setup and foreground scheduling.
void FC_Init (void) {
    use_worker = false;
    fix.token = 0;
    fix.state = ExtFix::Free;
    cfg = Configuration ();
    next_cfg = cfg;
    cfg_rev = 0;
    mission.plan = MissionPlan ();
    FC_ResetEstimator ();
}

void FC_ResetEstimator (void) {
    inertial_yaw = field_zero = field_sin = 0;
    field_cos = 1;
    pivot = Vec3 ();
    pad.n = compass.n = 0;
    pressure_first = false;
    att.reset (Vec3 (0, 0, 1));
    nav.reset ();
    flow_vel.reset ();
    flow_gyro.reset ();
    flow_geom.reset ();
    prep_ok = false;
    prepared = 0;
    confidence.reset ();
    fused_flow = lost_flow = lost_win = 0;
    memset (work_rej, 0, sizeof (work_rej));
    mission.reset ();

    PositionConfig limits = cfg.position ();
    limits.speed = fminf (limits.speed, mission.plan.limits.speed);
    limits.acc = fminf (limits.acc, mission.plan.limits.acc);
    mission.plan.limits = limits;
    flow_vel.config = cfg.flow ();
    memset (&FC_State, 0, sizeof (FC_State));
#if !G9_COMPACT_NAV && !G9_DELAYED_NAV
    lag_on = FC_Parameter (21) != 0;
#endif
    has_pred = false;
    pred_ms = ext_count = 0;
    flow_res = 0;
#if G9_SYNCHRONOUS_DELAYED
    delayed.reset (0);
    if (lag_on)
        delayed.configure (cfg.flow (), uint16_t (FC_Parameter (22)), FC_Parameter (24),
                           uint16_t (FC_Parameter (23)));
    delayed.require_confidence (true);
#endif

    if (use_worker) {
        NavigationWorker::Config config;
        config.require_confidence = true;
        config.flow = cfg.flow ();
        config.img_lag = uint16_t (FC_Parameter (22));
        config.pos_lag = uint16_t (FC_Parameter (23));
        config.acc_lim = FC_Parameter (24);
        navigationWorker.req_reset (config);
        nav_frm.flags = 0;
        nav_frm.start_on_pad = false;
        frm_ready = false;
        fix.cancel ();
    }
}

void FC_EnableNavigationWorker (void) {
#if !G9_COMPACT_NAV
    use_worker = true;
#endif
    FC_ResetEstimator ();
}

uint8_t FC_NavigationActive (void) {
    return worker_on () ? 1 : 0;
}

uint8_t FC_NavigationPoll (uint32_t now) {
    if (!worker_on () || navigationWorker.check_age (now)) return 1;

    fix.cancel ();
    return 0;
}

void FC_PressureMode (uint8_t enabled, float reference) {
    pressure_first = enabled != 0;
    nav_frm.pressure_ref = reference;
    nav_frm.start_on_pad = false;
    if (!worker_on ()) nav.pressure_mode (pressure_first, reference);
}

void FC_StartOnPad (void) {
    if (worker_on ())
        nav_frm.start_on_pad = true;
    else
        nav.start_on_pad (nav_frm.pressure_ref);
    if (mission.state == Takeoff) {
        mission.leg_src.z = mission.origin.z = 0;
        FC_State.origin_height = 0;
    }
}

uint8_t FC_NavigationSubmit (uint32_t now) {
    if (!worker_on ()) return 1;
    if (pressure_first) nav_frm.flags |= NavigationWorker::PressureFirst;
    bool ok = frm_ready && nav_frm.time == now && navigationWorker.submit (nav_frm, now);
    nav_frm.flags = 0;
    nav_frm.start_on_pad = false;
    frm_ready = false;
    if (!ok) fix.cancel ();
    return ok ? 1 : 0;
}

uint8_t FC_NavigationBegin (uint32_t now) {
    if (!worker_on () || !navigationWorker.begin (now)) return 0;
    fix.running = navigationWorker.ext_token ();
    return 1;
}

void FC_NavigationCompute (void) {
    while (navigationWorker.phase () != NavigationWorker::Ready &&
           navigationWorker.phase () != NavigationWorker::Idle)
        navigationWorker.step ();
}

uint8_t FC_NavigationFinish (uint32_t now) {
    bool ok = navigationWorker.finish (now, work_rej);
    if (ok) read_nav (now);
    if (fix.state != ExtFix::Pending) return ok;

    // A queued fix can belong to a later frame than the one just finished.
    const uint32_t token = ok ? nav_pub.ext_token : fix.running;
    if (token == fix.token) fix.finish (ok ? nav_pub.ext_res : 0);
    return ok;
}

uint8_t FC_NavigationExternal (float x, float y, float h, float variance, uint32_t sample,
                               uint32_t token) {
    if (!worker_on () || !frm_ready || !token || fix.state != ExtFix::Free) return 0;
    nav_frm.ext_pos = Vec3 (x, y, h);
    nav_frm.ext_var = variance;
    nav_frm.ext_ms = sample;
    nav_frm.ext_token = token;
    nav_frm.flags |= NavigationWorker::External;
    fix.token = token;
    fix.state = ExtFix::Pending;
    return 1;
}

uint8_t FC_NavigationExternalResult (uint32_t token, uint8_t *accepted) {
    if (!accepted || fix.state != ExtFix::Done || fix.token != token) return 0;
    *accepted = fix.accepted;
    fix.state = ExtFix::Free;
    fix.token = 0;
    return 1;
}

void FC_NavigationWorkerStatus (uint32_t now, FC_WorkerStatus_t *out) {
    if (!out) return;
    NavigationWorker::Status s;
    navigationWorker.status (s);
    read_nav (now);
    out->epoch = s.epoch;
    out->published = s.published;
    out->overflows = s.overflows;
    out->deadlines = s.deadlines;
    out->cancelled = s.cancelled;
    out->age_ms = nav_pub.present ? uint32_t (now - nav_pub.time) : 0xffffffffU;
    out->active = worker_on () ? 1 : 0;
    out->busy = s.busy;
    out->queued = s.queued;
    out->fault = s.fault;
}

// Parameter edits stay pending until a complete configuration is valid.
uint8_t FC_GetParameter (uint16_t id, uint8_t pending, float *v) {
    if (!v || pending > 1) return 0;
    return (pending ? next_cfg : cfg).get (id, *v) ? 1 : 0;
}

uint8_t FC_SetParameter (uint16_t id, float v) {
    return !mission.active () && next_cfg.set (id, v) ? 1 : 0;
}

static void apply_cfg () {
    FC_ResetEstimator ();
    ++cfg_rev;
}

uint8_t FC_ApplyParameters (void) {
    if (mission.active () || !next_cfg.valid ()) return 0;
    cfg = next_cfg;
    apply_cfg ();
    return 1;
}

void FC_DiscardParameters (void) {
    next_cfg = cfg;
}

float FC_Parameter (uint16_t id) {
    float v = 0;
    cfg.get (id, v);
    return v;
}

uint32_t FC_ConfigurationRevision (void) {
    return cfg_rev;
}

void FC_ExportConfiguration (uint8_t b[FC_CONFIG_BYTES]) {
    cfg.encode (b);
}

uint8_t FC_ImportConfiguration (const uint8_t b[FC_CONFIG_BYTES]) {
    if (mission.active ()) return 0;
    Configuration cand;
    if (!cand.decode (b)) return 0;
    cfg = next_cfg = cand;
    apply_cfg ();
    return 1;
}

void FC_CalibrateImu (float v[6]) {
    if (FC_Parameter (19) != 0) {
        Vec3 a = cfg.calibration (32).apply (Vec3 (v[0], v[1], v[2]));
        v[0] = a.x;
        v[1] = a.y;
        v[2] = a.z;
    }
    if (FC_Parameter (20) != 0) {
        Vec3 g = cfg.calibration (48).apply (Vec3 (v[3], v[4], v[5]));
        v[3] = g.x;
        v[4] = g.y;
        v[5] = g.z;
    }
}

FC_STAGE uint8_t FC_MagneticRaw (int16_t mx, int16_t my, int16_t mz, float dt) {
    bool calibrated = FC_Parameter (11) != 0;
    Vec3 m (mx, my, mz);
    if (calibrated) m = cfg.calibration (64).apply (m);
    if (!mission.active ())
        return calibrated && FC_Magnetic (m.x, m.y, m.z, FC_Parameter (12), FC_Parameter (13), dt);
    // The motor field changes sharply on spool-up. Compare relative field
    // bearings only at cruise power, never with the disarmed field.
    if ((mission.state != Track && mission.state != Dwell && mission.state != Return) ||
        !(dt > 0 && dt <= .12f) || att.q.down_body ().z < .996f) return 0;
    float n = m.norm ();
    if (calibrated) m = att.q.rotate (m);
    if (!(n > 0 && m.x * m.x + m.y * m.y > .04f * n * n)) return 0;
    // Uncalibrated QMC6309 XY bearing increases with clockwise yaw on this board.
    float bearing = atan2f (m.y, m.x);
    if (!calibrated) bearing = inertial_yaw - bearing;
    if (!compass.n) {
        compass.angle = bearing;
        compass.norm = n;
    }
    float error = wrap (compass.angle - bearing);
    if (fabsf (n - compass.norm) > .15f * compass.norm || fabsf (error) > 8 * pi / 180) {
        if (compass.n < 25) compass.n = 0;
        return 0;
    }
    if (compass.n < 25) {
        ++compass.n;
        compass.angle -= error / compass.n;
        compass.norm += (n - compass.norm) / compass.n;
        return 0;
    }
    float next = clamp (compass.correction + error * dt * .01f, -pi / 180, pi / 180);
    float delta = next - compass.correction;
    compass.correction = next;
    if (delta == 0) return error == 0;
    att.q.integrate (att.q.down_body (), delta);
    inertial_yaw = wrap (inertial_yaw + delta);
    FC_State.yaw = wrap (inertial_yaw - field_zero);
    return 1;
}

uint8_t FC_Heading (float yaw, float variance, float dt) {
    return att.heading (yaw, variance, dt) ? 1 : 0;
}

// Plan validation is shared by the C adapter and the radio service.
static bool apply_plan (MissionPlan& src) {
    if (mission.active () || !src.count || src.count > MissionPlan::Capacity) return false;
    const float speed = src.limits.speed, acc = src.limits.acc;
    PositionConfig lim = cfg.position ();
    if (!finite (speed) || !finite (acc)) return false;
    if (speed > lim.speed + .00001f || acc > lim.acc + .00001f) return false;

    // Only speed and acceleration travel with a plan. Keep local PID limits.
    src.limits = lim;
    src.limits.speed = speed;
    src.limits.acc = acc;
    return mission.configure (src);
}

bool g9::flight::set_plan (const MissionPlan& src) {
    MissionPlan plan = src;
    return apply_plan (plan);
}

const MissionPlan& g9::flight::get_plan () {
    return mission.plan;
}

uint8_t FC_SetPlan (const FC_Plan_t *p) {
    if (!p || !p->count || p->count > MissionPlan::Capacity) return 0;

    MissionPlan plan;
    plan.count = p->count;
    plan.cruise_z = p->cruise_height;
    plan.dwell_sec = p->dwell;
    plan.arrival_radius = p->arrival_radius;
    plan.arrival_speed = p->arrival_speed;
    plan.fence = p->fence;
    plan.timeout = p->timeout;
    plan.limits.speed = p->speed;
    plan.limits.acc = p->acceleration;
    for (unsigned i = 0; i < p->count; ++i) {
        const float *pt = p->waypoint[i];
        plan.waypoint[i] = Vec3 (pt[0], pt[1], pt[2]);
    }
    return apply_plan (plan);
}

void FC_GetPlan (FC_Plan_t *p) {
    if (!p) return;

    const MissionPlan& plan = flight::get_plan ();
    p->count = plan.count;
    p->cruise_height = plan.cruise_z;
    p->speed = plan.limits.speed;
    p->acceleration = plan.limits.acc;
    p->dwell = plan.dwell_sec;
    p->arrival_radius = plan.arrival_radius;
    p->arrival_speed = plan.arrival_speed;
    p->fence = plan.fence;
    p->timeout = plan.timeout;
    for (unsigned i = 0; i < p->count; ++i) {
        const Vec3& pt = plan.waypoint[i];
        p->waypoint[i][0] = pt.x;
        p->waypoint[i][1] = pt.y;
        p->waypoint[i][2] = pt.z;
    }
}

uint8_t FC_Land (uint32_t now, uint8_t can_steer) {
    bool ok = mission.land (input (now), can_steer != 0);
    FC_Refresh (now);
    return ok ? 1 : 0;
}

/* Only after a stationary pad window. Preserve the heading reference. */
void FC_RestoreTilt (float ax, float ay, float az) {
    att.reset (Vec3 (ax, ay, az), inertial_yaw);
}

void FC_SeedAttitude (float ax, float ay, float az, float yaw) {
    att.reset (Vec3 (ax, ay, az), yaw);
    pad.n = 0;
    inertial_yaw = yaw;
    FC_State.yaw = wrap (yaw - field_zero);
}

uint8_t FC_Attitude (float ax, float ay, float az, float gx, float gy, float gz, float dt) {
    bool good = att.update (Vec3 (ax, ay, az), Vec3 (gx, gy, gz), dt);
    Vec3 e = att.q.euler ();
    FC_State.roll = e.x;
    FC_State.pitch = e.y;
    inertial_yaw = e.z;
    FC_State.yaw = wrap (e.z - field_zero);
    FC_State.accel_weight = att.acc_wgt;
    return good ? 1U : 0U;
}

uint8_t FC_Predict (float ax, float ay, float az, float dt) {
    // A dt-only call cannot invent acquisition timestamps for retained history.
    return !lag_on && nav.predict (att.q, Vec3 (ax, ay, az), dt) ? 1U : 0U;
}

uint8_t FC_PredictAt (float ax, float ay, float az, uint32_t now) {
    return FC_BoardPredict (ax, ay, az, now, 0);
}

FC_STAGE uint8_t FC_BoardPredict (float ax, float ay, float az, uint32_t now, uint8_t stopped) {
    pad_sample (now, stopped != 0);
    const Vec3 d = att.q.down_body ();
    if (worker_on ()) {
        if (has_pred && int32_t (now - pred_ms) <= 0) return 0;
        if (stopped) nav_frm.flags |= NavigationWorker::Stopped;
        nav_frm.time = now;
        nav_frm.world_down = att.q.rotate (Vec3 (ax, ay, az));
        nav_frm.yaw = inertial_yaw;
        nav_frm.tilt = d.z;
        nav_frm.down_x = d.x;
        nav_frm.down_y = d.y;
        has_pred = true;
        pred_ms = now;
        frm_ready = true;
        return 1;
    }

    Vec3 down (ax, ay, az);
    uint32_t span = has_pred ? uint32_t (now - pred_ms) : 8U;
    if (has_pred && int32_t (span) <= 0) return 0;
    if (!down.valid () || down.dot (down) > 16) {
#if G9_SYNCHRONOUS_DELAYED
        if (lag_on) delayed.invalidate ();
#endif
        return 0;
    }

    float dt = float (span) / 1000.0f;
    if (!lag_on) {
        has_pred = true;
        pred_ms = now;
        bool ok;
        if (stopped && nav.unaided (now)) {
            if (dt > .05f) return 0;
            float age = nav.has_flow || nav.has_ext ? dt : 0;
            nav.x.hold (age);
            nav.y.hold (age);
            ok = nav.height.predict (navigation_acceleration (att.q.rotate (down)).z, dt);
        } else {
            ok = nav.predict (att.q, down, dt);
        }
        flow_geom.push (now, nav.flow_alt (nav.height.position), inertial_yaw,
                        d.z, nav.tof_ms, ok && nav.hasTof, FlowView (d.x, d.y, nav.height.velocity));
        return ok;
    }
#if G9_SYNCHRONOUS_DELAYED
    if (!has_pred) {
        delayed.reset (now - 8);
        delayed.configure (cfg.flow (), uint16_t (FC_Parameter (22)), FC_Parameter (24),
                           uint16_t (FC_Parameter (23)));
        delayed.require_confidence (true);
        has_pred = true;
    }
    pred_ms = now;
    Vec3 a = navigation_acceleration (att.q.rotate (down));
    AxisFilter height = nav.height;
    if (!height.predict (a.z, dt)) {
        delayed.invalidate ();
        return 0;
    }
    if (!delayed.predict (now, a.x, a.y, nav.flow_alt (height.position),
                          inertial_yaw, d.z, nav.tof_ms, nav.hasTof,
                          stopped && nav.unaided (now), FlowView (d.x, d.y, height.velocity)))
        return 0;
    nav.height = height;
    sync_xy ();
    return 1;
#else
    return 0;
#endif
}

uint8_t FC_Range (float slant, uint32_t now) {
    return FC_BoardRange (slant, now, 0);
}

uint8_t FC_PredictionFailed (void) {
    return worker_on () && nav_pub.present && !nav_pub.pred_res;
}

uint8_t FC_LaunchRange (float slant, uint32_t now) {
    const Vec3 d = att.q.down_body ();
    const float corrected = slant + FC_Parameter (17);
    const float h = corrected * d.z + sensor_height_delta (d, range_arm ());
    /* The unknown resting clearance is in [0, 40] mm. Test distance
     * to that interval with the 30 mm model, without inflating the gate
     * as inertial covariance grows. */
    float gap = h - FC_State.height;
    float innovation = gap - clamp (gap, 0, .04f);
    if (!(corrected >= .04f && d.z >= .7f && h > 0 && h < .20f &&
          innovation * innovation <= 9 * RangeVar)) return 0;
    return FC_BoardRange (slant, now, 1);
}

uint8_t FC_BoardRange (float slant, uint32_t now, uint8_t stable) {
    // Keep the existing level datum, compensating only attitude-dependent motion.
    const Vec3 d = att.q.down_body ();
    float delta = sensor_height_delta (d, range_arm ());
    if (worker_on ()) {
        if (stable) nav_frm.flags |= NavigationWorker::StableRange;
        nav_frm.slant = slant + FC_Parameter (17);
        nav_frm.range_tilt = d.z;
        nav_frm.range_delta = delta;
        nav_frm.range_ms = now;
        nav_frm.flags |= NavigationWorker::Range;
        return 1;
    }
    return nav.range (slant + FC_Parameter (17), d.z, now, RangeVar, stable, delta) ? 1U : 0U;
}

uint8_t FC_Barometer (float h, uint32_t now) {
    if (worker_on ()) {
        nav_frm.barometer = h;
        nav_frm.baro_ms = now;
        nav_frm.flags |= NavigationWorker::Barometer;
        return 1;
    }
    return nav.barometer (h, now) ? 1U : 0U;
}

uint8_t FC_GyroSample (uint32_t now, float gx, float gy, float gz) {
    if (flow_gyro.push (now, gx, gy, gz)) return 1;
    prep_ok = false;
    return 0;
}

// Phase 5: the exposure ending at next - lag must already be fully sampled.
void FC_PrepGyro (uint32_t next) {
    prep_lag = uint16_t (FC_Parameter (18));
    prep_ms = next;
    prep_ok = prep_lag >= 8 && flow_gyro.mean (next, 8, prep_lag, prep_rate.x, prep_rate.y,
                                               &prep_rate.z, true);
}

uint8_t FC_FlowGyro (uint32_t now, uint16_t span, float *gx, float *gy, float *gz) {
    if (!gx || !gy || !gz) return 0;
    uint16_t lag = uint16_t (FC_Parameter (18));
    if (prep_ok && now == prep_ms && span == 8 && lag == prep_lag) {
        prep_ok = false;
        ++prepared;
        *gx = prep_rate.x;
        *gy = prep_rate.y;
        *gz = prep_rate.z;
        return 1;
    }
    return flow_gyro.mean (now, float (span), lag, *gx, *gy, gz);
}

void FC_FlowGap (void) {
    ++lost_flow;
    confidence.reset ();
#if G9_SYNCHRONOUS_DELAYED
    if (lag_on && !worker_on ()) delayed.flow_gap ();
#endif
    flow_res = 0;
    prep_ok = false;
    flow_vel.gap ();
}

static FC_STAGE uint8_t flow_update (const FC_Optical_t& burst, const Vec3& gyro) {
    uint32_t now = burst.time_ms;
    uint16_t width = burst.span_ms;
    flow_res = 0;
    FlowSample s;
    s.dx = burst.dx;
    s.dy = burst.dy;
    s.quality = burst.quality;
    s.observation = burst.observation;
    s.motion = burst.motion;
    s.shutter = burst.shutter;
    s.height = s.range_age = 0;
    s.tilt_cos = 1;
    s.gyro = gyro;

    s.dt = float (width) / 1000;
    if (lag_on) {
        if (!has_pred) { FC_FlowGap (); return 0; }
        if (worker_on ()) {
            if (!frm_ready || nav_frm.time != now) return 0;
            nav_frm.optical = s;
            nav_frm.opt_span = width;
            nav_frm.flags |= NavigationWorker::Flow;
            return 2;
        }
#if G9_SYNCHRONOUS_DELAYED
        flow_res = uint8_t (delayed.observe (s, now, width));
        sync_xy ();
        Vec3 body = to_body (delayed.meas_vel, inertial_yaw);
        FC_State.flow_forward = body.x;
        FC_State.flow_right = body.y;
        return flow_res;
#else
        return 0;
#endif
    }

    FlowGeometryMean geom;
    uint16_t lag = uint16_t (FC_Parameter (22));
    if (has_pred && flow_geom.mean (now, width, lag, geom)) {
        s.height = geom.eff_alt;
        s.range_age = geom.range_age;
#if G9_SYNCHRONOUS_DELAYED
    } else if (!has_pred && !lag) {
        s.height = nav.flow_alt (nav.height.position);
        Vec3 d = att.q.down_body ();
        s.tilt_cos = d.z;
        geom.view = FlowView (d.x, d.y, nav.height.velocity);
        s.range_age = nav.hasTof ? float (uint32_t (now - nav.tof_ms)) * .001f : 1.0e6f;
        // Untimed FC_Predict callers supply only the current pose.
        sin_cos (inertial_yaw, geom.sin_div_h, geom.cos_div_h);
        geom.eff_alt = 1;
        geom.var_ratio = 0;
#endif
    } else {
        ++lost_win;
        flow_res = FC_FLOW_GEOMETRY;
        flow_vel.gap ();
        confidence.reset ();
        return 0;
    }
    const FlowStream::FilterState prior = flow_vel.filter_state ();
    if (!flow_vel.ingest (s, geom, now, width)) {
        flow_res = FC_FLOW_IMAGE;
        confidence.reset ();
        return 0;
    }
    FC_State.flow_forward = flow_vel.raw.x;
    FC_State.flow_right = flow_vel.raw.y;
    // Use clean velocity samples during launch acquisition, while route
    // authority still requires the full confidence window.
    bool locked = confidence.push (s, now, width);
    if (!locked && !(mission.state == Takeoff && !mission.acquired && !nav.has_flow && confidence.streak () >= 9)) {
        flow_res = confidence.streak () ? FC_FLOW_ACQUIRING : FC_FLOW_IMAGE;
        return 0;
    }
    float var = flow_vel.variance + geom.err_sq (FC_Parameter (24), s.dt);
    if (nav.flow_world (flow_vel.filtered, locked ? var : 4 * var, now, locked)) {
        if (!locked) {
            flow_res = FC_FLOW_ACQUIRING;
            return 0;
        }
        ++fused_flow;
        flow_res = FC_FLOW_FUSED;
        return 1;
    }
    flow_res = FC_FLOW_INNOVATION;
    if (nav.valid_xy (now)) flow_vel.reject (prior);
    else {
        confidence.reset ();
        flow_vel.gap ();
    }
    return 0;
}

void FC_BoardOptical (const FC_Optical_t *burst) {
    Vec3 gyro;
    if (!FC_FlowGyro (burst->time_ms, burst->span_ms, &gyro.x, &gyro.y, &gyro.z)) {
        FC_FlowGap ();
        flow_res = FC_FLOW_GYRO;
        return;
    }
    flow_update (*burst, gyro);
}

// Scalar adapter for host replay with a pre-integrated gyro window.
uint8_t FC_Flow (int16_t dx, int16_t dy, uint8_t quality, uint8_t obs, uint8_t motion,
                 uint32_t shutter, float dt, float gx, float gy, float gz, uint32_t now) {
    if (finite (dt) && dt >= .001999f && dt <= .050001f) {
        uint16_t width = uint16_t (dt * 1000 + .5f);
        if (fabsf (dt * 1000 - float (width)) <= .001f) {
            const FC_Optical_t burst = {now, shutter, dx, dy, width, quality, obs, motion};
            return flow_update (burst, Vec3 (gx, gy, gz));
        }
    }
    FC_FlowGap ();
    return 0;
}

uint8_t FC_Magnetic (float mx, float my, float mz, float norm, float decl, float dt) {
    return att.magnetic (Vec3 (mx, my, mz), norm, decl, dt) ? 1U : 0U;
}

uint8_t FC_External (float x, float y, float h, float variance, uint32_t sample, uint32_t now) {
    if (worker_on ()) return 0; // Deferred callers must reserve/complete a token.
    if (!lag_on) {
        bool ok = nav.external (Vec3 (x, y, h), variance, sample, now);
        if (ok) ++ext_count;
        return ok ? 1U : 0U;
    }
#if G9_SYNCHRONOUS_DELAYED
    Vec3 position (x, y, h);
    if (!has_pred || !position.valid () || position.norm () > 100 || !finite (variance) ||
        variance < .0001f || variance > 1 || !fresh (now, sample, 100) ||
        (nav.has_ext && int32_t (sample - nav.ext_ms) <= 0)) {
        ++nav.rej_ext;
        return 0;
    }
    // Height retains the existing bounded current-time compensation. Stage it
    // first; only a successful horizontal pair permits committing all three.
    AxisFilter height = nav.height;
    float age = float (now - sample) / 1000.0f;
    if (!height.observe (h + height.velocity * age, variance + .25f * age * age, 0) ||
        !delayed.external (x, y, variance, sample)) {
        ++nav.rej_ext;
        return 0;
    }
    nav.height = height;
    nav.has_ext = true;
    nav.ext_ms = sample;
    ++ext_count;
    sync_xy ();
    return 1;
#else
    return 0;
#endif
}

void FC_NavigationDiagnostics (uint32_t now, FC_NavDiagnostics_t *r) {
    if (!r) return;
    r->prepared = prepared;
    r->missing = lost_flow;
    r->window = lost_win;
    r->optical = flow_vel.rejected;
    r->innovation = nav.rej_flow;
    if (worker_on ()) {
        r->window += work_rej[0];
        r->optical = work_rej[1];
        r->innovation = work_rej[2];
        read_nav (now);
        r->enabled = 1;
        r->valid = nav_pub.valid_xy;
        r->flow_result = nav_pub.flow_res;
        r->pending_flow = nav_pub.pend_flow;
        r->accepted_flow = nav_pub.flow_ok;
        r->rejected_queue = nav_pub.rej_queue;
        r->accepted_external = nav_pub.ext_ok;
        r->window_end_age_ms =
            nav_pub.has_flow ? uint32_t (now - nav_pub.flow_end_ms) : 0xffffffffU;
        return;
    }
    r->enabled = lag_on ? 1 : 0;
    r->valid = valid_xy (now) ? 1 : 0;
    r->flow_result = flow_res;
#if G9_SYNCHRONOUS_DELAYED
    if (lag_on) {
        r->window += delayed.rej_geom;
        r->optical = delayed.rej_opt;
        r->innovation = delayed.rej_innov;
    }
    r->pending_flow = lag_on ? uint8_t (delayed.pend_flow ()) : 0;
    r->accepted_flow = lag_on ? delayed.accepted : fused_flow;
    r->rejected_queue = lag_on ? delayed.rej_queue : 0;
    r->accepted_external = ext_count;
    r->window_end_age_ms =
        lag_on ? (delayed.has_flow () ? uint32_t (now - delayed.flow_end_ms ()) : 0xffffffffU)
               : (nav.has_flow ? uint32_t (now - nav.flow_ms) : 0xffffffffU);
#else
    r->pending_flow = 0;
    r->accepted_flow = fused_flow;
    r->rejected_queue = 0;
    r->accepted_external = ext_count;
    r->window_end_age_ms = nav.has_flow ? uint32_t (now - nav.flow_ms) : 0xffffffffU;
#endif
}

void FC_HoldVelocity (float x, float y, float gain, float limit, float *forward, float *right) {
    Vec3 error (x - FC_State.x, y - FC_State.y, 0);
    Vec3 command = to_body (g9::limit (error * gain, limit), FC_State.yaw);
    *forward = command.x;
    *right = command.y;
}

void FC_Refresh (uint32_t now) {
    const MissionInput state = input (now);
    // A navigation publication can precede the next mission tick by
    // six milliseconds. Never publish a live leg with an expired fix.
    if (!state.valid_xy && mission.acquired &&
        (mission.state == Track || mission.state == Return || mission.state == Dwell ||
         mission.state == Takeoff))
        mission.lose_horizontal (state.ground_start);
    FC_State.sample_ms = now;
    FC_State.x = state.position.x;
    FC_State.y = state.position.y;
    FC_State.height = state.position.z;
    FC_State.vx = state.velocity.x;
    FC_State.vy = state.velocity.y;
    FC_State.climb = state.velocity.z;
    Vec3 b = to_body (state.velocity, FC_State.yaw);
    FC_State.forward = b.x;
    FC_State.right = b.y;
    FC_State.horizontal_valid = state.valid_xy;
    FC_State.vertical_valid = state.valid_z;

    if (worker_on ()) {
        const NavigationWorker::Publication& p = nav_pub;
        b = to_body (p.world_vel, inertial_yaw);
        FC_State.flow_forward = b.x;
        FC_State.flow_right = b.y;
        FC_State.flow_age_ms = p.has_flow ? uint32_t (now - p.flow_ms) : 0xffffffffU;
        FC_State.range_age_ms = p.has_range ? uint32_t (now - p.range_ms) : 0xffffffffU;
        FC_State.baro_age_ms = p.has_baro ? uint32_t (now - p.baro_ms) : 0xffffffffU;
        FC_State.rejected_flow = p.rej_flow;
        FC_State.rejected_range = p.rej_range;
        FC_State.rejected_external = p.rej_ext;
        FC_State.position_variance = p.pos_var;
        FC_State.velocity_variance = p.vel_var;
    } else {
        FC_State.flow_age_ms = nav.has_flow ? uint32_t (now - nav.flow_ms) : 0xffffffffU;
        FC_State.range_age_ms = nav.hasTof ? uint32_t (now - nav.tof_ms) : 0xffffffffU;
        FC_State.baro_age_ms = nav.has_baro ? uint32_t (now - nav.baro_ms) : 0xffffffffU;
        FC_State.rejected_flow = nav.rej_flow + flow_vel.rejected;
#if G9_SYNCHRONOUS_DELAYED
        if (lag_on)
            FC_State.rejected_flow =
                delayed.rej_geom + delayed.rej_opt + delayed.rej_innov + delayed.rej_queue;
#endif
        FC_State.rejected_range = nav.rej_range;
        FC_State.rejected_external = nav.rej_ext;
        FC_State.position_variance = fmaxf (nav.x.P[0][0], nav.y.P[0][0]);
        FC_State.velocity_variance = fmaxf (nav.x.P[1][1], nav.y.P[1][1]);
    }

    FC_State.mission_state = uint8_t (mission.state);
    FC_State.mission_reason = uint8_t (mission.reason);
    FC_State.mission_active = mission.active () ? 1U : 0U;
    FC_State.mission_xy_acquired = mission.acquired;
    FC_State.waypoint = mission.index;
    FC_State.completed = mission.completed;
    FC_State.stop_motors = mission.stop_mot ? 1U : 0U;
    FC_State.target_x = mission.target.x;
    FC_State.target_y = mission.target.y;
    FC_State.target_height = mission.target.z;
    FC_State.command_forward = mission.control.body_cmd.x;
    FC_State.command_right = mission.control.body_cmd.y;
    FC_State.command_climb = mission.control.body_cmd.z;
    FC_State.yaw_target = mission.yaw_ref;
    FC_State.origin_x = mission.origin.x;
    FC_State.origin_y = mission.origin.y;
    FC_State.origin_height = mission.origin.z;
    FC_State.total_time = mission.total_sec;
    FC_State.state_time = mission.state_sec;
}

FC_STAGE uint8_t FC_StartMission (uint32_t now, uint8_t low) {
    MissionInput i = input (now, true);
    i.low_bat = low != 0;
    if (pressure_first) i.position.z = i.velocity.z = 0;
    const Vec3 launch_xy (i.position.x, i.position.y, 0);
    i.position.x = i.position.y = 0;
    bool ok = launch_xy.valid () && mission.start (i);
    if (ok) {
        pivot = launch_xy;
        field_zero = pad.n && now - pad.last <= 40 &&
                     pad.sx * pad.sx + pad.sy * pad.sy > .25f * pad.n * pad.n
                   ? atan2f (pad.sy, pad.sx) : inertial_yaw;
        sin_cos (field_zero, field_sin, field_cos);
        FC_State.yaw = wrap (inertial_yaw - field_zero);
        mission.yaw_ref = 0;
        pad.n = compass.n = 0;
        compass.correction = 0;
    }
    FC_Refresh (now);
    return ok ? 1U : 0U;
}

void FC_SeedTakeoffClimb (void) {
    if (mission.state != Takeoff) return;
    const float v = clamp ((mission.target.z - mission.origin.z) * mission.plan.limits.alt_kp,
                           0.f, mission.plan.limits.climb);
    mission.control.body_cmd.z = mission.control.world_cmd.z = v;
    FC_State.command_climb = v;
}

void FC_StopMission (void) {
    mission.stop ();
    FC_Refresh (FC_State.sample_ms);
}

FC_STAGE void FC_MissionTick (uint32_t now, float dt, uint8_t low, uint8_t critical, uint8_t can_steer) {
    MissionInput i = input (now);
    i.low_bat = low != 0;
    i.crit_bat = critical != 0;
    mission.update (i, dt, can_steer != 0);
    FC_Refresh (now);
}

const char *FC_MissionStateText (void) {
    switch (FC_State.mission_state) {
    case Takeoff:
        return "TAKEOFF";
    case Track:
        return "TRACK";
    case Dwell:
        return "DWELL";
    case Land:
        return "LAND";
    case Done:
        return "DONE";
    case Fault:
        return "FAULT";
    case Return:
        return "RETURN";
    case Hold:
        return "HOLD";
    default:
        return "IDLE";
    }
}
