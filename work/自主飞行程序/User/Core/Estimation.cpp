#include "Estimation.hpp"
#include <string.h>

namespace g9 {
Calibration3::Calibration3 () {
    memset (matrix, 0, sizeof (matrix));
    for (unsigned i = 0; i < 3; ++i) matrix[i][i] = 1;
}

Vec3 Calibration3::apply (const Vec3& raw) const {
    Vec3 b = raw - bias;
    return Vec3 (matrix[0][0] * b.x + matrix[0][1] * b.y + matrix[0][2] * b.z,
                 matrix[1][0] * b.x + matrix[1][1] * b.y + matrix[1][2] * b.z,
                 matrix[2][0] * b.x + matrix[2][1] * b.y + matrix[2][2] * b.z);
}

bool Calibration3::valid () const {
    if (!bias.valid ()) return false;
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 3; ++j)
            if (!finite (matrix[i][j]) || fabsf (matrix[i][j]) > 100) return false;
    float d = matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
              matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
              matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
    float scale = 1;
    for (unsigned row = 0; row < 3; ++row)
        scale *= Vec3 (matrix[row][0], matrix[row][1], matrix[row][2]).norm ();
    // Relative volume, not an absolute determinant threshold: magnetic raw-count
    // to microtesla matrices legitimately have determinants much smaller than 1e-6.
    return finite (scale) && scale > 1.e-18f && fabsf (d) > .05f * scale;
}

void Attitude::reset (const Vec3& down, float yaw) {
    q.seed (down, yaw);
    corr = Vec3 ();
    acc_wgt = 0;
    rej_acc = rej_mag = rej_gyro = 0;
}

bool Attitude::update (const Vec3& down, const Vec3& gyro, float dt) {
    float rate2 = gyro.dot (gyro);
    if (!gyro.valid () || rate2 > 1600 || !finite (dt) || dt <= 0 || dt > .02f) {
        ++rej_gyro;
        return false;
    }
    Vec3 error, expect = q.down_body ();
    acc_wgt = 0;
    float n = down.norm ();
    if (down.valid () && n > .1f && n < 2) {
        Vec3 unit = down * (1 / n);
        error = unit.cross (expect);
        acc_wgt = clamp (1 - fabsf (n - 1) / .2f, 0, 1) * clamp (1 - error.norm () / .5f, 0, 1);
    }
    if (acc_wgt <= 0) ++rej_acc;
    error = error * acc_wgt;

    // Gravity cannot observe spin about the vertical. Forget stale tilt errors
    // even when the accelerometer is rejected (time constant: two seconds).
    corr = (corr - expect * corr.dot (expect)) * (1 - .5f * dt);
    if (rate2 < 1 && acc_wgt > .5f) corr = corr + error * (.1f * dt);
    if (corr.dot (corr) > .0225f) corr = limit (corr, .15f);
    q.integrate (gyro + error * .2f + corr, dt);
    return true;
}

bool Attitude::heading (float observed, float variance, float dt) {
    if (!finite (observed) || !finite (variance) || variance <= 0 || !finite (dt) || dt <= 0 ||
        dt > .2f)
        return false;
    float error = wrap (observed - q.euler ().z);
    if (fabsf (error) > pi / 3) return false;
    float gain = clamp (.01f / variance, 0, 1);
    q.integrate (q.down_body () * clamp (error * gain, -.15f, .15f), dt);
    return true;
}

bool Attitude::magnetic (const Vec3& field, float reference, float decl, float dt) {
    float n = field.norm ();
    if (!field.valid () || !finite (reference) || reference <= 0 || n < .7f * reference ||
        n > 1.3f * reference || !finite (decl)) {
        ++rej_mag;
        return false;
    }
    Vec3 world = q.rotate (field);
    if (sqrtf (world.x * world.x + world.y * world.y) < .2f * n) {
        ++rej_mag;
        return false;
    }
    float error = wrap (decl - atan2f (world.y, world.x));
    if (!heading (q.euler ().z + error, .04f, dt)) {
        ++rej_mag;
        return false;
    }
    return true;
}

void AxisFilter::reset (float p, float v) {
    position = p;
    velocity = v;
    bias = 0;
    rejected = 0;
    memset (P, 0, sizeof (P));
    P[0][0] = .01f;
    P[1][1] = .04f;
    P[2][2] = .09f;
}

void AxisFilter::hold (float dt) {
    // Stopping dead reckoning does not measure position. Retain its variance.
    float var = P[0][0];
    if (velocity || bias || P[0][1] || P[0][2]) reset (position);
    P[0][0] = var + .01f * dt;
}

bool AxisFilter::predict (float a, float dt) {
    if (!finite (a) || fabsf (a) > 100 || !finite (dt) || dt <= 0 || dt > .05f) return false;
    float d2 = .5f * dt * dt;
    position += velocity * dt + (a - bias) * d2;
    velocity += (a - bias) * dt;
    // Analytic F P F^T for F=[1 dt -dt^2/2;0 1 -dt;0 0 1].
    // Six unique entries avoid two generic matrix products on Cortex-M3 soft float.
    float next[3][3];
    next[0][0] = P[0][0] + 2 * dt * P[0][1] - 2 * d2 * P[0][2] + dt * dt * P[1][1] -
                 2 * dt * d2 * P[1][2] + d2 * d2 * P[2][2];
    next[0][1] = next[1][0] =
        P[0][1] + dt * P[1][1] - dt * P[0][2] - (dt * dt + d2) * P[1][2] + dt * d2 * P[2][2];
    next[0][2] = next[2][0] = P[0][2] + dt * P[1][2] - d2 * P[2][2];
    next[1][1] = P[1][1] - 2 * dt * P[1][2] + dt * dt * P[2][2];
    next[1][2] = next[2][1] = P[1][2] - dt * P[2][2];
    next[2][2] = P[2][2];
    // White acceleration error and bias random walk. SI: (m/s^2)^2 and (m/s^2)^2/s.
    next[0][0] += .25f * d2 * d2;
    next[0][1] += .25f * d2 * dt;
    next[1][0] += .25f * d2 * dt;
    next[1][1] += .25f * dt * dt;
    next[2][2] += .0001f * dt;
    memcpy (P, next, sizeof (P));
    return true;
}

bool AxisFilter::observe (float value, float variance, unsigned c, float gate) {
    if (!finite (value) || !finite (variance) || variance <= 0 || c > 1 || !finite (gate) ||
        gate <= 0) {
        ++rejected;
        return false;
    }
    float state[3] = {position, velocity, bias};
    float innov = value - state[c], s = P[c][c] + variance;
    if (!finite (s) || s <= 0 || innov * innov > gate * gate * s) {
        ++rejected;
        return false;
    }
    float k[3], next[3][3];
    for (unsigned i = 0; i < 3; ++i) {
        k[i] = P[i][c] / s;
        state[i] += k[i] * innov;
    }
    // Joseph update: preserves positive semidefinite covariance at float precision.
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = i; j < 3; ++j) {
            next[i][j] = next[j][i] = P[i][j] - k[i] * P[c][j] - P[i][c] * k[j] + k[i] * s * k[j];
        }
    memcpy (P, next, sizeof (P));
    position = state[0];
    velocity = state[1];
    bias = state[2];
    return true;
}

void Navigation::reset () {
    x.reset ();
    y.reset ();
    height.reset ();
    has_flow = hasTof = has_baro = has_ext = baro_adj = lifted = false;
    flow_ms = tof_ms = baro_ms = ext_ms = 0;
    pressure_first = false;
    clearance = floor_offset = baro_bias = 0;
    rej_flow = rej_range = rej_ext = 0;
}

bool Navigation::predict (const Quaternion& q, const Vec3& down, float dt) {
    if (!down.valid () || down.dot (down) > 16) return false;
    Vec3 a = navigation_acceleration (q.rotate (down));
    return x.predict (a.x, dt) && y.predict (a.y, dt) && height.predict (a.z, dt);
}

bool Navigation::flow (const Vec3& b, float yaw, float variance, uint32_t now) {
    return flow_world (to_world (b, yaw), variance, now);
}

bool Navigation::flow_world (const Vec3& w, float variance, uint32_t now, bool qualified) {
    if (!w.valid () || w.dot (w) > 9 || !finite (variance) || variance <= 0 ||
        (has_flow && now == flow_ms)) {
        ++rej_flow;
        return false;
    }
    AxisFilter nx = x, ny = y;
    if (!nx.observe (w.x, variance, 1) || !ny.observe (w.y, variance, 1)) {
        ++rej_flow;
        return false;
    }
    x = nx;
    y = ny;
    if (qualified) {
        flow_ms = now;
        has_flow = true;
    }
    return true;
}

void Navigation::start_on_pad (float reference) {
    // A live near-field return establishes the launch datum, not a range
    // observation. Keep the last real barometer timestamp and XY state.
    height.reset ();
    baro_bias = reference;
    baro_adj = true;
    hasTof = lifted = false;
    clearance = floor_offset = 0;
}

void Navigation::pressure_mode (bool enabled, float reference) {
    if (enabled && !pressure_first) {
        height.reset ();
        baro_bias = reference;
        baro_adj = true;
        // A range observed while carrying the disarmed board may be stale.
        hasTof = hasTof && (int32_t)(baro_ms - tof_ms) <= 120;
        floor_offset = hasTof ? -clearance : 0;
    }
    if (!enabled && pressure_first) {
        // Resume a surface-relative estimate only after a new range fix.
        height.reset ();
        hasTof = lifted = baro_adj = false;
    }
    pressure_first = enabled;
}

bool Navigation::range (float slant, float tilt, uint32_t now, float variance, bool reacquire,
                        float height_delta) {
    if (!finite (slant) || slant < .04f || slant > 4 || !finite (tilt) || tilt < .7f ||
        tilt > 1.001f || !finite (height_delta) || !finite (variance) || variance <= 0 ||
        (hasTof && now == tof_ms)) {
        ++rej_range;
        return false;
    }
    float h = slant * tilt + height_delta;
    if (pressure_first) {
        // Optical scale follows the local surface. Learn its offset while
        // pressure is fresh. Never use an unanchored step as a climb.
        if (has_baro && fresh (now, baro_ms, 200))
            floor_offset = height.position - h;
        else {
            // Rebase the first pair without turning the lens offset into a
            // velocity innovation. Subsequent deltas use the same surface.
            bool anchor = hasTof && fresh (now, tof_ms, 120);
            if (fabsf (height.position - h - floor_offset) > .15f ||
                (anchor ? !height.observe (h + floor_offset, variance, 0)
                        : !reacquire || h >= .2f)) {
                ++rej_range;
                return false;
            }
            if (!anchor) floor_offset = height.position - h;
        }
    } else {
        if ((!hasTof && !has_baro) ||
            (reacquire && (!hasTof || !fresh (now, tof_ms, 300)) &&
             (!has_ext || !fresh (now, ext_ms, 200)))) {
            /* A near-floor reacquisition can occur during a climb. Keep
             * the predicted speed on that event to avoid a D kick. */
            height.reset (h, reacquire && h < .20f && !hasTof ? height.velocity : 0);
            baro_adj = false;
        }
        if (!height.observe (h, variance, 0)) {
            ++rej_range;
            return false;
        }
    }
    clearance = h;
    lifted = h >= .15f;
    hasTof = true;
    tof_ms = now;
    return true;
}

bool Navigation::barometer (float h, uint32_t now, float variance) {
    if (!finite (h) || fabsf (h) > 100 || !finite (variance) || variance <= 0 ||
        (has_baro && now == baro_ms))
        return false;
    if (!baro_adj) {
        baro_bias = h - height.position;
        baro_adj = true;
    }
    if (pressure_first) {
        // Before the first surface fix, reject implausible below-pad spikes.
        if ((!hasTof && h - baro_bias < -.2f) ||
            fabsf (h - baro_bias - height.position) > .8f) return false;
        variance = .04f;
    }
    // TOF anchors slow barometric offset only while a recent range is available.
    if (!pressure_first && hasTof && fresh (now, tof_ms, 120)) {
        baro_bias += .01f * clamp (h - height.position - baro_bias, -.5f, .5f);
        variance *= 4;
    }
    if (!height.observe (h - baro_bias, variance, 0)) return false;
    has_baro = true;
    baro_ms = now;
    return true;
}

bool Navigation::external (const Vec3& p, float variance, uint32_t sample, uint32_t now) {
    if (!p.valid () || p.norm () > 100 || !finite (variance) || variance < .0001f || variance > 1 ||
        !fresh (now, sample, 100) || (has_ext && int32_t (sample - ext_ms) <= 0)) {
        ++rej_ext;
        return false;
    }
    // Bounded constant-velocity delay compensation (not a delayed-state EKF).
    float age = float (uint32_t (now - sample)) * .001f;
    Vec3 current = p + velocity () * age;
    variance += .25f * age * age;
    AxisFilter nx = x, ny = y, nh = height;
    if (!nx.observe (current.x, variance, 0) || !ny.observe (current.y, variance, 0) ||
        !nh.observe (current.z, variance, 0)) {
        ++rej_ext;
        return false;
    }
    x = nx;
    y = ny;
    height = nh;
    ext_ms = sample;
    has_ext = true;
    return true;
}

bool Navigation::valid_xy (uint32_t now) const {
    return (has_flow && fresh (now, flow_ms, 200)) && finite (x.velocity) && finite (y.velocity) &&
           x.P[1][1] < .25f && y.P[1][1] < .25f;
}

bool Navigation::valid_z (uint32_t now) const {
    return ((hasTof && fresh (now, tof_ms, 120)) || (has_baro && fresh (now, baro_ms, 200))) &&
           finite (height.position) && height.P[0][0] < .5f;
}
}
