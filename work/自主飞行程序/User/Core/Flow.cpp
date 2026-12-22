#include "Flow.hpp"
#include "FlowGeometry.hpp"

namespace g9 {
template <unsigned N> bool GyroHistory<N>::push (uint32_t time, float gx, float gy, float gz) {
    if (!finite (gx) || !finite (gy) || !finite (gz) ||
        fabsf (gx) > 40 || fabsf (gy) > 40 || fabsf (gz) > 40) {
        reset ();
        return false;
    }
    unsigned last = head ? head - 1U : N - 1U;
    if (count && int32_t (time - samples[last].time) <= 0) return false;
    samples[head].time = time;
    samples[head].rate = Vec3 (gx, gy, gz);
    if (++head == N) head = 0;
    if (count < N) ++count;
    return true;
}

template <unsigned N> bool GyroHistory<N>::mean (uint32_t opt_ms, float win_ms, uint16_t lag_ms, float& gx, float& gy,
                       float *gz, bool complete) const {
    const float epsilon = .0001f;
    if (count < 2 || !finite (win_ms) || win_ms < 2 - epsilon || win_ms > 50 + epsilon ||
        lag_ms > 80)
        return false;
    win_ms = clamp (win_ms, 2, 50);
    uint32_t end = opt_ms - lag_ms;
    unsigned index = head ? head - 1U : N - 1U;
    const Sample *newer = &samples[index];
    int32_t last_off = int32_t (newer->time - end);
    if (last_off < (complete ? 0 : -MaximumTailMs)) return false;
    float begin = -win_ms, covered = 0;
    Vec3 sum;
    if (last_off < 0) {
        float width = -fmaxf (begin, float (last_off));
        sum = newer->rate * width;
        covered = width;
    }
    for (unsigned n = 1; n < count; ++n) {
        index = index ? index - 1U : N - 1U;
        const Sample& older = samples[index];
        int32_t old_off = int32_t (older.time - end), new_off = int32_t (newer->time - end);
        // Skip samples newer than the exposure using integer timestamps.
        if (old_off >= 0) {
            newer = &older;
            continue;
        }
        float left = fmaxf (begin, float (old_off)), right = fminf (0, float (new_off));
        if (right > left) {
            uint32_t span = newer->time - older.time;
            if (span > MaximumGapMs) return false;
            // Integral of the linear segment, evaluated only in the overlap.
            float width = right - left;
            float frac = (left + right - 2 * float (old_off)) / (2 * float (span));
            sum = sum + (older.rate + (newer->rate - older.rate) * frac) * width;
            covered += width;
        }
        if (float (old_off) <= begin + epsilon) break;
        newer = &older;
    }
    if (fabsf (covered - win_ms) > epsilon) return false;
    gx = sum.x / win_ms;
    gy = sum.y / win_ms;
    if (gz) *gz = sum.z / win_ms;
    return true;
}

template class GyroHistory<144>;
template class GyroHistory<72>;

static const uint8_t min_qual[3] = {0x19, 0x46, 0x55};
static const uint32_t max_shut[3] = {0xff80, 0xff80, 0x025998};

// The PAA3905 false-motion test pairs a long exposure with LOW quality.
// At long exposure require the strictest of the three feature floors.
// convert() keeps these readings at base variance even after acquisition.
static bool usable_image (const FlowSample& s, unsigned mode) {
    return mode < 3 && (s.observation & 63) == 63 && s.shutter && s.shutter <= 0x7fffffU &&
           s.quality >= (s.shutter >= max_shut[mode] ? min_qual[2] : min_qual[mode]);
}

bool FlowConfidence::push (const FlowSample& s, uint32_t stamp, uint16_t span) {
    unsigned mode = s.observation >> 6;
    // TIM1 and the millisecond clock are separate. A complete burst can
    // straddle an extra millisecond without missing an exposure.
    if (!usable_image (s, mode) || (s.motion & 1) || span < 7 || span > 9) {
        reset ();
        return false;
    }
    if (!credit || stamp - last != span) credit = 1;
    else if (!ready ()) credit += span;
    last = stamp;
    return ready ();
}

bool FlowVelocity::convert (const FlowSample& s, const Vec3& arm, const FlowView& view,
                            float *step, bool allow_warning) {
    unsigned mode = s.observation >> 6;
    float spin2 = s.gyro.dot (s.gyro);
    // PAA3905 Motion bit 0 warns about the surface. A warning can only
    // support an existing track, with stricter image and geometry limits.
    bool warning = (s.motion & 1) != 0;
    bool bad = mode >= 3 || (s.observation & 0x3f) != 0x3f;
    if (warning && (bad || !allow_warning || s.height < .15f || s.range_age > .064f ||
                    s.quality < 80 || s.quality < min_qual[mode] || s.shutter >= max_shut[mode] ||
                    s.dt > .012f || spin2 > 1))
        bad = true;
    if (mode < 3 && s.quality < min_qual[mode] && s.shutter >= max_shut[mode]) bad = true;
    float cos2 = 1 - view.dx * view.dx - view.dy * view.dy;
    if (bad || !(cos2 > .57f) || !finite (view.climb) || !arm.valid () ||
        s.quality < config.min_qual || s.dx == 32767 || s.dx == -32768 || s.dy == 32767 ||
        s.dy == -32768 || !finite (s.dt) || s.dt < .002f || s.dt > .05f || !finite (s.height) ||
        s.height < config.min_alt || s.height > config.max_alt || !finite (s.tilt_cos) ||
        s.tilt_cos < FlowTiltMin || s.tilt_cos > 1.001f || !finite (s.range_age) || s.range_age < 0 ||
        s.range_age > .1f || !s.gyro.valid () || spin2 > 16 || !finite (config.rad_count) ||
        config.rad_count <= 0 || config.rad_count > .01f || !finite (config.rot_gain) ||
        fabsf (config.rot_gain) > 3 || !finite (config.cut_hz) || config.cut_hz < 0) {
        ++rejected;
        gap ();
        return false;
    }
    // The factory's sensor axes and empirical rotation scale are preserved as defaults.
    // No-motion with healthy texture is a valid zero increment; it is not data loss.
    float dx = (s.motion & 0x80) ? float (s.dx) : 0, dy = (s.motion & 0x80) ? float (s.dy) : 0;
    // Image-centre depth on a horizontal plane. Height uses the level range
    // datum. The two windows are at the same nominal height.
    float ct = sqrtf (1 - view.dx * view.dx), dz = sqrtf (cos2);
    float depth = (s.height - sensor_height_delta (Vec3 (view.dx, view.dy, dz), arm)) / dz;
    // Remove image rotation, then the velocity of the optical centre about
    // the IMU. The measured axes are tilted, not horizontal heading axes.
    Vec3 offset = s.gyro.cross (arm);
    float bx = (-dx * config.rad_count / s.dt - s.gyro.y * config.rot_gain) * depth - offset.x;
    float by = (-dy * config.rad_count / s.dt + s.gyro.x * config.rot_gain) * depth - offset.y;
    raw.x = (bx + view.dx * view.climb) / ct;
    raw.y = ((by + view.dy * view.climb) * ct + view.dx * view.dy * raw.x) / dz;
    raw.z = 0;
    if (!(depth > 0) || !(raw.dot (raw) <= 9)) {
        ++rejected;
        gap ();
        return false;
    }
    // Scale both body axes after tilt reconstruction and before field rotation.
    raw.x *= 1.08f;
    raw.y *= .85f;
    // Inverting the two horizontal projections has singular values 1 and
    // 1/dz. Both axes share one variance, so use the larger amplification.
    float scale = depth / dz;
    if (step) *step = scale * config.rad_count / s.dt;
    float sigma = .02f + .1f * scale / (float (s.quality) * .04f + 1);
    // Only tighten the optical noise term. Delayed fusion separately accounts
    // for count quantization and uncertainty in the exposure geometry.
    if (warning || s.height < .15f || s.range_age > .064f || s.dt > .012f || spin2 > 1 ||
        s.quality < min_qual[mode] || s.shutter >= max_shut[mode])
        streak = 0;
    else if (streak < 16)
        ++streak;
    if (streak >= 16) sigma *= .5f;
    else if (streak >= 8) sigma *= .75f;
    // A stripe can move the tracked centroid off-axis even with high SQUAL.
    // Yaw gives tangential motion, climb gives radial motion. At level the
    // two terms are orthogonal for one feature. Keep the yaw allowance;
    // budget 0.2 for radial flow near a stripe (research/court_study.py).
    float yaw_err = .1f * scale * s.gyro.z;
    float up_err = .2f * view.climb;
    variance = sigma * sigma + yaw_err * yaw_err + up_err * up_err;
    if (warning) variance += .04f; // additional 0.20 m/s standard deviation
    ++accepted;
    return true;
}

bool FlowVelocity::update (const FlowSample& s, float yaw) {
    if (!finite (yaw)) {
        ++rejected;
        gap ();
        return false;
    }
    if (!convert (s)) return false;
    if (yaw > pi || yaw < -pi)
        yaw = wrap (yaw); // bounded retained angle; usual Euler input is already wrapped
    float alpha = config.cut_hz > 0 ? s.dt / (s.dt + 1 / (2 * pi * config.cut_hz)) : 1;
    if (!primed) {
        filtered = raw;
        primed = true;
    } else {
        filtered = to_world (filtered, filt_yaw - yaw);
        filtered = filtered + (raw - filtered) * alpha;
    }
    filt_yaw = yaw;
    return true;
}

bool FlowStream::ingest (const FlowSample& s, const FlowGeometryMean& geom, uint32_t stamp,
                         uint16_t span, bool allow_warning) {
    if (primed && (stamp - last_ms != span || span < 7 || span > 9)) gap ();
    last_ms = stamp;
    float step;
    if (!convert (s, flow_arm (), geom.view, &step, allow_warning)) return false;
    Vec3 world = geom.world (raw);

    // One increment is the difference of two rounded endpoints. Its raw
    // variance is 1/6 count^2. Propagate through the LPF; ignoring negative
    // correlation between adjacent increments gives a conservative bound.
    float noise = step * step / 6;
    if (primed && config.cut_hz > 0) {
        float alpha = s.dt / (s.dt + 1 / (2 * pi * config.cut_hz));
        float keep = 1 - alpha;
        filtered = filtered + (world - filtered) * alpha;
        noise = keep * keep * quant_var + alpha * alpha * noise;
    } else {
        filtered = world;
        primed = true;
    }
    quant_var = noise;
    variance += noise;
    return true;
}
}
