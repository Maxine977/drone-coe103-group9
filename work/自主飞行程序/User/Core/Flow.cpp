#include "Flow.hpp"

namespace g9 {
bool GyroWindow::push (uint32_t time, float gx, float gy) {
    if (!finite (gx) || !finite (gy) || fabsf (gx) > 40 || fabsf (gy) > 40) {
        reset ();
        return false;
    }
    unsigned last = head ? head - 1U : Capacity - 1U;
    if (count && int32_t (time - samples[last].time) <= 0) return false;
    samples[head].time = time;
    samples[head].x = gx;
    samples[head].y = gy;
    if (++head == Capacity) head = 0;
    if (count < Capacity) ++count;
    return true;
}

bool GyroWindow::mean (uint32_t opt_ms, float win_ms, uint16_t lag_ms, float& gx, float& gy) const {
    const float epsilon = .0001f;
    if (count < 2 || !finite (win_ms) || win_ms < 2 - epsilon || win_ms > 50 + epsilon ||
        lag_ms > 80)
        return false;
    win_ms = clamp (win_ms, 2, 50);
    uint32_t end = opt_ms - lag_ms;
    unsigned index = head ? head - 1U : Capacity - 1U;
    const Sample *newer = &samples[index];
    int32_t last_off = int32_t (newer->time - end);
    if (last_off < -MaximumTailMs) return false;
    float begin = -win_ms, covered = 0, ix = 0, iy = 0;
    if (last_off < 0) {
        float width = -fmaxf (begin, float (last_off));
        ix = newer->x * width;
        iy = newer->y * width;
        covered = width;
    }
    for (unsigned n = 1; n < count; ++n) {
        index = index ? index - 1U : Capacity - 1U;
        const Sample& older = samples[index];
        int32_t old_off = int32_t (older.time - end), new_off = int32_t (newer->time - end);
        float left = fmaxf (begin, float (old_off)), right = fminf (0, float (new_off));
        if (right > left) {
            uint32_t span = newer->time - older.time;
            if (span > MaximumGapMs) return false;
            // Integral of the linear segment, evaluated only in the overlap.
            float width = right - left;
            float frac = (left + right - 2 * float (old_off)) / (2 * float (span));
            ix += (older.x + (newer->x - older.x) * frac) * width;
            iy += (older.y + (newer->y - older.y) * frac) * width;
            covered += width;
        }
        if (float (old_off) <= begin + epsilon) break;
        newer = &older;
    }
    if (fabsf (covered - win_ms) > epsilon) return false;
    gx = ix / win_ms;
    gy = iy / win_ms;
    return true;
}

bool FlowVelocity::convert (const FlowSample& s) {
    unsigned mode = s.observation >> 6;
    const uint8_t min_qual[3] = {0x19, 0x46, 0x55};
    const uint32_t max_shut[3] = {0xff80, 0xff80, 0x025998};
    bool bad = mode >= 3 || (s.observation & 0x3f) != 0x3f || (s.motion & 1) != 0;
    if (mode < 3 && s.quality < min_qual[mode] && s.shutter >= max_shut[mode]) bad = true;
    if (bad || s.quality < config.min_qual || s.dx == 32767 || s.dx == -32768 || s.dy == 32767 ||
        s.dy == -32768 || !finite (s.dt) || s.dt < .002f || s.dt > .05f || !finite (s.height) ||
        s.height < config.min_alt || s.height > config.max_alt || !finite (s.tilt_cos) ||
        s.tilt_cos < .85f || s.tilt_cos > 1.001f || !finite (s.range_age) || s.range_age < 0 ||
        s.range_age > .1f || !s.gyro.valid () || s.gyro.norm () > 4 || !finite (config.rad_count) ||
        config.rad_count <= 0 || config.rad_count > .01f || !finite (config.rot_gain) ||
        fabsf (config.rot_gain) > 3 || !finite (config.cut_hz) || config.cut_hz < 0) {
        ++rejected;
        primed = false;
        return false;
    }
    // The factory's sensor axes and empirical rotation scale are preserved as defaults.
    // No-motion with healthy texture is a valid zero increment; it is not data loss.
    float dx = (s.motion & 0x80) ? float (s.dx) : 0, dy = (s.motion & 0x80) ? float (s.dy) : 0;
    raw = Vec3 ((-dx * config.rad_count / s.dt - s.gyro.y * config.rot_gain) * s.height,
                (-dy * config.rad_count / s.dt + s.gyro.x * config.rot_gain) * s.height, 0);
    if (raw.norm () > 3) {
        ++rejected;
        primed = false;
        return false;
    }
    float sigma = .02f + .1f * s.height / (float (s.quality) * .04f + 1);
    variance = sigma * sigma;
    ++accepted;
    return true;
}

bool FlowVelocity::update (const FlowSample& s, float yaw) {
    if (!finite (yaw)) {
        ++rejected;
        primed = false;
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
}
