#include "FlowGeometry.hpp"
#include "Flow.hpp"

namespace g9 {
typedef char FlowGeometryLayoutCheck[sizeof (FlowGeometry) == 644 ? 1 : -1];

Vec3 FlowGeometryMean::world (const Vec3& body) const {
    float c = cos_div_h * eff_alt, s = sin_div_h * eff_alt;
    return Vec3 (c * body.x - s * body.y, s * body.x + c * body.y, 0);
}

float FlowGeometryMean::err_sq (float a, float dt) const {
    return a * a * dt * dt * var_ratio / 12;
}

bool FlowGeometry::push (uint32_t time, float height, float yaw, float tilt, uint32_t range_ms,
                         bool seen) {
    unsigned last = head ? head - 1U : Capacity - 1U;
    if (count && int32_t (time - samples[last].time) <= 0) return false;
    uint32_t age = time - range_ms;
    bool good = finite (height) && height >= .08f && height <= 2.5f && finite (yaw) &&
                finite (tilt) && tilt >= FlowTiltMin && tilt <= 1.001f && seen && age <= 100;
    Sample& sample = samples[head];
    sample.time = time;
    sample.valid = good ? 1U : 0U;
    sample.age = uint8_t (age <= 100 ? age : 255U);
    if (good) {
        sin_cos (yaw, sample.y, sample.x);
        sample.x /= height;
        sample.y /= height;
    } else
        sample.x = sample.y = 0;
    if (++head == Capacity) head = 0;
    if (count < Capacity) ++count;
    return good;
}

bool FlowGeometry::mean (uint32_t opt_ms, uint16_t width, uint16_t delay,
                         FlowGeometryMean& out) const {
    if (count < 2 || width < 2 || width > 50 || delay > 200) return false;

    // Ignore samples newer than the optical read, then shift by the image delay.
    unsigned index = head ? head - 1U : Capacity - 1U, avail = count;
    while (avail && int32_t (samples[index].time - opt_ms) > 0) {
        index = index ? index - 1U : Capacity - 1U;
        --avail;
    }
    if (avail < 2) return false;

    uint32_t end = opt_ms - delay;
    const Sample *newer = &samples[index];
    int32_t offset = int32_t (newer->time - end);
    if (offset < -MaximumTailMs) return false;
    float begin = -float (width), covered = 0, ix = 0, iy = 0, energy = 0;
    unsigned age = 0;
    if (offset < 0) {
        if (!newer->valid) return false;
        float span = -fmaxf (begin, float (offset));
        covered = span;
        ix = newer->x * span;
        iy = newer->y * span;
        energy = (newer->x * newer->x + newer->y * newer->y) * span;
        age = newer->age;
    }

    // Clip each linear segment to [-width, 0] and integrate both moments.
    for (unsigned n = 1; n < avail; ++n) {
        index = index ? index - 1U : Capacity - 1U;
        const Sample& older = samples[index];
        int32_t left_ms = int32_t (older.time - end), right_ms = int32_t (newer->time - end);
        float left = fmaxf (begin, float (left_ms)), right = fminf (0, float (right_ms));
        if (right > left) {
            uint32_t span = newer->time - older.time;
            if (span > MaximumGapMs || !older.valid || !newer->valid) return false;
            float u = (left - float (left_ms)) / float (span),
                  v = (right - float (left_ms)) / float (span), length = right - left;
            float x0 = older.x + (newer->x - older.x) * u, y0 = older.y + (newer->y - older.y) * u;
            float x1 = older.x + (newer->x - older.x) * v, y1 = older.y + (newer->y - older.y) * v;
            ix += (x0 + x1) * length * .5f;
            iy += (y0 + y1) * length * .5f;
            energy += (x0 * x0 + x0 * x1 + x1 * x1 + y0 * y0 + y0 * y1 + y1 * y1) * length / 3;
            covered += length;
            if (older.age > age) age = older.age;
            if (newer->age > age) age = newer->age;
        }
        if (float (left_ms) <= begin + .0001f) break;
        newer = &older;
    }

    if (fabsf (covered - float (width)) > .0001f) return false;
    float x = ix / float (width), y = iy / float (width), norm2 = x * x + y * y;
    if (!finite (norm2) || norm2 < .16f * (1 - 1.e-6f)) return false;
    float ratio = fmaxf (energy / float (width) - norm2, 0) / norm2;
    if (!finite (ratio) || ratio > .1f) return false;

    FlowGeometryMean result;
    result.cos_div_h = x;
    result.sin_div_h = y;
    result.eff_alt = 1 / sqrtf (norm2);
    result.var_ratio = ratio;
    result.range_age = float (age) / 1000.0f;
    if (result.eff_alt < .08f * (1 - 1.e-6f) || result.eff_alt > 2.5f * (1 + 1.e-6f)) return false;
    result.eff_alt = clamp (result.eff_alt, .08f, 2.5f);
    out = result;
    return true;
}
}
