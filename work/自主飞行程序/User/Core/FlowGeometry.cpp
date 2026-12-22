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

static int8_t pack (float v) {
    return int8_t (v + (v < 0 ? -.5f : .5f));
}

bool FlowGeometry::push (uint32_t time, float height, float yaw, float tilt, uint32_t range_ms,
                         bool seen, const FlowView& view) {
    unsigned last = head ? head - 1U : Capacity - 1U;
    if (count && int32_t (time - samples[last].time) <= 0) return false;
    uint32_t age = time - range_ms;
    bool good = finite (height) && height >= .08f && height <= 2.5f && finite (yaw) &&
                finite (tilt) && tilt >= FlowTiltMin && tilt <= 1.001f && seen && age <= 100 &&
                view.dx * view.dx + view.dy * view.dy < .42f && fabsf (view.climb) <= 1.98f;
    Sample& sample = samples[head];
    sample.time = time;
    sample.age = uint8_t (good ? age : 255U);
    if (good) {
        sample.dx = pack (view.dx * 192);
        sample.dy = pack (view.dy * 192);
        sample.climb = pack (view.climb * 64);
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
    const int32_t begin = -int32_t (width);
    unsigned covered = 0;
    float ix = 0, iy = 0, energy = 0;
    unsigned age = 0;
    // Interpolate tilt and climb at the exposure midpoint, including a held tail.
    const Sample *a = newer, *b = newer;
    float mix = 0;
    if (offset < 0) {
        if (newer->age == 255) return false;
        covered = unsigned (-(offset > begin ? offset : begin));
        float span = float (covered);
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
        if (left_ms >= 0) {
            newer = &older;
            continue;
        }
        // Regular 125 Hz bursts cover exactly one segment. No clipping
        // or interpolation of its two endpoints is needed on this path.
        if (right_ms == 0 && left_ms == begin) {
            if (width > MaximumGapMs || older.age == 255 || newer->age == 255) return false;
            a = &older;
            b = newer;
            mix = .5f;
            age = older.age > newer->age ? older.age : newer->age;
            float x0 = older.x, x1 = newer->x, y0 = older.y, y1 = newer->y;
            covered = width;
            ix = (x0 + x1) * float (width) * .5f;
            iy = (y0 + y1) * float (width) * .5f;
            energy = (x0*x0 + x0*x1 + x1*x1 + y0*y0 + y0*y1 + y1*y1) * float (width) / 3;
            break;
        }
        int32_t left = left_ms > begin ? left_ms : begin;
        int32_t right = right_ms < 0 ? right_ms : 0;
        if (right > left) {
            uint32_t span = newer->time - older.time;
            if (span > MaximumGapMs || older.age == 255 || newer->age == 255) return false;
            if (2 * left <= begin && 2 * right >= begin) {
                a = &older;
                b = newer;
                mix = (float (begin) * .5f - float (left_ms)) / float (span);
            }
            float u = float (left - left_ms) / float (span);
            float v = float (right - left_ms) / float (span);
            float length = float (right - left);
            float x0 = older.x + (newer->x - older.x) * u, y0 = older.y + (newer->y - older.y) * u;
            float x1 = older.x + (newer->x - older.x) * v, y1 = older.y + (newer->y - older.y) * v;
            ix += (x0 + x1) * length * .5f;
            iy += (y0 + y1) * length * .5f;
            energy += (x0 * x0 + x0 * x1 + x1 * x1 + y0 * y0 + y0 * y1 + y1 * y1) * length / 3;
            covered += unsigned (right - left);
            if (older.age > age) age = older.age;
            if (newer->age > age) age = newer->age;
        }
        if (left_ms <= begin) break;
        newer = &older;
    }

    if (covered != width) return false;
    float x = ix / float (width), y = iy / float (width), norm2 = x * x + y * y;
    if (!finite (norm2) || norm2 < .16f * (1 - 1.e-6f)) return false;
    float ratio = fmaxf (energy / float (width) - norm2, 0) / norm2;
    if (!finite (ratio) || ratio > .1f) return false;

    FlowGeometryMean result;
    result.view = FlowView ((a->dx + mix * (b->dx - a->dx)) / 192,
                            (a->dy + mix * (b->dy - a->dy)) / 192,
                            (a->climb + mix * (b->climb - a->climb)) / 64);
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
