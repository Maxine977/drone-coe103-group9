#include "Math.hpp"

namespace g9 {
// Reduce both functions together. Flight angles are already in [-pi, pi].
// On [0, pi/4] the first omitted terms are below 3e-9 and 3e-8.
void sin_cos (float a, float& s, float& c) {
    if (fabsf (a) > pi) a = fmodf (a, 2 * pi);
    if (a > pi) a -= 2 * pi;
    if (a < -pi) a += 2 * pi;
    float x = fabsf (a);
    bool neg = x > pi / 2;
    if (neg) x = pi - x;
    bool swap = x > pi / 4;
    if (swap) x = pi / 2 - x;
    float z = x * x;
    float sn = x * (1 + z * (-1.f/6 + z * (1.f/120 + z * (-1.f/5040 + z * (1.f/362880)))));
    float cs = 1 + z * (-.5f + z * (1.f/24 + z * (-1.f/720 + z * (1.f/40320))));
    s = swap ? cs : sn;
    c = swap ? sn : cs;
    if (a < 0) s = -s;
    if (neg) c = -c;
}

bool Quaternion::normalize () {
    float n = sqrtf (w * w + x * x + y * y + z * z);
    if (!finite (n) || n < 1.0e-6f) {
        *this = Quaternion ();
        return false;
    }
    float r = 1.0f / n;
    w *= r;
    x *= r;
    y *= r;
    z *= r;
    return true;
}

void Quaternion::seed (const Vec3& down, float yaw) {
    if (!down.valid () || down.norm () < 1.0e-6f || !finite (yaw)) {
        *this = Quaternion ();
        return;
    }
    float roll = atan2f (down.y, down.z);
    float pitch = atan2f (-down.x, sqrtf (down.y * down.y + down.z * down.z));
    float cr, sr, cp, sp, cy, sy;
    sin_cos (roll / 2, sr, cr);
    sin_cos (pitch / 2, sp, cp);
    sin_cos (yaw / 2, sy, cy);
    w = cy * cp * cr + sy * sp * sr;
    x = cy * cp * sr - sy * sp * cr;
    y = cy * sp * cr + sy * cp * sr;
    z = sy * cp * cr - cy * sp * sr;
    normalize ();
}

void Quaternion::integrate (const Vec3& r, float dt) {
    // All four derivatives use the same previous state (unlike the factory code).
    Quaternion old = *this;
    float h = 0.5f * dt;
    w += h * (-old.x * r.x - old.y * r.y - old.z * r.z);
    x += h * (old.w * r.x + old.y * r.z - old.z * r.y);
    y += h * (old.w * r.y - old.x * r.z + old.z * r.x);
    z += h * (old.w * r.z + old.x * r.y - old.y * r.x);
    normalize ();
}

Vec3 Quaternion::rotate (const Vec3& b) const {
    Vec3 q (x, y, z), t = q.cross (b) * 2.0f;
    return b + t * w + q.cross (t);
}

Vec3 Quaternion::down_body () const {
    return Vec3 (2 * (x * z - w * y), 2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
}

Vec3 Quaternion::euler () const {
    return Vec3 (atan2f (2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                 asinf (clamp (2 * (w * y - x * z), -1, 1)),
                 atan2f (2 * (w * z + x * y), 1 - 2 * (y * y + z * z)));
}
}
