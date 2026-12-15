#include "Math.hpp"

namespace g9 {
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
    float cr = cosf (roll / 2), sr = sinf (roll / 2), cp = cosf (pitch / 2), sp = sinf (pitch / 2);
    float cy = cosf (yaw / 2), sy = sinf (yaw / 2);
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
