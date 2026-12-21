#ifndef G9_MATH_HPP
#define G9_MATH_HPP
#include <math.h>
#include <string.h>
#include <stdint.h>

namespace g9 {
const float pi = 3.14159265358979323846f;
const float gravity = 9.80665f;

typedef char Binary32Check[sizeof (float) == sizeof (uint32_t) ? 1 : -1];

inline bool finite (float x) {
    // The board and host both use IEEE binary32. Inspect the exponent
    // directly, including on AC6 targets with finite-only FP defaults.
    uint32_t bits;
    memcpy (&bits, &x, sizeof (bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

inline float clamp (float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

inline float wrap (float a) {
    if (!finite (a)) return 0.0f;
    a = fmodf (a + pi, 2.0f * pi);
    if (a < 0.0f) a += 2.0f * pi;
    return a - pi;
}

struct Vec3 {
    float x, y, z;

    Vec3 (float a = 0, float b = 0, float c = 0) : x (a), y (b), z (c) {}

    Vec3 operator+ (const Vec3& b) const { return Vec3 (x + b.x, y + b.y, z + b.z); }

    Vec3 operator- (const Vec3& b) const { return Vec3 (x - b.x, y - b.y, z - b.z); }

    Vec3 operator* (float k) const { return Vec3 (x * k, y * k, z * k); }

    float dot (const Vec3& b) const { return x * b.x + y * b.y + z * b.z; }

    Vec3 cross (const Vec3& b) const {
        return Vec3 (y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x);
    }

    float norm () const { return sqrtf (dot (*this)); }

    bool valid () const { return finite (x) && finite (y) && finite (z); }
};

inline Vec3 limit (const Vec3& v, float maximum) {
    float n = v.norm ();
    return n > maximum && n > 0 ? v * (maximum / n) : v;
}

struct Quaternion {
    float w, x, y, z;

    Quaternion () : w (1), x (0), y (0), z (0) {}

    bool normalize ();
    void seed (const Vec3& down, float yaw = 0);
    void integrate (const Vec3& rate, float dt);
    Vec3 rotate (const Vec3& b) const;
    Vec3 down_body () const;
    Vec3 euler () const;
};

void sin_cos (float a, float& s, float& c);

inline Vec3 to_world (const Vec3& b, float yaw) {
    float c, s;
    sin_cos (yaw, s, c);
    return Vec3 (c * b.x - s * b.y, s * b.x + c * b.y, b.z);
}

inline Vec3 to_body (const Vec3& w, float yaw) {
    return to_world (w, -yaw);
}

// FRD, positive climb up. Acceleration input is negative specific force in g.
inline Vec3 navigation_acceleration (const Vec3& world_down) {
    return Vec3 (-gravity * world_down.x, -gravity * world_down.y, gravity * (world_down.z - 1));
}

inline float planar_distance (const Vec3& a, const Vec3& b) {
    float dx = a.x - b.x, dy = a.y - b.y;
    return sqrtf (dx * dx + dy * dy);
}

inline float sensor_height_delta (const Vec3& down, const Vec3& arm) {
    return down.dot (arm) - arm.z;
}

// Motor order FL, FR, RL, RR. Keep signs identical for the board and models.
inline void quad_demands (float t, float r, float p, float y, float u[4]) {
    u[0] = t + r + p + y;
    u[1] = t - r + p - y;
    u[2] = t + r - p - y;
    u[3] = t - r - p + y;
}

template <typename T> inline Vec3 quad_axes (const T u[4]) {
    return Vec3 (float (u[0] - u[1] + u[2] - u[3]), float (u[0] + u[1] - u[2] - u[3]),
                 float (u[0] - u[1] - u[2] + u[3])) * .25f;
}

// Unsigned subtraction is intentional, valid across the uint32 millisecond wrap.
inline bool fresh (uint32_t now, uint32_t sample, uint32_t age) {
    return uint32_t (now - sample) <= age;
}
}
#endif
