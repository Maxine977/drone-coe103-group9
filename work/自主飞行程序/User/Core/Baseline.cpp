#include "Baseline.hpp"

namespace g9 {
void BaselinePid::reset () {
    target = actual = out = error0 = error1 = integral = 0;
}

float BaselinePid::update (float dt) {
    error1 = error0;
    error0 = target - actual;
    if (ki != 0)
        integral += error0 * dt;
    else
        integral = 0;
    out = kp * error0 + ki * integral + kd * (error0 - error1) / dt;
    if (out > maximum) out = maximum;
    if (out < minimum) out = minimum;
    return out;
}

void BaselineAttitude::seed (const Vec3& a) {
    // The factory uses double atan2/sqrt in initialization. Preserve for comparison.
    float theta = (float)atan2 (a.y, a.z), phi = (float)atan2 (-a.x, sqrt (a.z * a.z + a.y * a.y));
    float ca = cosf (0), sa = sinf (0), cb = cosf (phi * .5f), sb = sinf (phi * .5f),
          cg = cosf (theta * .5f), sg = sinf (theta * .5f);
    q.w = ca * cb * cg + sa * sb * sg;
    q.x = ca * cb * sg - sa * sb * cg;
    q.y = ca * sb * cg + sa * cb * sg;
    q.z = sa * cb * cg - ca * sb * sg;
    float n = sqrtf (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n;
    q.x /= n;
    q.y /= n;
    q.z /= n;
    integral = Vec3 ();
}

Vec3 BaselineAttitude::update (Vec3 a, Vec3 gyro, float dt) {
    gyro = gyro * (pi / 180.0f);
    if (a.x == 0 && a.y == 0 && a.z == 0) return q.euler () * (180.0f / pi);
    float n = a.norm ();
    a.x /= n;
    a.y /= n;
    a.z /= n;
    Vec3 e = a.cross (q.down_body ());
    integral = integral + e * dt;
    gyro = gyro + e * .2f + integral * .1f;
    float gx = gyro.x, gy = gyro.y, gz = gyro.z;
    q.w += .5f * (-q.x * gx - q.y * gy - q.z * gz) * dt;
    q.x += .5f * (q.w * gx - q.z * gy + q.y * gz) * dt;
    q.y += .5f * (q.z * gx + q.w * gy - q.x * gz) * dt;
    q.z += .5f * (-q.y * gx + q.x * gy + q.w * gz) * dt;
    n = sqrtf (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n;
    q.x /= n;
    q.y /= n;
    q.z /= n;
    return Vec3 (atan2f (2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)),
                 asinf (2 * (q.w * q.y - q.x * q.z)),
                 atan2f (2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z))) *
           (180.0f / pi);
}

void base_mix (float t, float r, float p, float y, int16_t pwm[4]) {
    // Factory casts to int16_t before clipping.
    pwm[0] = (int16_t)(t + r + p + y);
    pwm[1] = (int16_t)(t - r + p - y);
    pwm[2] = (int16_t)(t + r - p - y);
    pwm[3] = (int16_t)(t - r - p + y);
    for (unsigned i = 0; i < 4; ++i) {
        if (pwm[i] < 0)
            pwm[i] = 0;
        else if (pwm[i] > 100)
            pwm[i] = 100;
    }
}
}
