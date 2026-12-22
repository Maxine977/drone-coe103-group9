#ifndef G9_ESTIMATION_HPP
#define G9_ESTIMATION_HPP
#include "Math.hpp"

namespace g9 {
struct Calibration3 {
    Vec3 bias;
    float matrix[3][3]; // full scale/cross-axis correction, applied AFTER bias
    Calibration3 ();
    Vec3 apply (const Vec3& raw) const;
    bool valid () const;
};

class Attitude {
public:
    Quaternion q;
    Vec3 corr;
    float acc_wgt;
    uint32_t rej_acc, rej_mag, rej_gyro;

    Attitude () { reset (Vec3 (0, 0, 1)); }

    void reset (const Vec3& down, float yaw = 0);
    // down is -specific force / g, gyro in body rad/s. Invalid accel still permits gyro propagation.
    bool update (const Vec3& down, const Vec3& gyro, float dt);
    // Calibrated body magnetic field; declination sets world north relative to field.
    bool magnetic (const Vec3& body_mag, float ref_norm, float decl, float dt);
    bool heading (float obs_yaw, float variance, float dt);
};

class AxisFilter {
public:
    float position, velocity, bias, P[3][3];
    uint32_t rejected;

    AxisFilter () { reset (); }

    void reset (float p = 0, float v = 0);
    void hold (float dt);
    bool predict (float acc, float dt);
    bool observe (float value, float variance, unsigned comp, float gate = 5);
};

// Vertical observation variances (m^2), shared by both prediction paths.
const float RangeVar = .03f * .03f;
const float BaroVar = .60f * .60f;

struct Navigation {
    AxisFilter x, y, height;
    uint32_t flow_ms, tof_ms, baro_ms, ext_ms;
    bool has_flow, hasTof, has_baro, has_ext;
    float baro_bias;
    bool baro_adj, lifted, pressure_first;
    float clearance, floor_offset;
    void pressure_mode (bool enabled, float reference);
    void start_on_pad (float reference);
    uint32_t rej_flow, rej_range, rej_ext;

    Navigation () { reset (); }

    void reset ();
    bool predict (const Quaternion& attitude, const Vec3& down, float dt);
    bool flow_world (const Vec3& w, float variance, uint32_t now, bool qualified = true);
    bool flow (const Vec3& body_vel, float yaw, float variance, uint32_t now);
    bool range (float slant, float tilt_cos, uint32_t now, float variance = RangeVar,
                bool reacquire = false, float height_delta = 0);
    bool barometer (float rel_alt, uint32_t now, float variance = BaroVar);
    bool external (const Vec3& position, float variance, uint32_t sample, uint32_t now);
    // A disarmed board has no useful inertial track once both aids expire.
    bool unaided (uint32_t now) const {
        return !(has_flow && fresh (now, flow_ms, 200)) && !(has_ext && fresh (now, ext_ms, 200));
    }
    // A barometric transient cannot establish clearance over the floor.
    float flow_alt (float h) const {
        if (pressure_first) return clearance;
        return !lifted && h >= .15f ? 0 : h;
    }
    bool valid_xy (uint32_t now) const;
    bool valid_z (uint32_t now) const;

    Vec3 position () const { return Vec3 (x.position, y.position, height.position); }

    Vec3 velocity () const { return Vec3 (x.velocity, y.velocity, height.velocity); }
};
}
#endif
