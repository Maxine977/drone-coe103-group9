#include "Config.hpp"
#include "Protocol.hpp"
#include <string.h>

namespace g9 {
int Configuration::index (uint16_t p) {
    if (p >= 1 && p <= 20) return p - 1;
    if (p >= 32 && p <= 43) return p - 32 + 20;
    if (p >= 48 && p <= 59) return p - 48 + 32;
    if (p >= 64 && p <= 75) return p - 64 + 44;
    if (p >= 96 && p <= 122) return p - 96 + 56;
    if (p >= 21 && p <= 24) return p - 21 + LegacyCount;
    return -1;
}

uint16_t Configuration::id (unsigned i) {
    if (i < 20) return uint16_t (i + 1);
    if (i < 32) return uint16_t (i - 20 + 32);
    if (i < 44) return uint16_t (i - 32 + 48);
    if (i < 56) return uint16_t (i - 44 + 64);
    if (i < 83) return uint16_t (i - 56 + 96);
    if (i < Count) return uint16_t (i - 83 + 21);
    return 0;
}

bool Configuration::describe (uint16_t p, ParameterInfo& d) {
    if (index (p) < 0) return false;
    d.id = p;
    d.is_int = false;
    if (p <= 20) {
        static const float low[20] = {.05f, .02f, .05f, .05f, .05f, .1f, .0001f, -3, 0, 0,
                                      0,    5,    -pi,  3,    2.6f, 200, -.1f,   0,  0, 0};
        static const float high[20] = {3, MissionMaxSpeed, 1, MissionMaxSpeed, MissionMaxSpeed,
                                       3, .01f, 3, 30, 255,
                                       1, 20000, pi, 3.8f, 3.5f, 1000, .1f,  80, 1,  1};
        static const float initial[20] = {.8f, MissionMaxSpeed, .3f, MissionMaxSpeed, .2f, .8f, .002131944f,
                                          1.526887f, 8,   25,  0,    50,  0,   3.25f,
                                          2.8f,      500, 0,   48,   0,   0};
        unsigned n = p - 1U;
        d.min_val = low[n];
        d.max_val = high[n];
        d.initial = initial[n];
        d.is_int = p == 10 || p == 11 || p == 16 || p == 18 || p == 19 || p == 20;
    } else if (p <= 24) {
        static const float high[4] = {1, 200, 100, 100}, initial[4] = {0, 0, 100, 40};
        d.min_val = 0;
        d.max_val = high[p - 21U];
        d.initial = initial[p - 21U];
        d.is_int = p != 24;
    } else if (p < 96) {
        unsigned offset = (p >= 64 ? p - 64U : (p >= 48 ? p - 48U : p - 32U));
        d.min_val = offset < 3 ? (p >= 64 ? -32768.0f : -.5f) : -100.0f;
        d.max_val = offset < 3 ? (p >= 64 ? 32768.0f : .5f) : 100.0f;
        d.initial = (offset == 3 || offset == 7 || offset == 11) ? 1.0f : 0.0f;
    } else {
        static const float initial[27] = {.065f, .08f, .0006f, .055f, .04f, .0012f, .3f,  0, 0,
                                          3,    0,    0, 3,    0,    0, 6,    0, 0,
                                          .015f, .001f, 0, .015f, .001f, 0, 1.5f, 2, .1f};
        d.min_val = 0;
        d.max_val = ((p - 96U) % 3U == 2U) ? 5.0f : 20.0f;
        d.initial = initial[p - 96U];
        if (p >= 114 && p <= 119) {
            static const float horizontal_max[6] = {.02f, .003f, .001f, .02f, .003f, .001f};
            d.max_val = horizontal_max[p - 114U];
        }
    }
    return true;
}

Configuration::Configuration () {
    for (unsigned i = 0; i < Count; ++i) {
        ParameterInfo d;
        describe (id (i), d);
        value[i] = d.initial;
    }
}

bool Configuration::get (uint16_t p, float& v) const {
    int i = index (p);
    if (i < 0) return false;
    v = value[i];
    return true;
}

bool Configuration::set (uint16_t p, float v) {
    ParameterInfo d;
    if (!describe (p, d) || !finite (v) || v < d.min_val || v > d.max_val ||
        (d.is_int && floorf (v) != v))
        return false;
    if (p == 18 && fmodf (v, 8) != 0) return false;
    value[index (p)] = v;
    return true;
}

Calibration3 Configuration::calibration (uint16_t first) const {
    Calibration3 c;
    int i = index (first);
    c.bias = Vec3 (value[i], value[i + 1], value[i + 2]);
    for (unsigned r = 0; r < 3; ++r)
        for (unsigned col = 0; col < 3; ++col) c.matrix[r][col] = value[i + 3 + int (r * 3 + col)];
    return c;
}

bool Configuration::valid () const {
    for (unsigned i = 0; i < Count; ++i) {
        ParameterInfo d;
        describe (id (i), d);
        if (!finite (value[i]) || value[i] < d.min_val || value[i] > d.max_val ||
            (d.is_int && floorf (value[i]) != value[i]))
            return false;
    }
    if (value[13] < value[14] + .1f || fmodf (value[17], 8) != 0) return false;
    const uint16_t first[3] = {32, 48, 64};
    for (unsigned n = 0; n < 3; ++n) {
        Calibration3 c = calibration (first[n]);
        if (!c.valid ()) return false;
        for (unsigned r = 0; r < 3; ++r) {
            float norm = Vec3 (c.matrix[r][0], c.matrix[r][1], c.matrix[r][2]).norm ();
            if (n < 2 && (norm < .5f || norm > 2)) return false;
            if (n == 2 && (norm < .00001f || norm > 20)) return false;
        }
    }
    return position ().valid ();
}

PositionConfig Configuration::position () const {
    PositionConfig p;
    p.kp = value[0];
    p.speed = value[1];
    p.acc = value[2];
    p.climb = value[3];
    p.descent = value[4];
    p.alt_kp = value[5];
    return p;
}

FlowConfig Configuration::flow () const {
    FlowConfig f;
    f.rad_count = value[6];
    f.rot_gain = value[7];
    f.cut_hz = value[8];
    f.min_qual = uint8_t (value[9]);
    return f;
}

void Configuration::encode (uint8_t b[EncodedSize]) const {
    for (unsigned i = 0; i < Count; ++i) {
        uint32_t bits;
        memcpy (&bits, value + i, 4);
        wire::put32 (b + i * 4, bits);
    }
}

bool Configuration::decode (const uint8_t b[EncodedSize]) {
    return read_ver (b, Schema);
}

bool Configuration::read_ver (const uint8_t *b, uint16_t schema) {
    if (schema != 1 && schema != Schema) return false;
    Configuration cand;
    unsigned count = schema == 1 ? LegacyCount : Count;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t bits = wire::get32 (b + i * 4);
        memcpy (cand.value + i, &bits, 4);
    }
    // Upgrade the original pair together. Preserve slower custom profiles
    // and prevent a formerly valid speed from discarding calibration.
    if (cand.value[1] == .2f && cand.value[3] == .15f)
        cand.value[1] = cand.value[3] = MissionMaxSpeed;
    for (unsigned i = 1; i <= 4; ++i)
        if (i != 2 && cand.value[i] > MissionMaxSpeed && cand.value[i] <= .5f)
            cand.value[i] = MissionMaxSpeed;
    // Old shipped rate profiles persist across a flash. Migrate only the
    // original roll/pitch defaults, retaining explicit custom tuning.
    for (uint16_t p = 96; p <= 99; p += 3) {
        float *axis = cand.value + index (p);
        if ((p == 96 && axis[0] == .055f && axis[1] == .04f && axis[2] == .0012f) ||
            (axis[0] == .15f && axis[1] == .1f && axis[2] == 0) ||
            (axis[0] == .04f && (axis[1] == .6f || axis[1] == .08f) && axis[2] == .0016f)) {
            for (unsigned j = 0; j < 3; ++j) {
                ParameterInfo d;
                describe (uint16_t (p + j), d);
                axis[j] = d.initial;
            }
        }
    }
    // Cap legacy horizontal gains on load so saved profiles retain safe limits.
    for (uint16_t p = 114; p <= 119; ++p) {
        ParameterInfo d;
        describe (p, d);
        float& v = cand.value[index (p)];
        if (v > d.max_val) v = d.max_val;
    }
    if (!cand.valid ()) return false;
    *this = cand;
    return true;
}
}
