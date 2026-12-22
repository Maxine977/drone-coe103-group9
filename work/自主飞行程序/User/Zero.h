#ifndef G9_ZERO_H
#define G9_ZERO_H

#include "Pair.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { ZeroCount = 1024 };
/* Diagnostic codes on telemetry group 59. Axis order is AX, AY, AZ, GX, GY, GZ. */
enum { ZeroRange = 1, ZeroSpread = 7, ZeroGap = 13, ZeroMissing, ZeroRunning,
       ZeroStick, ZeroNotReady, ZeroBattery, ZeroMatrix };
typedef struct {
    int32_t sum[6];
    int16_t lo[6], hi[6];
    uint16_t count;
    uint32_t last;
    uint8_t reason;
    int16_t detail;
} ZeroWindow;

static uint8_t zero_reject (ZeroWindow *w, uint8_t reason, int16_t detail) {
    w->reason = reason;
    w->detail = detail;
    return ZeroMotion;
}

/* Gyro rest is relative to the saved chip-axis zero. Keep raw sums so
 * repeating calibration replaces the previous offsets exactly once. */
static uint8_t zero_push (ZeroWindow *w, const int16_t raw[6], uint32_t now, int16_t prior_z,
                          const uint16_t *gyro_zero) {
    if (w->count && now - w->last != 2) return zero_reject(w, ZeroGap, 0);
    w->last = now;

    for (unsigned i = 0; i < 6; ++i) {
        int v = raw[i] - (i == 2 ? 2048 : 0);
        /* Some boards already have a factory Z offset near -190. Only extend
         * the Z check when the stored correction independently agrees.
         * Keep sums in raw coordinates so a second calibration is idempotent. */
        int reference = i >= 3 && gyro_zero ? (int16_t)gyro_zero[i - 3] : 0;
        if (abs(v - reference) > (i < 3 ? 160 : 80) &&
            !(i == 2 && abs(v) <= 256 && abs((int)prior_z) <= 256 && abs(v - prior_z) <= 48))
            return zero_reject(w, (uint8_t)(ZeroRange + i), raw[i]);
        if (!w->count || v < w->lo[i]) w->lo[i] = (int16_t)v;
        if (!w->count || v > w->hi[i]) w->hi[i] = (int16_t)v;
        int span = w->hi[i] - w->lo[i];
        if (span > (i < 3 ? 96 : 32))
            return zero_reject(w, (uint8_t)(ZeroSpread + i), (int16_t)span);
        w->sum[i] += v;
    }
    return ++w->count == ZeroCount ? ZeroWrite : ZeroSample;
}

static void zero_store (const ZeroWindow *w, uint16_t *words) {
    for (unsigned i = 0; i < 6; ++i) {
        int32_t s = w->sum[i];
        words[i + 1] = (uint16_t)((s + (s < 0 ? -512 : 512)) / ZeroCount);
    }
    memset(words + 7, 0, 8); /* roll and pitch trim */
}
#endif
