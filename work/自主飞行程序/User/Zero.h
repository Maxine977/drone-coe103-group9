#ifndef G9_ZERO_H
#define G9_ZERO_H

#include "Pair.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { ZeroCount = 1024 };
typedef struct {
    int32_t sum[6];
    int16_t lo[6], hi[6];
    uint16_t count;
    uint32_t last;
} ZeroWindow;

/* Chip axes before any stored correction. Check the entire window, not
 * just the mean, so opposite movements cannot cancel one another. */
static uint8_t zero_push (ZeroWindow *w, const int16_t raw[6], uint32_t now) {
    if (w->count && now - w->last != 2) return ZeroMotion;
    w->last = now;

    for (unsigned i = 0; i < 6; ++i) {
        int v = raw[i] - (i == 2 ? 2048 : 0);
        if (abs(v) > (i < 3 ? 160 : 80)) return ZeroMotion;
        if (!w->count || v < w->lo[i]) w->lo[i] = (int16_t)v;
        if (!w->count || v > w->hi[i]) w->hi[i] = (int16_t)v;
        if (w->hi[i] - w->lo[i] > (i < 3 ? 96 : 32)) return ZeroMotion;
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
