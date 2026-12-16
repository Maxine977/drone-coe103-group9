#ifndef G9_BRIDGE_H
#define G9_BRIDGE_H

#include <stdint.h>

/* The USB V2 module reserves byte 0 for length. Omit the constant
 * version and keep both CRC bytes. The link core checks CRC after unpack. */
static inline void bridge_mask(uint8_t *p) {
    p[30] ^= 0x3a;
    p[31] ^= 0x11;
}

static inline void bridge_pack(uint8_t *p) {
    p[1] = p[0];
    p[0] = 31;
    bridge_mask(p);
}

static inline int bridge_unpack(uint8_t *p) {
    if (p[0] != 31 || p[1] != 0x90) return 0;
    p[0] = p[1];
    p[1] = 1;
    bridge_mask(p);
    return 1;
}

#endif
