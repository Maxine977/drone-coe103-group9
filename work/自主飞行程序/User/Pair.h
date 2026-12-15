#ifndef G9_PAIR_H
#define G9_PAIR_H

/* Random per team, fixed across reboots. Byte order is SPI write order. */
#define G9_RC_ADDR {0xa6, 0x4f, 0x42, 0x91, 0x56}
#define G9_RC_ZERO 10

enum ZeroState {
    ZeroIdle, ZeroSample, ZeroWrite, ZeroSaved, ZeroMotion, ZeroDenied, ZeroIO, ZeroCancel
};

#endif
