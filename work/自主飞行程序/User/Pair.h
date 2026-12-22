#ifndef G9_PAIR_H
#define G9_PAIR_H

/* Random per team, fixed across reboots. Byte order is SPI write order. */
#define G9_RC_ADDR {0x7a, 0xd6, 0x7a, 0x7e, 0x0f}
#define G9_PC_ADDR {0xd6, 0x73, 0x82, 0x73, 0xd6}
#define G9_RF_CH 49
#define G9_RF_CFG 0x0c  /* CRC16, powered down */
#define G9_RF_RATE 0x0f /* 2 Mbps, 0 dBm, high LNA gain on nRF24L01 */
enum { G9_RC_PERIOD_MS = 50 };
#define G9_RC_ZERO 10
#define G9_RC_LASER 11
#define G9_RC_BARO 12

/* Stable wire values. Append only. RC reply bytes 28..31 and group 60. */
enum FlightPhase {
    PhaseStopped,
    PhaseReady,
    PhaseTakeoff,
    PhaseInertial,
    PhaseFlight,
    PhaseDescent,
    PhaseSafeLand,
    PhaseLimited
};

enum FlightCause {
    CauseNone,
    CausePressure,
    CauseHorizontal,
    CauseRadio,
    CauseBattery,
    CauseVertical,
    CauseMission,
    CauseProfile
};

enum { G9_FLIGHT_SCHEMA = 1, G9_RC_PHASE_TAG = 0xa1 };

enum ZeroState {
    ZeroIdle,
    ZeroSample,
    ZeroWrite,
    ZeroSaved,
    ZeroMotion,
    ZeroDenied,
    ZeroIO,
    ZeroCancel
};

#endif
