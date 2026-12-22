#ifndef G9_FLIGHT_LINK_H
#define G9_FLIGHT_LINK_H
#include <stdint.h>

/* Shared command IDs for the board C dispatcher and the C++ wire service. */
enum FL_Command {
    FL_Stop,
    FL_Arm,
    FL_StartMission,
    FL_CancelMission,
    FL_Land,
    FL_SaveParameters,
    FL_ApplyParameters,
    FL_DiscardParameters,
    FL_ZeroImu,
    FL_LaserPrimary,
    FL_BaroPrimary
};

#ifdef __cplusplus
extern "C" {
#endif
/* Bind before enabling TIM1. FL_Init resets the session and keeps the binding. */
typedef uint8_t (*FL_CmdFn) (uint8_t cmd, uint16_t seq);
typedef uint8_t (*FL_DataFn) (uint8_t group, uint8_t payload[18], uint8_t *len, uint32_t *stamp);
void FL_Bind (FL_CmdFn cmd, FL_DataFn data);
void FL_Init (void);
void FL_FlightChanged (void);
/* ISR-owned service. Foreground delivers whole frames through a bounded mailbox. */
uint8_t FL_Process (const uint8_t request[32], uint8_t response[32], uint32_t now, uint8_t stopped);
uint8_t FL_ProcessOn (const uint8_t request[32], uint8_t response[32], uint32_t now,
                      uint8_t stopped, uint8_t source);
/* TIM1 owns subscription and samples. Foreground claims one snapshot under
 * its IRQ guard and computes CRC after leaving the guard. */
uint8_t FL_ScopeGroup (void);
uint8_t FL_CarryActive (void);
void FL_ScopeSample (uint32_t now, const float values[3]);
uint8_t FL_StreamTick (uint32_t now);
uint8_t FL_StreamTake (uint8_t radio_busy);
void FL_StreamEncode (uint8_t packet[32]);
void FL_Complete (uint16_t sequence, uint8_t result, uint32_t now);
uint16_t FL_Session (void);

typedef struct {
    float x, y, height, variance, yaw;
    uint32_t sample_ms, received_ms, token;
    uint8_t heading;
} FL_ExternalJob_t;

enum {
    FL_EXTERNAL_IGNORED = 0,
    FL_EXTERNAL_REPLY = 1,
    FL_EXTERNAL_EXECUTE = 2,
    FL_EXTERNAL_WAITING = 3
};

/* ISR/service-owner only. EXECUTE returns a reserved job, NOT a success reply.
 * Only REPLY writes response. WAITING is an identical outstanding request.
 * Completion must follow estimator publication, with accepted=0 on cancellation.
 * These entry points do not run navigation or change attitude themselves. */
uint8_t FL_BeginExternal (const uint8_t request[32], uint8_t response[32], FL_ExternalJob_t *job,
                          uint32_t now);
uint8_t FL_CompleteExternal (uint32_t token, uint8_t accepted, uint8_t response[32], uint32_t now);
uint8_t FL_ExternalBusy (void);
/* Foreground-only stream parser, bounded to one 32-byte candidate. */
uint8_t FL_ReceiveByte (uint8_t byte, uint8_t packet[32]);
#ifdef __cplusplus
}
#endif
#endif
