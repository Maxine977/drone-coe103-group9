#ifndef G9_PROTOCOL_HPP
#define G9_PROTOCOL_HPP
#include <stdint.h>
#include <stddef.h>
#include "../FlightLink.h"

namespace g9 {
namespace wire {
enum { FrameSize = 32, PayloadSize = 18, Version = 1 };

// Upper half of the original Hello capability word, distinct from wire version.
enum { FirmwareVersion = (1 << 12) | (0 << 8) | 44 };

enum Kind { Request = 0x90, Result = 0x91, Telemetry = 0x92, Stream = 0x93 };

enum Type {
    Hello = 1,
    Poll = 2,
    Command = 3,
    ReadParameter = 4,
    WriteParameter = 5,
    PlanBegin = 6,
    PlanPoint = 7,
    PlanCommit = 8,
    ExternalPosition = 9,
    TimeSync = 10,
    ReadPlan = 11,
    OperationStatus = 12,
    Subscribe = 13,
    StatusGroup = 32,
    AttitudeGroup = 33,
    ImuGroup = 34,
    NavigationGroup = 35,
    TargetGroup = 36,
    MotorGroup = 37,
    SensorGroup = 38,
    TimingGroup = 39,
    RateGroup = 40,
    VelocityGroup = 41,
    MagneticGroup = 42,
    BarometerGroup = 43,
    AttitudeControlGroup = 44,
    LinkGroup = 45,
    OriginGroup = 46,
    CalibratedImuGroup = 47,
    ResourcesGroup = 48,
    PhasesGroup = 49,
    SensorHealthGroup = 50,
    NavigationHealthGroup = 51,
    PositionGroup = 52,
    ScopeRoll = 53,
    ScopePitch = 54,
    ScopeYaw = 55,
    ScopeAccel = 56,
    ScopeGyro = 57,
    FlowHealthGroup = 58,
    ZeroHealthGroup = 59,
    FlightGroup = 60,
    ControllerGroup = 61,
    CarryGroup = 62
};

enum ResultCode {
    Ok = 0,
    BadFrame = 1,
    BadSession = 2,
    Stale = 3,
    Conflict = 4,
    Invalid = 5,
    Busy = 6,
    Denied = 7,
    Incomplete = 8,
    Queued = 9,
    IoError = 10
};

enum CommandId {
    Stop = FL_Stop,
    Arm = FL_Arm,
    StartMission = FL_StartMission,
    CancelMission = FL_CancelMission,
    Land = FL_Land,
    SaveParameters = FL_SaveParameters,
    ApplyParameters = FL_ApplyParameters,
    DiscardParameters = FL_DiscardParameters,
    ZeroImu = FL_ZeroImu,
    LaserPrimary = FL_LaserPrimary,
    BaroPrimary = FL_BaroPrimary
};

struct Frame {
    uint8_t kind, type, length;
    uint16_t sequence, session;
    uint32_t time_ms;
    uint8_t payload[PayloadSize];
    Frame ();
};

uint16_t crc16 (const uint8_t *bytes, size_t length, uint16_t initial = 0xffffU);
uint16_t get16 (const uint8_t *p);
uint32_t get32 (const uint8_t *p);
void put16 (uint8_t *p, uint16_t v);
void put32 (uint8_t *p, uint32_t v);
bool encode (const Frame& f, uint8_t bytes[FrameSize]);
bool decode (const uint8_t bytes[FrameSize], Frame& f);

// Fixed memory, byte-by-byte resynchronization after truncation, noise or bad CRC.
// This is the raw32 bridge profile. No dependency on the obsolete radio adapter.
class StreamDecoder {
public:
    uint32_t good, bad, discarded;

    StreamDecoder () { reset (); }

    void reset ();
    bool feed (uint8_t byte, Frame& result);

private:
    uint8_t bytes[FrameSize], used;
};

enum Admission {
    NewRequest = 0,
    Replay = 1,
    RejectSession = 2,
    RejectStale = 3,
    RejectConflict = 4,
    RejectBusy = 5
};

class Transactions {
public:
    enum { Capacity = 8 };

    Transactions () { reset (); }

    void reset ();
    bool open (uint16_t session, bool stopped);
    Admission inspect (const Frame& req, Frame& cached) const;
    // Commit the outcome atomically with the operation at the application layer.
    void remember (const Frame& req, const Frame& resp);
    bool lookup (uint16_t sequence, Frame& resp) const;
    bool complete (uint16_t sequence, uint8_t result, uint32_t now);
    bool pending () const;

    uint16_t session () const { return act_sess; }

private:
    struct Entry {
        Frame req, resp;
        bool used;
    } cache[Capacity];

    uint16_t act_sess, newest;
    uint8_t next;
    bool has_seq;
};
}
}
#endif
