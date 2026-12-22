#include "FlightLink.h"
#include "FlightCore.h"
#include "FlightApi.hpp"
#include "Telemetry.h"
#include <string.h>
#include "Core/Service.hpp"
using namespace g9;
using namespace g9::wire;
static Service service;
static StreamDecoder ser_dec;
static FL_CmdFn board_cmd;
static FL_DataFn board_data;

void FL_Bind (FL_CmdFn cmd, FL_DataFn data) {
    board_cmd = cmd;
    board_data = data;
}

static ResultCode command (void *, uint8_t cmd, uint16_t seq) {
    return board_cmd ? ResultCode (board_cmd (cmd, seq)) : Denied;
}

static bool get_param (void *, uint16_t id, bool pending, float& value) {
    return FC_GetParameter (id, pending ? 1 : 0, &value) != 0;
}

static bool set_param (void *, uint16_t id, float value) {
    return FC_SetParameter (id, value) != 0;
}

static bool set_plan (void *, const MissionPlan& p) {
    return flight::set_plan (p);
}

static bool read_plan (void *, MissionPlan& p) {
    p = flight::get_plan ();
    return true;
}

static bool external (void *, const Vec3& p, float variance, uint32_t sample, uint32_t now,
                      bool heading, float yaw) {
    if (!FC_External (p.x, p.y, p.z, variance, sample, now)) return false;
    if (heading) FC_Heading (yaw, .04f, .04f);
    return true;
}

static bool telemetry (void *, uint8_t group, Frame& reply) {
    return board_data && board_data (group, reply.payload, &reply.length, &reply.time_ms) != 0;
}

// Keep the in-progress sample window separate from the last complete batch.
enum { ScopeMode = 8, CarryMode = 13, LeaseMs = 2000, ScopeCount = 3, SampleSize = 6 };

static struct {
    uint32_t renewed, next, first, stamp;
    uint16_t session, sequence;
    uint8_t source, mode, period, slot, bg_idx, used, ready, complete, changed;
    uint8_t samples[PayloadSize], batch[PayloadSize];
} stream;

static Frame latest, claimed;
static const uint8_t slow[] = {32, 50, 35, 36, 33, 37, 38, 39, 40, 41,
                               44, 48, 51, 34, 47, 42, 43, 45, 46, 49, FlowHealthGroup, ZeroHealthGroup,
                               FlightGroup, ControllerGroup};
static const uint8_t focus[][6] = {{35, 36, 33, 35, 36, 41}, {40, 44, 41, 40, 44, 41},
                                   {34, 38, 47, 34, 38, 34}, {52, 52, 52, 52, 52, 52},
                                   {34, 34, 34, 34, 34, 34}, {40, 40, 40, 40, 40, 40},
                                   {41, 41, 41, 41, 41, 41}, {44, 44, 44, 44, 44, 44}};

static void clear_stream () {
    memset (&stream, 0, sizeof (stream));
}

static void subscribe (const Frame& q, Frame& r, uint32_t now, uint8_t source, uint8_t stopped) {
    r.kind = Result;
    r.type = Subscribe;
    r.sequence = q.sequence;
    r.session = q.session;
    r.time_ms = now;
    r.length = 1;
    r.payload[0] = Invalid;

    if (q.length != 2 || (source != 1 && source != 3)) return;
    uint8_t mode = q.payload[0], period = q.payload[1];
    if (mode > CarryMode ||
        (period && period != 4 && period != 5 && period != 8 && period != 10 && period != 20) ||
        (mode == CarryMode ? (!stopped || period != 10) : (mode >= ScopeMode && period != 4)))
        return;
    if (stream.period && (stream.session != q.session || stream.source != source)) {
        r.payload[0] = Busy;
        return;
    }

    if (!period || stream.mode != mode || stream.period != period) {
        clear_stream ();
        stream.period = period;
        stream.mode = mode;
        stream.source = source;
        stream.session = q.session;
        stream.next = now + period;
    }
    stream.renewed = now;
    r.payload[0] = Ok;
    r.payload[1] = mode;
    r.payload[2] = period;
    r.length = 3;
}

uint8_t FL_CarryActive (void) {
    return stream.mode == CarryMode;
}

uint8_t FL_ScopeGroup (void) {
    return stream.period && stream.mode >= ScopeMode && !FL_CarryActive () ? uint8_t (ScopeRoll + stream.mode - ScopeMode)
                                                     : 0;
}

void FL_ScopeSample (uint32_t now, const float values[3]) {
    if (!FL_ScopeGroup ()) return;
    if (now - stream.first != 2U * stream.used) stream.used = 0;
    if (!stream.used) stream.first = now;
    Telemetry_Scope (stream.samples + SampleSize * stream.used, values, stream.mode >= 11);
    if (++stream.used == ScopeCount) {
        memcpy (stream.batch, stream.samples, PayloadSize);
        stream.stamp = stream.first;
        stream.complete = 1;
        stream.used = 0;
    }
}

void FL_FlightChanged () {
    if (stream.period) stream.changed = 1;
}

static uint8_t next_group () {
    if (FL_CarryActive ()) return CarryGroup;
    // Coalesce transitions without adding any radio slots or splitting scope batches.
    if (stream.changed) {
        stream.changed = 0;
        return FlightGroup;
    }
    // Slots 0 and 4 serve background groups. The six other slots rotate
    // through the selected profile. Scope batches take priority over both.
    uint8_t slot = stream.slot;
    stream.slot = (slot + 1) & 7;
    if (stream.mode < ScopeMode && slot != 0 && slot != 4)
        return focus[stream.mode][slot - (slot > 4 ? 2 : 1)];

    uint8_t group = slow[stream.bg_idx++];
    if (stream.bg_idx == sizeof (slow)) stream.bg_idx = 0;
    return group;
}

FC_STAGE uint8_t FL_StreamTick (uint32_t now) {
    if (!stream.period) return 0;
    if (now - stream.renewed >= LeaseMs) {
        clear_stream ();
        return 0;
    }
    if (int32_t (now - stream.next) < 0) return 0;

    // Skip missed periods so a late tick cannot trigger a burst.
    stream.next += stream.period;
    if (int32_t (now - stream.next) >= 0) stream.next = now + stream.period;

    // A deferred frame expires only when the next sample replaces it.
    const uint8_t dropped = stream.ready;
    latest.kind = Stream;
    latest.session = stream.session;
    latest.sequence = ++stream.sequence;
    if (stream.complete) {
        latest.type = FL_ScopeGroup ();
        latest.time_ms = stream.stamp;
        latest.length = PayloadSize;
        memcpy (latest.payload, stream.batch, PayloadSize);
        stream.complete = 0;
    } else {
        latest.type = next_group ();
        if (!telemetry (0, latest.type, latest)) {
            stream.ready = 0;
            return 1 + dropped;
        }
    }
    stream.ready = 1;
    return dropped;
}

uint8_t FL_StreamTake (uint8_t radio_busy) {
    if (!stream.ready || (stream.source != 1 && radio_busy)) return 0;
    claimed = latest;
    stream.ready = 0;
    return stream.source;
}

void FL_StreamEncode (uint8_t packet[32]) {
    encode (claimed, packet);
}

void FL_Init (void) {
    service.reset ();
    ser_dec.reset ();
    clear_stream ();
}

uint8_t FL_Process (const uint8_t bytes[32], uint8_t resp[32], uint32_t now, uint8_t stopped) {
    return FL_ProcessOn (bytes, resp, now, stopped, 1);
}

FC_STAGE uint8_t FL_ProcessOn (const uint8_t bytes[32], uint8_t resp[32], uint32_t now, uint8_t stopped,
                      uint8_t source) {
    Frame q, r;
    if (!decode (bytes, q)) return 0;
    if (q.type == Subscribe && q.kind == Request && q.session) {
        subscribe (q, r, now, source, stopped);
        return encode (r, resp) ? 1 : 0;
    }

    // Bit 9 adds group 60. Bits 10/11 advertise the linked estimators.
#if G9_COMPACT_NAV
    const unsigned capabilities = 0x7ffU;
#elif G9_DELAYED_NAV
    const unsigned capabilities = 0xbffU;
#else
    const unsigned capabilities = 0xfffU;
#endif
    const ServiceHooks hooks = {0, capabilities | 0x1000U, command,  get_param, set_param,
                                set_plan, read_plan, external, telemetry};
    return service.handle (q, r, hooks, now, stopped != 0) && encode (r, resp) ? 1 : 0;
}

void FL_Complete (uint16_t sequence, uint8_t result, uint32_t now) {
    service.complete (sequence, result, now);
}

uint16_t FL_Session (void) {
    return service.session ();
}

uint8_t FL_BeginExternal (const uint8_t bytes[32], uint8_t resp[32], FL_ExternalJob_t *job,
                          uint32_t now) {
    Frame q, r;
    if (!job || !decode (bytes, q)) return FL_EXTERNAL_IGNORED;
    Service::ExternalJob pending;
    Service::ExternalAdmission adm = service.begin_ext (q, r, pending, now);
    if (adm == Service::ExternalReply) {
        if (!encode (r, resp)) return FL_EXTERNAL_IGNORED;
    }
    if (adm == Service::ExternalExecute) {
        job->x = pending.position.x;
        job->y = pending.position.y;
        job->height = pending.position.z;
        job->variance = pending.variance;
        job->yaw = pending.yaw;
        job->sample_ms = pending.sample;
        job->received_ms = pending.received;
        job->token = pending.token;
        job->heading = pending.heading ? 1 : 0;
    }
    return uint8_t (adm);
}

uint8_t FL_CompleteExternal (uint32_t token, uint8_t accepted, uint8_t resp[32], uint32_t now) {
    if (accepted > 1) return 0;
    Frame r;
    return service.end_ext (token, accepted != 0, r, now) && encode (r, resp) ? 1 : 0;
}

uint8_t FL_ExternalBusy (void) {
    return service.ext_busy () ? 1 : 0;
}

uint8_t FL_ReceiveByte (uint8_t byte, uint8_t bytes[32]) {
    Frame f;
    return ser_dec.feed (byte, f) && encode (f, bytes) ? 1 : 0;
}
