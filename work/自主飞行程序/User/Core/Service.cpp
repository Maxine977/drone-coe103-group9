#include "Service.hpp"
#include "Config.hpp"
#include <string.h>

namespace g9 {
using namespace wire;

static int32_t signed32 (const uint8_t *b) {
    uint32_t u = get32 (b);
    int32_t s;
    memcpy (&s, &u, 4);
    return s;
}

static int16_t signed16 (const uint8_t *b) {
    uint16_t u = get16 (b);
    int16_t s;
    memcpy (&s, &u, 2);
    return s;
}

static float real32 (const uint8_t *b) {
    uint32_t u = get32 (b);
    float f;
    memcpy (&f, &u, 4);
    return f;
}

static void put_real (uint8_t *b, float f) {
    uint32_t u;
    memcpy (&u, &f, 4);
    put32 (b, u);
}

void Service::reset () {
    txns.reset ();
    uploading = seen_ext = ext_wait = false;
    received = 0;
    start_ms = 0;
    ext_token = 0;
    // Keep the token counter across reset: a late completion cannot commit a
    // different request after Hello reopens the same numeric session.
}

static void res_head (const Frame& q, Frame& r, uint32_t now) {
    r = Frame ();
    r.kind = Result;
    r.type = q.type;
    r.sequence = q.sequence;
    r.session = q.session;
    r.time_ms = now;
    r.length = 1;
    r.payload[0] = Invalid;
}

// The session and sequence have already matched. Retries must be byte-identical.
static bool same_fix (const Frame& a, const Frame& b) {
    return a.length == b.length && a.time_ms == b.time_ms &&
           memcmp (a.payload, b.payload, a.length) == 0;
}

Service::ExternalAdmission Service::begin_ext (const Frame& q, Frame& r, ExternalJob& job,
                                               uint32_t now, bool supported) {
    if (q.kind != Request || q.type != ExternalPosition || q.length > PayloadSize || q.session == 0)
        return ExternalIgnored;
    res_head (q, r, now);
    if (q.session != txns.session ()) {
        r.payload[0] = BadSession;
        return ExternalReply;
    }
    if (seen_ext && q.sequence == ext_req.sequence) {
        if (same_fix (q, ext_req))
            r = ext_res;
        else
            r.payload[0] = Conflict;
        return ExternalReply;
    }
    if (seen_ext && uint16_t (q.sequence - ext_req.sequence) >= 0x8000U) {
        r.payload[0] = Stale;
        return ExternalReply;
    }
    if (ext_wait) {
        if (q.sequence == wait_req.sequence) {
            if (same_fix (q, wait_req)) return ExternalWaiting;
            r.payload[0] = Conflict;
        } else
            r.payload[0] = Busy;
        return ExternalReply;
    }

    if (!supported || q.length != PayloadSize || q.payload[17] != 0) return ExternalReply;
    const uint8_t flags = q.payload[16];
    const uint16_t err_mm = get16 (q.payload + 12), qual = get16 (q.payload + 14);
    if ((flags & ~3U) || !(flags & 1U) || qual < 600 || qual > 1000 || err_mm < 10 || err_mm > 1000)
        return ExternalReply;
    if (!fresh (now, q.time_ms, 100)) {
        r.payload[0] = Stale;
        return ExternalReply;
    }

    job.position =
        Vec3 (float (signed32 (q.payload)) * .001f, float (signed32 (q.payload + 4)) * .001f,
              float (signed16 (q.payload + 8)) * .001f);
    float sigma = float (err_mm) * .001f;
    job.variance = sigma * sigma;
    job.sample = q.time_ms;
    job.received = now;
    job.heading = (flags & 2U) != 0;
    job.yaw = float (signed16 (q.payload + 10)) * .01f * pi / 180;

    if (++next_token == 0) ++next_token;
    ext_token = job.token = next_token;
    wait_req = q;
    ext_wait = true;
    return ExternalExecute;
}

bool Service::end_ext (uint32_t token, bool accepted, Frame& r, uint32_t now) {
    if (!ext_wait || !token || token != ext_token) return false;
    res_head (wait_req, r, now);
    r.payload[0] = accepted ? Ok : Denied;
    if (accepted) {
        ext_req = wait_req;
        ext_res = r;
        seen_ext = true;
    }
    ext_wait = false;
    ext_token = 0;
    return true;
}

uint8_t Service::pack_head (const MissionPlan& p, uint8_t b[15]) {
    b[0] = p.count;
    b[1] = 0;
    put16 (b + 2, uint16_t (p.cruise_z * 1000 + .5f));
    put16 (b + 4, uint16_t (p.limits.speed * 1000 + .5f));
    put16 (b + 6, uint16_t (p.limits.acc * 1000 + .5f));
    put16 (b + 8, uint16_t (p.dwell_sec * 1000 + .5f));
    put16 (b + 10, uint16_t (p.fence * 100 + .5f));
    put16 (b + 12, uint16_t (p.timeout + .5f));
    // A 15-byte header, status and CRC exactly fill an 18-byte reply.
    // The legacy short header always means 40 cm and 10 cm/s.
    uint8_t radius = uint8_t (p.arrival_radius * 100 + .5f);
    uint8_t speed = uint8_t (p.arrival_speed * 100 + .5f);
    if (radius == 40 && speed == 10) return 14;
    b[1] = radius;
    b[14] = speed;
    return 15;
}

void Service::pack_point (const MissionPlan& p, uint8_t i, uint8_t b[11]) {
    b[0] = i;
    float x = p.waypoint[i].x * 1000, y = p.waypoint[i].y * 1000;
    put32 (b + 1, uint32_t (int32_t (x + (x < 0 ? -.5f : .5f))));
    put32 (b + 5, uint32_t (int32_t (y + (y < 0 ? -.5f : .5f))));
    put16 (b + 9, uint16_t (p.waypoint[i].z * 1000 + .5f));
}

uint16_t Service::plan_crc (const MissionPlan& p) {
    uint8_t b[15];
    uint8_t size = pack_head (p, b);
    uint16_t crc = crc16 (b, size);
    for (uint8_t i = 0; i < p.count; ++i) {
        pack_point (p, i, b);
        crc = crc16 (b, 11, crc);
    }
    return crc;
}

bool Service::handle (const Frame& q, Frame& r, const ServiceHooks& app, uint32_t now,
                      bool stopped) {
    if (q.kind != Request || q.length > PayloadSize || q.session == 0) return false;
    res_head (q, r, now);
    if (q.type == Hello) {
        if (q.length) return true;
        uint16_t prev = txns.session ();
        bool allowed =
            (!ext_wait || q.session == txns.session ()) && txns.open (q.session, stopped);
        if (prev != txns.session ()) {
            uploading = seen_ext = false;
            received = 0;
        }
        r.length = 8;
        r.payload[0] = allowed ? Ok : Busy;
        r.payload[1] = Version;
        r.payload[2] = MissionPlan::Capacity;
        r.payload[3] = Configuration::Count;
        put16 (r.payload + 4, uint16_t (app.caps));
        put16 (r.payload + 6, FirmwareVersion);
        return true;
    }

    // Read-only monitoring is available without taking command ownership.
    if (q.type == Poll) {
        if (q.length != 1 || !app.telemetry) return true;
        if (app.telemetry (app.context, q.payload[0], r)) {
            r.kind = Telemetry;
            r.type = q.payload[0];
        } else {
            r.kind = Result;
            r.type = Poll;
            r.length = 1;
            r.payload[0] = Invalid;
        }
        return true;
    }
    if (q.type == TimeSync) {
        if (q.length) return true;
        r.length = 13;
        r.payload[0] = Ok;
        put32 (r.payload + 1, q.time_ms);
        put32 (r.payload + 5, now);
        put32 (r.payload + 9, now);
        return true;
    }
    if (q.type == ReadParameter) {
        if (q.length != 3 || q.payload[2] > 1 || !app.get_param) return true;
        float v;
        uint16_t id = get16 (q.payload);
        if (app.get_param (app.context, id, q.payload[2] != 0, v)) {
            r.length = 8;
            r.payload[0] = Ok;
            put16 (r.payload + 1, id);
            r.payload[3] = q.payload[2];
            put_real (r.payload + 4, v);
        }
        return true;
    }
    if (q.type == ReadPlan) {
        if (q.length != 1 || !app.read_plan) return true;
        MissionPlan p;
        if (!app.read_plan (app.context, p)) return true;
        r.payload[0] = Ok;
        if (q.payload[0] == 0xff) {
            uint8_t size = pack_head (p, r.payload + 1);
            r.length = uint8_t (size + 3);
            put16 (r.payload + 1 + size, plan_crc (p));
        } else if (q.payload[0] < p.count) {
            r.length = 12;
            pack_point (p, q.payload[0], r.payload + 1);
        } else
            r.payload[0] = Invalid;
        return true;
    }

    if (q.session != txns.session ()) {
        r.payload[0] = BadSession;
        return true;
    }
    if (q.type == OperationStatus) {
        if (q.length != 2) return true;
        Frame cached;
        uint16_t seq = get16 (q.payload);
        r.length = 3;
        put16 (r.payload + 1, seq);
        r.payload[0] = txns.lookup (seq, cached) && cached.kind == Result && cached.length
                           ? cached.payload[0]
                           : uint8_t (Stale);
        return true;
    }
    if (q.type == ExternalPosition) {
        ExternalJob job;
        ExternalAdmission adm = begin_ext (q, r, job, now, app.external != 0);
        if (adm != ExternalExecute) return adm == ExternalReply;
        bool accepted = app.external (app.context, job.position, job.variance, job.sample,
                                      job.received, job.heading, job.yaw);
        return end_ext (job.token, accepted, r, now);
    }

    Frame cached;
    Admission choice = txns.inspect (q, cached);
    if (choice == Replay) {
        r = cached;
        return true;
    }
    if (choice != NewRequest) {
        r.payload[0] = choice == RejectConflict ? Conflict : (choice == RejectBusy ? Busy : Stale);
        return true;
    }

    // Keep STOP available and completed replies replayable. Do not remember a
    // temporary Busy, so the same mutation can be retried after publication.
    if (ext_wait && !(q.type == Command && q.length == 1 && q.payload[0] == Stop)) {
        r.payload[0] = Busy;
        return true;
    }

    // Retransmissions retain their original timestamp. Check freshness after cache.
    int32_t age = int32_t (now - q.time_ms);
    ResultCode result;
    if (age > 250 || age < -50)
        result = Stale;
    else
        result = process (q, r, app, now, stopped);
    r.payload[0] = uint8_t (result);
    txns.remember (q, r);
    return true;
}

ResultCode Service::process (const Frame& q, Frame& r, const ServiceHooks& app, uint32_t now,
                             bool stopped) {
    if (q.type == Command) {
        if (q.length != 1 || q.payload[0] > BaroPrimary || !app.command) return Invalid;
        if (q.payload[0] >= SaveParameters && !stopped) return Denied;
        return app.command (app.context, q.payload[0], q.sequence);
    }
    if (q.type == WriteParameter) {
        if (q.length != 6 || !app.set_param) return Invalid;
        if (!stopped) return Denied;
        float v = real32 (q.payload + 2);
        return finite (v) && app.set_param (app.context, get16 (q.payload), v) ? Ok : Invalid;
    }

    if (q.type != PlanBegin && q.type != PlanPoint && q.type != PlanCommit) return Invalid;
    if (!stopped) return Denied;
    if (q.type == PlanBegin) {
        MissionPlan p;
        if (q.length == 15) {
            p.arrival_radius = float (q.payload[1]) / 100.f;
            p.arrival_speed = float (q.payload[14]) / 100.f;
            if (q.payload[1] == 40 && q.payload[14] == 10) return Invalid;
        } else {
            if (q.length != 14 || q.payload[1] != 0) return Invalid;
            p.arrival_radius = .4f;
            p.arrival_speed = .1f;
        }
        p.count = q.payload[0];
        p.cruise_z = float (get16 (q.payload + 2)) * .001f;
        p.limits.speed = float (get16 (q.payload + 4)) * .001f;
        p.limits.acc = float (get16 (q.payload + 6)) * .001f;
        p.dwell_sec = float (get16 (q.payload + 8)) * .001f;
        p.fence = float (get16 (q.payload + 10)) * .01f;
        p.timeout = float (get16 (q.payload + 12));
        if (!p.valid_header ()) return Invalid;
        staged = p;
        received = 0;
        start_ms = now;
        uploading = true;
        return Ok;
    }

    if (!uploading || !fresh (now, start_ms, 5000)) {
        uploading = false;
        return Incomplete;
    }
    if (q.type == PlanPoint) {
        if (q.length != 11 || q.payload[0] >= staged.count) return Invalid;
        unsigned i = q.payload[0];
        Vec3 p (float (signed32 (q.payload + 1)) * .001f, float (signed32 (q.payload + 5)) * .001f,
                float (signed16 (q.payload + 9)) * .001f);
        if (fabsf (p.x) > staged.fence - .25f || fabsf (p.y) > staged.fence - .25f || p.z < .15f ||
            p.z > 2)
            return Invalid;
        staged.waypoint[i] = p;
        received = uint16_t (received | uint16_t (1U << i));
        return Ok;
    }

    if (q.length != 2) return Invalid;
    if (uint32_t (received) != (uint32_t (1U) << staged.count) - 1U) return Incomplete;
    if (!staged.valid () || get16 (q.payload) != plan_crc (staged)) return Invalid;
    if (!app.set_plan || !app.set_plan (app.context, staged)) return Denied;
    uploading = false;
    r.length = 3;
    put16 (r.payload + 1, plan_crc (staged));
    return Ok;
}
}
