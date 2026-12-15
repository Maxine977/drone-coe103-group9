#include "Protocol.hpp"
#include <string.h>

namespace g9 {
namespace wire {
Frame::Frame () : kind (Request), type (Hello), length (0), sequence (0), session (0), time_ms (0) {
    memset (payload, 0, sizeof (payload));
}

uint16_t get16 (const uint8_t *p) {
    return uint16_t (uint16_t (p[0]) | uint16_t (uint16_t (p[1]) << 8));
}

uint32_t get32 (const uint8_t *p) {
    return uint32_t (p[0]) | (uint32_t (p[1]) << 8) | (uint32_t (p[2]) << 16) |
           (uint32_t (p[3]) << 24);
}

void put16 (uint8_t *p, uint16_t v) {
    p[0] = uint8_t (v);
    p[1] = uint8_t (v >> 8);
}

void put32 (uint8_t *p, uint32_t v) {
    p[0] = uint8_t (v);
    p[1] = uint8_t (v >> 8);
    p[2] = uint8_t (v >> 16);
    p[3] = uint8_t (v >> 24);
}

uint16_t crc16 (const uint8_t *b, size_t n, uint16_t crc) {
    for (size_t i = 0; i < n; ++i) {
        crc = uint16_t (crc ^ uint16_t (uint16_t (b[i]) << 8));
        for (unsigned j = 0; j < 8; ++j)
            crc =
                uint16_t ((crc & 0x8000U) ? (uint32_t (crc) << 1) ^ 0x1021U : uint32_t (crc) << 1);
    }
    return crc;
}

bool encode (const Frame& f, uint8_t b[FrameSize]) {
    if (f.length > PayloadSize || f.kind < Request || f.kind > Stream) return false;
    memset (b, 0, FrameSize);
    b[0] = f.kind;
    b[1] = Version;
    b[2] = f.type;
    b[3] = f.length;
    put16 (b + 4, f.sequence);
    put32 (b + 6, f.time_ms);
    memcpy (b + 10, f.payload, f.length);
    put16 (b + 28, f.session);
    put16 (b + 30, crc16 (b, 30));
    return true;
}

bool decode (const uint8_t b[FrameSize], Frame& f) {
    if (b[0] < Request || b[0] > Stream || b[1] != Version || b[3] > PayloadSize ||
        crc16 (b, 30) != get16 (b + 30))
        return false;
    for (unsigned i = 10U + b[3]; i < 28; ++i)
        if (b[i] != 0) return false;
    f.kind = b[0];
    f.type = b[2];
    f.length = b[3];
    f.sequence = get16 (b + 4);
    f.time_ms = get32 (b + 6);
    f.session = get16 (b + 28);
    memcpy (f.payload, b + 10, PayloadSize);
    return true;
}

void StreamDecoder::reset () {
    used = 0;
    good = bad = discarded = 0;
    memset (bytes, 0, sizeof (bytes));
}

bool StreamDecoder::feed (uint8_t byte, Frame& f) {
    bytes[used++] = byte;
    while (used && (bytes[0] < Request || bytes[0] > Stream || (used > 1 && bytes[1] != Version) ||
                    (used > 3 && bytes[3] > PayloadSize))) {
        --used;
        memmove (bytes, bytes + 1, used);
        ++discarded;
    }
    if (used < FrameSize) return false;
    if (decode (bytes, f)) {
        used = 0;
        ++good;
        return true;
    }
    --used;
    memmove (bytes, bytes + 1, used);
    ++bad;
    ++discarded;
    return false;
}

void Transactions::reset () {
    act_sess = newest = 0;
    next = 0;
    has_seq = false;
    for (unsigned i = 0; i < Capacity; ++i) cache[i].used = false;
}

bool Transactions::open (uint16_t s, bool stopped) {
    if (s == 0) return false;
    if (s == act_sess) return true; // reconnect with same session never clears deduplication
    if (!stopped || pending ()) return false;
    reset ();
    act_sess = s;
    return true;
}

static bool same_req (const Frame& a, const Frame& b) {
    return a.kind == b.kind && a.type == b.type && a.length == b.length && a.session == b.session &&
           a.time_ms == b.time_ms && memcmp (a.payload, b.payload, a.length) == 0;
}

Admission Transactions::inspect (const Frame& q, Frame& reply) const {
    if (q.kind != Request || q.session == 0 || q.session != act_sess || q.length > PayloadSize)
        return RejectSession;
    for (unsigned i = 0; i < Capacity; ++i)
        if (cache[i].used && cache[i].req.sequence == q.sequence) {
            if (!same_req (cache[i].req, q)) return RejectConflict;
            reply = cache[i].resp;
            return Replay;
        }
    if (has_seq &&
        (uint16_t (q.sequence - newest) == 0 || uint16_t (q.sequence - newest) >= 0x8000U))
        return RejectStale;
    if (pending () && !(q.type == Command && q.length == 1 && q.payload[0] == Stop))
        return RejectBusy;
    return NewRequest;
}

void Transactions::remember (const Frame& q, const Frame& r) {
    // Keep a queued asynchronous result until its completion is observed. Only
    // STOP can enter while pending, so at most one cache entry is pinned.
    for (unsigned i = 0; i < Capacity && cache[next].used && cache[next].resp.length &&
                         cache[next].resp.payload[0] == Queued;
         ++i)
        next = uint8_t ((next + 1U) % Capacity);
    cache[next].req = q;
    cache[next].resp = r;
    cache[next].used = true;
    next = uint8_t ((next + 1U) % Capacity);
    newest = q.sequence;
    has_seq = true;
}

bool Transactions::pending () const {
    for (unsigned i = 0; i < Capacity; ++i)
        if (cache[i].used && cache[i].resp.length && cache[i].resp.payload[0] == Queued)
            return true;
    return false;
}

bool Transactions::lookup (uint16_t sequence, Frame& resp) const {
    for (unsigned i = 0; i < Capacity; ++i)
        if (cache[i].used && cache[i].req.sequence == sequence) {
            resp = cache[i].resp;
            return true;
        }
    return false;
}

bool Transactions::complete (uint16_t sequence, uint8_t result, uint32_t now) {
    for (unsigned i = 0; i < Capacity; ++i)
        if (cache[i].used && cache[i].req.sequence == sequence && cache[i].resp.length &&
            cache[i].resp.payload[0] == Queued) {
            cache[i].resp.payload[0] = result;
            cache[i].resp.time_ms = now;
            return true;
        }
    return false;
}
}
}
