#include "Journal.hpp"
#include "Protocol.hpp"
#include <string.h>

namespace g9 {
using namespace wire;

uint32_t Journal::generation (const uint8_t *p) {
    return get32 (p + 8);
}

void Journal::prepare (uint8_t *p, uint32_t gen, const uint16_t legacy[LegacyWords],
                       const uint8_t config[Configuration::EncodedSize]) {
    memset (p, 0xff, RecordSize);
    put32 (p, 0x46433947UL);
    put16 (p + 4, Configuration::Schema);
    put16 (p + 6, PayloadSize);
    put32 (p + 8, gen);
    for (unsigned i = 0; i < LegacyWords; ++i) put16 (p + 16 + i * 2, legacy[i]);
    memcpy (p + 16 + LegacyWords * 2, config, Configuration::EncodedSize);
    put16 (p + 12, crc16 (p + 16, PayloadSize, crc16 (p, 12)));
    // Commit halfword at 14 stays erased. Hardware writes it LAST after readback.
}

bool Journal::valid (const uint8_t *p) {
    uint16_t schema = get16 (p + 4);
    unsigned payload = schema == 1 ? OldPayloadSize : PayloadSize;
    if (get32 (p) != 0x46433947UL || (schema != 1 && schema != Configuration::Schema) ||
        get16 (p + 6) != payload || get16 (p + 14) != Commit || get16 (p + 16) != 0xc5c5)
        return false;
    if (get16 (p + 12) != crc16 (p + 16, payload, crc16 (p, 12))) return false;
    Configuration c;
    return c.read_ver (p + 16 + LegacyWords * 2, schema);
}

bool Journal::configuration (const uint8_t *p, uint8_t config[Configuration::EncodedSize]) {
    if (!valid (p)) return false;
    Configuration c;
    if (!c.read_ver (p + 16 + LegacyWords * 2, get16 (p + 4))) return false;
    c.encode (config);
    return true;
}

int Journal::choose (const uint8_t *a, const uint8_t *b) {
    bool va = valid (a), vb = valid (b);
    if (!va && !vb) return -1;
    if (!va) return 1;
    if (!vb) return 0;
    uint32_t delta = generation (b) - generation (a);
    return delta != 0 && delta < 0x80000000UL ? 1 : 0;
}
}
