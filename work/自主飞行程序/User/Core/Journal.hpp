#ifndef G9_JOURNAL_HPP
#define G9_JOURNAL_HPP
#include "Config.hpp"

namespace g9 {
class Journal {
public:
    enum {
        LegacyWords = 16,
        OldPayloadSize = LegacyWords * 2 + Configuration::LegacyEncodedSize,
        PayloadSize = LegacyWords * 2 + Configuration::EncodedSize,
        RecordSize = 16 + PayloadSize,
        Commit = 0xa55a
    };

    static bool valid (const uint8_t *record);
    static int choose (const uint8_t *a, const uint8_t *b);
    static uint32_t generation (const uint8_t *record);
    static bool configuration (const uint8_t *record, uint8_t config[Configuration::EncodedSize]);
    static void prepare (uint8_t *record, uint32_t generation, const uint16_t legacy[LegacyWords],
                         const uint8_t config[Configuration::EncodedSize]);
};
}
#endif
