#ifndef G9_CONFIG_HPP
#define G9_CONFIG_HPP
#include "Estimation.hpp"
#include "Control.hpp"
#include "Flow.hpp"

namespace g9 {
struct ParameterInfo {
    uint16_t id;
    float min_val, max_val, initial;
    bool is_int;
};

class Configuration {
public:
    enum {
        LegacyCount = 83,
        LegacyEncodedSize = LegacyCount * 4,
        Count = 87,
        EncodedSize = Count * 4,
        Schema = 2
    };

    float value[Count];
    Configuration ();
    static int index (uint16_t id);
    static uint16_t id (unsigned index);
    static bool describe (uint16_t id, ParameterInfo& result);
    bool get (uint16_t id, float& result) const;
    bool set (uint16_t id, float v);
    bool valid () const;
    Calibration3 calibration (uint16_t first) const;
    PositionConfig position () const;
    FlowConfig flow () const;
    void encode (uint8_t bytes[EncodedSize]) const;
    bool decode (const uint8_t bytes[EncodedSize]);
    bool read_ver (const uint8_t *bytes, uint16_t schema);
};
}
#endif
