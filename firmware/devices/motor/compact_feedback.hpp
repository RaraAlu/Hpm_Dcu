#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace dcu::motor {

using Feedback8 = std::array<uint8_t, 8>;

inline Feedback8 pack_feedback_words(uint16_t position, uint16_t velocity, uint16_t current,
                                     uint8_t motor_temperature, uint8_t mos_temperature)
{
    return {uint8_t(position), uint8_t(position >> 8), uint8_t(velocity), uint8_t(velocity >> 8),
            uint8_t(current), uint8_t(current >> 8), motor_temperature, mos_temperature};
}

// Input is an ACK1 already validated by the ENCOS driver.
inline Feedback8 encos_feedback8(const uint8_t *data)
{
    return pack_feedback_words((uint16_t(data[1]) << 8) | data[2],
        (uint16_t(data[3]) << 4) | (data[4] >> 4), (uint16_t(data[4] & 15) << 8) | data[5],
        data[6], data[7]);
}

// The native BJCX status reply contains big-endian binary32 degrees and rpm.
// Never wrap or saturate a physical reading into the single-turn representation.
inline bool bjcx_feedback8(const uint8_t *data, Feedback8 &result)
{
    const auto read_float = [](const uint8_t *b) {
        const uint32_t bits = (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3];
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    };
    const float degrees = read_float(data + 3), rpm = read_float(data + 7);
    const auto representable = [](float value) { return value >= -327.68f && value <= 327.67f; };
    if (!representable(degrees) || !representable(rpm)) return false;
    const auto centi = [](float value) { return static_cast<uint16_t>(::lround(double(value) * 100)); };
    result = pack_feedback_words(centi(degrees), centi(rpm), (uint16_t(data[11]) << 8) | data[12], data[13], data[14]);
    return true;
}

} // namespace dcu::motor
