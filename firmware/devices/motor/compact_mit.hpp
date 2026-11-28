#pragma once

#include "motor_feedback.hpp"
#include "motor_protocol.h"

namespace dcu::motor {

inline bool unpack_zero_mit(const std::array<uint8_t, 8> &record, unsigned protocol, bool selected, Command &command)
{
    constexpr std::array<uint8_t, 8> encos_zero{0, 0, 0, 0x7f, 0xff, 0x7f, 0xf7, 0xff};
    constexpr std::array<uint8_t, 8> clear{};
    command = {};
    if (!selected) return record == clear;
    if (protocol != DCU_MOTOR_PROTOCOL_ENCOS && protocol != DCU_MOTOR_PROTOCOL_BJCX) return false;
    if (record != (protocol == DCU_MOTOR_PROTOCOL_ENCOS ? encos_zero : clear)) return false;
    command.mode = ControlMode::Impedance;
    command.control_bits = Arm | StartMotion;
    return true;
}

inline bool usable_compact_reply(const MotorFeedback &feedback)
{
    constexpr unsigned fields = Position | Velocity | Current | MotorTemperature | MosTemperature;
    constexpr unsigned running_fresh = 8U | 16U;
    return feedback.mode == ControlMode::Impedance && (feedback.status_word & running_fresh) == running_fresh &&
        !(feedback.status_word & QuerySource) && !feedback.bridge_fault && !feedback.sample.motor_fault &&
        (feedback.sample.valid_fields & fields) == fields && feedback.sample.compact_valid;
}
} // namespace dcu::motor
