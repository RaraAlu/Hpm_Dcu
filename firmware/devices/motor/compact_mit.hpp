#pragma once

#include "motor_feedback.hpp"
#include "motor_protocol.h"

namespace dcu::motor {

inline bool usable_compact_reply(const MotorFeedback &feedback)
{
    constexpr unsigned fields = Position | Velocity | Current | MotorTemperature | MosTemperature;
    constexpr unsigned running_fresh = 8U | 16U;
    return feedback.mode == ControlMode::Impedance && (feedback.status_word & running_fresh) == running_fresh &&
        !(feedback.status_word & QuerySource) && !feedback.bridge_fault && !feedback.sample.motor_fault &&
        (feedback.sample.valid_fields & fields) == fields && feedback.sample.compact_valid;
}
} // namespace dcu::motor
