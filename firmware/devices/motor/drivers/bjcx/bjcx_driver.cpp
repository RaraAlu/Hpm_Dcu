#include "bjcx_driver.hpp"
#include "bjcx_status.hpp"
#include "bjcx_control.hpp"
#include "motor_limits.hpp"
#include "realtime_port.h"

namespace dcu::motor {
namespace {
constexpr uint32_t status_fields = Position | Velocity | Current | MotorTemperature | MosTemperature;
// PDO 刚度单位为 0.01，阻尼单位为 0.001；BJCX 的两项 CAN 增益均按 0.1 四舍五入。
constexpr uint16_t kp_wire(uint16_t centi) { return (uint32_t{centi} + 5U) / 10U; }
constexpr uint16_t kd_wire(uint16_t milli) { return (uint32_t{milli} + 50U) / 100U; }
static_assert(kp_wire(15000) == 1500 && kd_wire(5000) == 50);
static_assert(kp_wire(10000) == 1000 && kd_wire(3000) == 30);
static_assert(kp_wire(0) == 0 && kd_wire(0) == 0 && kd_wire(300) == 3);
static_assert(kp_wire(4) == 0 && kp_wire(5) == 1 && kd_wire(49) == 0 && kd_wire(50) == 1);
static_assert(kp_wire(UINT16_MAX) == 6554 && kd_wire(UINT16_MAX) == 655);
constexpr uint32_t stop_quiet_ms = 110; // CiH408 specifies a 100 ms receive watchdog.
}

bool BjcxMotorDriver::validate(uint16_t can_id, uint16_t period_ms, uint16_t timeout_ms, bool neutral_mit) noexcept
{
    if (!can_id || can_id > 0x3ff) return false;
    return neutral_mit ? !period_ms && !timeout_ms :
           timeout_ms >= 2 && timeout_ms <= 20 && period_ms >= 2U * timeout_ms && period_ms <= 1000;
}

bool BjcxMotorDriver::configure(uint16_t can_id, uint16_t period_ms, uint16_t timeout_ms, bool neutral_mit,
                                bool cyclic_mit) noexcept
{
    if ((cyclic_mit && neutral_mit) || !validate(can_id, period_ms, timeout_ms, neutral_mit)) return false;
    can_id_ = can_id;
    period_ms_ = period_ms;
    timeout_ms_ = timeout_ms;
    neutral_mit_ = neutral_mit;
    cyclic_mit_ = cyclic_mit;
    counter_ = 0;
    enable_ = Enable::Disabled;
    requested_ = received_ = waiting_for_status_ = ambiguous_status_ = false;
    valid_fields_ = 0;
    capabilities_.feedback_fields = status_fields;
    capabilities_.control_modes = cyclic_mit ? mode_bit(ControlMode::Impedance) : 0;
    capabilities_.requires_explicit_enable = cyclic_mit;
    return true;
}

ControlEnable BjcxMotorDriver::prepare_control_enable(const Command &command, CanFrame &frame) const
{
    if (enable_ == Enable::AwaitingReply) return ControlEnable::AwaitingReply;
    if (!cyclic_mit_ || enable_ == Enable::Enabled || command.mode != ControlMode::Impedance ||
        impedance_without_effort(command))
        return ControlEnable::NotNeeded;
    encode_enable_request(frame); // configure() validated the ID; the checks above require Disabled.
    return ControlEnable::Request;
}

bool BjcxMotorDriver::encode_enable_request(CanFrame &frame) const
{
    return cyclic_mit_ && enable_ == Enable::Disabled && bjcx::encode_enable(can_id_, true, frame);
}

bool BjcxMotorDriver::encode_disable_request(CanFrame &frame) const
{
    return cyclic_mit_ && bjcx::encode_enable(can_id_, false, frame);
}

bool BjcxMotorDriver::accept_control_enable_reply(const CanFrame &frame)
{
    if (enable_ != Enable::AwaitingReply || !bjcx::matches_enable_reply(can_id_, true, frame)) return false;
    enable_ = Enable::Enabled;
    return true;
}

void BjcxMotorDriver::end_control_session()
{
    if (enable_ == Enable::Disabled) return;
    enable_ = Enable::Disabled;
    stopped_ms_ = dcu_time_now_ms();
    stop_quiet_ = true;
}

bool BjcxMotorDriver::allow_idle_probe(uint32_t now)
{
    // An idle MIT probe must not keep a previously enabled drive's CAN watchdog alive.
    if (stop_quiet_ && now - stopped_ms_ >= stop_quiet_ms) stop_quiet_ = false;
    return !stop_quiet_;
}

Result BjcxMotorDriver::encode(const Command &command, CanFrame &frame) const noexcept
{
    if (!cyclic_mit_) return Result::Unsupported;
    if (command.mode != ControlMode::Impedance || command.reserved_flags || command.current_cA ||
        command.current_limit_dA || (command.control_bits & ~(Arm | StartMotion))) return Result::InvalidCommand;
    bjcx::MitWireCommand wire{};
    constexpr double pi = 3.14159265358979323846;
    wire.position_deg = static_cast<float>(command.position_urad * (180.0 / (1e6 * pi)));
    wire.velocity_rpm = static_cast<float>(command.velocity_urad_s * (30.0 / (1e6 * pi)));
    wire.kp_raw = kp_wire(command.kp_centi);
    wire.kd_raw = kd_wire(command.kd_milli);
    const auto raw = command.torque_mNm / 1000;
    if (raw < INT16_MIN || raw > INT16_MAX) return Result::InvalidCommand;
    wire.feedforward_raw = static_cast<int16_t>(raw);
    wire.counter = counter_;
    return bjcx::encode_mit(can_id_, wire, frame) ? Result::Ok : Result::InvalidCommand;
}

bool BjcxMotorDriver::query_ready(uint32_t now) const
{
    constexpr uint32_t required = Position | Velocity | Current;
    const auto sample = query_sample(now);
    return cyclic_mit_ && !waiting_for_status_ && !ambiguous_status_ && sample.online &&
           (sample.valid_fields & required) == required;
}

bool BjcxMotorDriver::prepare_start(const Command &cmd, uint32_t now, Command &first)
{
    CanFrame frame{};
    if (!query_ready(now) || encode(cmd, frame) != Result::Ok)
        return false;
    first = cmd;
    if (cmd.kp_centi) first.position_urad = position_urad_;
    first.velocity_urad_s = first.torque_mNm = 0;
    return true;
}

bool BjcxMotorDriver::encode_neutral_mit(CanFrame &frame, uint8_t counter) const
{
    bjcx::MitWireCommand command{};
    command.counter = counter;
    return neutral_mit_ && bjcx::encode_mit(can_id_, command, frame);
}

bool BjcxMotorDriver::prepare_status_poll(uint32_t now, StatusPoll &poll) const
{
    if (!can_id_ || neutral_mit_ || (stop_quiet_ && now - stopped_ms_ < stop_quiet_ms) ||
        (requested_ && now - requested_ms_ < period_ms_)) return false;
    poll = {bjcx::status_request(can_id_), timeout_ms_, bjcx::status_reply_bytes};
    return true;
}

void BjcxMotorDriver::status_poll_submitted(uint32_t now)
{
    requested_ = true;
    // A late 0x80 has no echoed request number. Do not use it to authorize a control exchange.
    ambiguous_status_ |= waiting_for_status_;
    waiting_for_status_ = true;
    requested_ms_ = now;
}

Result BjcxMotorDriver::decode(const CanFrame &frame, Feedback &out) const noexcept
{
    if (!can_id_) return Result::NotConfigured;
    if (!bjcx::decode_status_reply(can_id_, frame, out)) return Result::InvalidFrame;
    constexpr uint32_t required = Position | Velocity | Current | MotorTemperature | MosTemperature;
    out.compact_valid = !out.motor_fault && (out.valid_fields & required) == required &&
        bjcx_feedback8(frame.data, out.compact_value);
    return Result::Ok;
}

uint8_t BjcxMotorDriver::max_rx_bytes() const
{
    return bjcx::status_reply_bytes;
}

bool BjcxMotorDriver::observe_status_reply(const CanFrame &frame, uint32_t stamp, Feedback &sample,
                                             int32_t &position, int32_t &velocity)
{
    if (decode(frame, sample) != Result::Ok) return false;
    received_ = true;
    waiting_for_status_ = false;
    received_ms_ = stamp;
    valid_fields_ = sample.valid_fields;
    if (valid_fields_ & Position) position = position_urad_ = sample.position_urad;
    if (valid_fields_ & Velocity) velocity = velocity_urad_s_ = sample.velocity_urad_s;
    return true;
}

QuerySample BjcxMotorDriver::query_sample(uint32_t now) const
{
    QuerySample snapshot{};
    const uint32_t age = now - received_ms_;
    snapshot.online = received_ && age < (neutral_mit_ ? 10U : period_ms_ + timeout_ms_);
    if (!snapshot.online) return snapshot;
    snapshot.valid_fields = valid_fields_;
    snapshot.has_motion_data = (valid_fields_ & (Position | Velocity | Current)) != 0;
    if (valid_fields_ & Position) snapshot.position_age_us = age * 1000;
    if (valid_fields_ & Velocity) snapshot.velocity_age_us = age * 1000;
    snapshot.feedback_age_ms = static_cast<uint16_t>(age);
    return snapshot;
}

}
