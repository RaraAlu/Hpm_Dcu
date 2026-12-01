#include "encos_driver.hpp"
#include "encos_parameter_transactions.hpp"
#include "motor_limits.hpp"
#include "cfg/encos_runtime.hpp"
#include <cmath>

namespace dcu::motor {
namespace parameters = dcu::motor::encos_parameters;
using namespace encos_runtime;

namespace {
uint16_t age_ms(uint32_t elapsed, bool seen)
{
    return !seen || elapsed > UINT16_MAX ? UINT16_MAX : static_cast<uint16_t>(elapsed);
}
uint32_t age_us(uint32_t elapsed, bool seen)
{
    return !seen || elapsed > UINT32_MAX / 1000 ? UINT32_MAX : elapsed * 1000;
}
}

void EncosMotorDriver::bind_session(unsigned device, unsigned bus, uint8_t format, uint16_t power_period)
    noexcept
{
    queries_ = {};
    queries_.device = device;
    queries_.bus = bus;
    queries_.frame_format = format;
    queries_.power_period_ms = power_period;
}

bool EncosMotorDriver::query_ready(uint32_t now) const
{
    const auto sample = query_sample(now);
    return !next_range_query_ && sample.online && (sample.valid_fields & (Position | Velocity | Current)) ==
           (Position | Velocity | Current);
}

bool EncosMotorDriver::prepare_start(const Command &command, uint32_t now, Command &first)
{
    const bool no_effort = impedance_without_effort(command);
    if (!query_ready(now)) return false;
    if (!read_mit_ranges_ && (std::fabs(double(queries_.velocity)) > 20000.0 ||
        (!no_effort && (command.mode == ControlMode::Position || command.mode == ControlMode::Impedance) &&
         std::fabs(double(command.position_urad) - queries_.position) > 100000.0)))
        return false;

    parameters::abort_internal(queries_.bus);
    if (read_mit_ranges_) {
        first = command;
        if (command.kp_centi) first.position_urad = queries_.position;
        first.velocity_urad_s = first.torque_mNm = 0;
    } else if (no_effort) {
        first = command;
    } else {
        first = {};
        first.control_bits = Arm;
        first.mode = ControlMode::Position;
        first.position_urad = queries_.position;
        first.current_limit_dA = route_.current_limit_dA < 4095 ? route_.current_limit_dA : 4095;
    }
    CanFrame frame{};
    return encode(first, frame) == Result::Ok;
}

bool EncosMotorDriver::start_query(uint32_t now, bool active)
{
    auto &q = queries_;
    if (!active && next_range_query_)
        return parameters::start_query(q.bus, q.device, next_range_query_, 1, now,
                                       ParameterDialect::EncosLegacy, route_.can_id, q.frame_format);
    for (unsigned k = active ? 3u : 0u; k < 4; ++k) {
        const auto period = k == 3 ? q.power_period_ms : query_period_ms[k];
        if (!period || ((q.requested_mask & (1u << k)) && now - q.request_ms[k] < period))
            continue;
        if (!parameters::start_query(q.bus, q.device, k + 1, 1, now, ParameterDialect::EncosLegacy,
                                     route_.can_id, q.frame_format))
            return false;
        q.request_ms[k] = now;
        q.requested_mask |= 1u << k;
        return true;
    }
    return false;
}

ObservationResult EncosMotorDriver::observe(const CanFrame &frame, uint32_t stamp, uint32_t now,
                                           bool active, Feedback &sample, int32_t &position, int32_t &velocity)
{
    auto &q = queries_;
    const auto observation = parameters::consume(q.bus, q.device, frame, now);
    if (observation.acknowledged) return ObservationResult::Acknowledged;
    if (!observation.valid) return ObservationResult::Invalid;
    // ENCOS manual 10.5: gain endpoints are unsigned integers, angle/speed are
    // signed hundredths and torque is signed tenths. Only matched read replies arrive here.
    if (!active && next_range_query_ && observation.range_code == next_range_query_) {
        const auto code = observation.range_code;
        const double scale = code < 25 ? 1.0 : code == 27 ? 10.0 : 100.0;
        const auto endpoint = [code, scale](uint16_t word) {
            return (code < 25 || word < 32768 ? int(word) : int(word) - 65536) / scale;
        };
        const double lo = endpoint(observation.range_min), hi = endpoint(observation.range_max);
        if (!(lo <= 0 && hi > 0) || (code < 25 && lo != 0)) return ObservationResult::Invalid;
        double *ranges[] = {profile_.kp, profile_.kd, profile_.pos, profile_.vel, profile_.torque};
        auto *range = ranges[code - 23];
        // The compact feedback decoder on RK uses the catalogued position and velocity ranges.
        if ((code == 25 || code == 26) && (range[0] != lo || range[1] != hi))
            return ObservationResult::Invalid;
        range[0] = lo;
        range[1] = hi;
        next_range_query_ = code == 27 ? 0 : code + 1;
    }

    switch (observation.field) {
    case parameters::Field::Position:
        position = q.position = observation.value;
        q.position_ms = stamp;
        q.position_seen = true;
        if (observation.update_actual && !active) sample.position_urad = observation.value;
        break;
    case parameters::Field::Velocity:
        velocity = q.velocity = observation.value;
        q.velocity_ms = stamp;
        q.velocity_seen = true;
        if (observation.update_actual && !active) sample.velocity_urad_s = observation.value;
        break;
    case parameters::Field::Current:
        q.current_ms = stamp;
        q.current_seen = true;
        if (!active) {
            sample.current_cA = static_cast<int16_t>(observation.value);
            const double torque = double(sample.current_cA) * capabilities_.torque_constant_Nm_A * 10;
            if (capabilities_.torque_constant_Nm_A > 0 && torque >= INT32_MIN && torque <= INT32_MAX)
                sample.torque_mNm = static_cast<int32_t>(torque);
        }
        break;
    case parameters::Field::Power:
        q.power_mW = observation.value;
        q.power_ms = stamp;
        q.power_seen = q.new_power = true;
        break;
    case parameters::Field::None:
        break;
    }
    q.online_ms = stamp;
    q.online_seen = true;
    const auto type = frame.data[0] >> 5;
    if (type >= 1 && type <= 5) sample.motor_fault = frame.data[0] & 31;
    return ObservationResult::Valid;
}

void EncosMotorDriver::observe_cyclic(uint32_t stamp, bool first)
{
    auto &q = queries_;
    if (first) q.position_seen = q.velocity_seen = q.current_seen = false;
    q.online_seen = true;
    q.online_ms = stamp;
}

QuerySample EncosMotorDriver::query_sample(uint32_t now) const
{
    const auto &q = queries_;
    const auto pos = now - q.position_ms, vel = now - q.velocity_ms, cur = now - q.current_ms;
    QuerySample sample{};
    sample.online = q.online_seen && now - q.online_ms <= query_online_ms;
    if (q.position_seen && pos <= query_position_ms) sample.valid_fields |= Position;
    if (q.velocity_seen && vel <= query_velocity_ms) sample.valid_fields |= Velocity;
    if (q.current_seen && cur <= query_current_ms) sample.valid_fields |= Current;
    if (sample.valid_fields == (Position | Velocity | Current)) {
        auto oldest = pos > vel ? pos : vel;
        if (cur > oldest) oldest = cur;
        sample.feedback_age_ms = age_ms(oldest, true);
    }
    sample.position_age_us = age_us(pos, q.position_seen);
    sample.velocity_age_us = age_us(vel, q.velocity_seen);
    sample.has_motion_data = q.position_seen || q.velocity_seen || q.current_seen;
    sample.power_mW = q.power_mW;
    sample.power_age_ms = age_ms(now - q.power_ms, q.power_seen);
    sample.power_valid = q.power_period_ms && q.power_seen && now - q.power_ms < q.power_period_ms * 3u;
    sample.new_power = q.new_power;
    return sample;
}

void EncosMotorDriver::acknowledge_queries() { queries_.new_power = false; }

}
