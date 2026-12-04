#include "detail/gateway_application_impl.hpp"

extern "C" uint32_t dcu_motor_probe_tick(bool enabled);

namespace dcu::app::gateway_application::detail {
namespace {
constexpr uint32_t reply_ms = 5, online_ms = 40, drain_ms = 20, startup_ms = 10000;
// 命令租约超时 0x04 和无效 PDO／周期故障 0x40 是可恢复的板级锁存。
constexpr uint16_t idle_board_fault_mask = 0x44U;
// 从首次使能到周期控制接管须短于 BJCX 的 100 ms 静默停机期限。
constexpr uint32_t enabled_startup_ms = 80;
enum class ProbeAction { Wait, Enable, Mit };
constexpr ProbeAction probe_action(uint32_t bit, uint32_t members, uint32_t sent, uint32_t ack, bool starting)
{
    if (!(members & bit)) return ProbeAction::Mit;
    if (!starting) return ProbeAction::Wait;
    if (ack == members && sent == members) return ProbeAction::Mit;
    return sent & bit ? ProbeAction::Wait : ProbeAction::Enable;
}
static_assert(probe_action(1, 3, 0, 0, false) == ProbeAction::Wait);
static_assert(probe_action(2, 3, 1, 1, true) == ProbeAction::Enable);
static_assert(probe_action(1, 3, 3, 1, true) == ProbeAction::Wait);
static_assert(probe_action(2, 3, 3, 3, true) == ProbeAction::Mit);
static_assert(probe_action(4, 3, 0, 0, false) == ProbeAction::Mit);
static_assert([] {
    constexpr uint32_t arms = 0x1ff8;
    for (uint32_t bit = 8; bit <= 0x1000; bit <<= 1) {
        for (uint32_t missing = 8; missing <= 0x1000; missing <<= 1)
            if (probe_action(bit, arms, arms, arms ^ missing, true) != ProbeAction::Wait) return false;
        if (probe_action(bit, arms, arms, arms, true) != ProbeAction::Mit) return false;
    }
    return true;
}());
}

void GatewayApplication::select_motor_grant()
{
    revoke_motor_grant(GrantReason::Busy);
    grant_.enabled = true;
    grant_.probing_buses = 0;
    grant_.members = 0;
    for (const auto &route : routes_) grant_.members |= route.members;
    grant_.enable_members = 0;
    for (auto bits = grant_.members; bits; bits &= bits - 1U) {
        const unsigned a = __builtin_ctz(bits);
        if (devices_[a].requires_explicit_enable()) grant_.enable_members |= 1U << a;
    }
    for (auto &probe : probes_) probe = {};
}

void GatewayApplication::revoke_motor_grant(GrantReason reason)
{
    // 回执丢失也可能已使能。撤销全部已提交者，不再用探活续期。
    if (grant_.probing_start || grant_.enable_sent) grant_.enable_failed = true;
    if (grant_.enable_sent) {
        grant_.last_enable_sent = grant_.enable_sent;
        grant_.last_enable_ack = grant_.enable_ack;
        grant_.disable_queued = 0;
        for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
            for (unsigned j = 0; j < bus_device_count_[c]; ++j) {
                const unsigned a = devices_on_bus_[c][j];
                if (!(grant_.enable_sent & (1U << a))) continue;
                if (probes_[a].tx) dcu_can_cancel_tx(c, probes_[a].tx);
                probes_[a] = {};
                if (devices_[a].revoke_enable(j)) grant_.disable_queued |= 1U << a;
            }
        }
    }
    grant_.enable_sent = grant_.enable_ack = 0;
    grant_.probing_start = false;
    grant_.status.state = GrantState::Denied;
    grant_.status.reason = reason;
    grant_.status.session = grant_.verified = 0;
    for (auto &probe : probes_) probe.seen = false;
}

bool GatewayApplication::grant_matches(const BoardCommand &command) const
{
    const auto &s = grant_.status;
    return s.state == GrantState::Granted && command.grant == s.session &&
        command.boot_low == uint32_t(s.boot) && command.boot_high == uint32_t(s.boot >> 32);
}

bool GatewayApplication::clear_idle_board_faults()
{
    if (!preop_access_allowed() || raw_only(state_.mode) ||
        grant_.status.state != GrantState::Denied || layout_.switching() || layout_.topology ||
        (state_.board_fault & ~idle_board_fault_mask)) return false;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        if (!state_.channels[c].enabled) continue;
        if (state_.bus_fault[c] || dcu_can_pending(c, DCU_CAN_DEVICE_ANY) || dcu_can_is_bus_off_fast(c)) return false;
        for (unsigned j = 0; j < bus_device_count_[c]; ++j)
            if (devices_[devices_on_bus_[c][j]].faulted()) return false;
    }
    state_.board_fault &= ~idle_board_fault_mask;
    return true;
}

GrantStatus GatewayApplication::motor_grant_status()
{
    auto &s = grant_.status;
    const auto now = dcu_time_now_ms();
    s.online = s.faults = 0;
    for (auto bits = grant_.members; bits; bits &= bits - 1U) {
        const unsigned a = __builtin_ctz(bits);
        const auto &p = probes_[a];
        if (p.seen && now - p.seen_ms < online_ms) s.online |= 1U << a;
        if (devices_[a].faulted()) s.faults |= 1U << a;
    }
    return s;
}

bool GatewayApplication::request_motor_grant(uint32_t request)
{
    if (!grant_.enabled || (!state_.operational && !preop_access_allowed()) || raw_only(state_.mode) ||
        layout_.switching() || layout_.topology || !request) return false;
    auto &s = grant_.status;
    if (s.state != GrantState::Denied) return request == s.request;
    s.request = request;
    s.boot = readiness().boot_id;
    motor_grant_status();
    bool bus_fault = false;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c)
        if (state_.channels[c].enabled && (state_.bus_fault[c] || dcu_can_is_bus_off_fast(c)))
            bus_fault = true;
    if (!s.boot || s.faults || bus_fault || dcu_tx_inhibited() || state_.board_fault || startup_.current_state() == DCU_GATEWAY_FAULT ||
        grant_.serial == UINT32_MAX) {
        s.reason = GrantReason::Protection;
    } else if (grant_.enable_members && (grant_.enable_failed || !state_.operational ||
               !grant_.heartbeat_seen || dcu_time_now_ms() - grant_.heartbeat_ms >= state_.config.max_command_lease_ms)) {
        s.reason = GrantReason::Protection;
    } else if ((s.online | grant_.enable_members) != grant_.members) {
        s.reason = GrantReason::Offline;
    } else {
        s.state = GrantState::Pending;
        s.reason = GrantReason::None;
        grant_.since_ms = dcu_time_now_ms();
        grant_.probing_start = grant_.enable_members != 0;
        grant_.enable_start_ms = grant_.since_ms;
        dcu_motor_probe_tick(false);
    }
    return true;
}

bool GatewayApplication::probe_reply(unsigned a, const dcu_can_frame_t &frame, const dcu_can_rx_stamp_t &stamp)
{
    auto &p = probes_[a];
    const uint32_t delta = stamp.eof.tick - p.eof_tick;
    if (!p.awaiting || !p.completed || !stamp.eof.valid || !delta || delta >= 0x80000000U ||
        stamp.observed_ms - p.sent_ms >= reply_ms) return false;
    const uint32_t bit = 1U << a;
    if ((grant_.enable_sent & ~grant_.enable_ack) & bit) {
        if (!grant_.probing_start || !devices_[a].accept_enable_reply(frame)) return false;
        grant_.enable_ack |= bit;
        p.awaiting = false;
        ++grant_.counts.matched;
        return true;
    }
    if (!devices_[a].consume_probe(frame)) return false;
    p.awaiting = false;
    p.seen = true;
    p.seen_ms = stamp.observed_ms;
    ++grant_.counts.matched;
    return true;
}

bool GatewayApplication::handle_idle_bus_off(unsigned bus, uint32_t now)
{
    if (!(grant_.probing_buses & (1U << bus)) || state_.seen_cycle ||
        grant_.status.state == GrantState::Granted || raw_only(state_.mode) ||
        layout_.switching() || layout_.topology || state_.board_fault || state_.bus_fault[bus] ||
        dcu_tx_inhibited() || startup_.current_state() == DCU_GATEWAY_FAULT ||
        transactions_.any_busy() || any_active()) return false;
    for (auto bits = grant_.members; bits; bits &= bits - 1U)
        if (devices_[__builtin_ctz(bits)].protection_latched()) return false;

    if (grant_.status.state == GrantState::Paused) revoke_motor_grant(GrantReason::Protection);
    for (auto bits = routes_[bus].members; bits; bits &= bits - 1U) {
        auto &p = probes_[__builtin_ctz(bits)];
        p.seen = false;
        if (p.awaiting) {
            if (p.tx) dcu_can_cancel_tx(bus, p.tx);
            p.awaiting = false;
            ++grant_.counts.expired;
        }
    }
    // All devices on this bus must reply again before a grant is possible.
    if (now - grant_.recovery_ms[bus] >= 1000U && dcu_can_begin_idle_recovery(bus))
        grant_.recovery_ms[bus] = now;
    return true;
}

void GatewayApplication::service_motor_grant(uint32_t now)
{
    if (!grant_.enabled) return;
    auto &s = grant_.status;
    if ((grant_.probing_start || grant_.enable_sent) && grant_.verified != grant_.members &&
        (now - grant_.enable_start_ms >= enabled_startup_ms ||
         (!state_.seen_cycle && now - grant_.heartbeat_ms >= state_.config.max_command_lease_ms))) {
        revoke_business();
        revoke_motor_grant(GrantReason::Expired);
        return;
    }
    if (s.state == GrantState::Granted) {
        if ((!state_.seen_cycle || grant_.verified != grant_.members) && now - grant_.since_ms >= startup_ms) {
            revoke_motor_grant(GrantReason::Expired);
            revoke_business();
        }
        return;
    }
    const bool paused = s.state == GrantState::Paused;
    bool resume = false;
    if (paused) {
        motor_grant_status();
        if (s.faults || state_.board_fault || dcu_tx_inhibited() || !startup_.running()) {
            revoke_motor_grant(GrantReason::Protection);
            return;
        }
        if (now - grant_.since_ms >= online_ms) {
            revoke_motor_grant(GrantReason::Offline);
            return;
        }
        resume = grant_.pause_acknowledged && s.online == grant_.members &&
            now - state_.last_command_ms < state_.board_command.lease_ms;
    }
    const bool eligible = state_.config_ready && !state_.seen_cycle && !raw_only(state_.mode) &&
        (!grant_.quiet || now - grant_.since_ms >= reply_ms) &&
        !layout_.switching() && !layout_.topology && !state_.board_fault && !dcu_tx_inhibited() &&
        startup_.current_state() != DCU_GATEWAY_FAULT && !transactions_.any_busy();
    if (eligible) grant_.quiet = false;
    if (grant_.probing_start && (!eligible || !state_.operational || !startup_.running() ||
                                 motor_grant_status().faults || grant_.enable_failed)) {
        revoke_motor_grant(GrantReason::Protection);
        return;
    }
    const auto round = dcu_motor_probe_tick(eligible && grant_.members &&
        (grant_.probing_start || s.state == GrantState::Denied || (paused && !resume)));
    bool drained = true, healthy = eligible;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        if (!state_.channels[c].enabled) continue;
        const bool safe = !state_.bus_fault[c] && !dcu_can_is_bus_off_fast(c) &&
            dcu_can_rx_drops(c) + raw_.rx_drops(c) + state_.legacy_rx_drop[c] == state_.rx_fault_origin[c];
        healthy &= safe;
        if (!safe && grant_.probing_start) {
            revoke_motor_grant(GrantReason::Protection);
            return;
        }
        for (unsigned j = 0; j < bus_device_count_[c]; ++j) {
            auto &p = probes_[devices_on_bus_[c][j]];
            if (p.awaiting && now - p.sent_ms >= reply_ms) {
                ++grant_.counts.expired;
                if (grant_.probing_start) {
                    revoke_motor_grant(GrantReason::Offline);
                    return;
                }
                if (p.tx) dcu_can_cancel_tx(c, p.tx);
                p.awaiting = p.seen = false;
            }
            drained &= !p.awaiting && !p.tx && (!p.seen || now - p.sent_ms >= reply_ms);
        }
        // With every node powered down MCAN may retry until we cancel. Do not
        // overlap probes and make an idle bus look like a stalled control queue.
        const bool tx_pending = dcu_can_pending(c, DCU_CAN_DEVICE_ANY);
        drained &= !tx_pending;
        if (!round || !safe || tx_pending || !bus_device_count_[c]) continue;
        const unsigned j = (round - 1) % bus_device_count_[c];
        const unsigned a = devices_on_bus_[c][j];
        auto &device = devices_[a];
        auto &p = probes_[a];
        const auto action = probe_action(1U << a, grant_.enable_members, grant_.enable_sent,
                                         grant_.enable_ack, grant_.probing_start);
        if (action == ProbeAction::Wait) continue;
        if (p.tx || p.awaiting || device.active() || device.protection_latched() ||
            !(timestamped_motors_ & (1U << a)) || device.poll_can_alias_control_reply() ||
            !device.allow_idle_probe(now)) continue;
        if (action == ProbeAction::Enable) {
            p.tx = device.request_enable(j);
        } else {
            motor::Command zero{};
            zero.mode = motor::ControlMode::Impedance;
            zero.control_bits = motor::Arm | motor::StartMotion;
            dcu_can_frame_t frame{};
            if (!device.preview_control(zero, frame)) continue;
            frame.flags = state_.channels[c].frame_format ? DCU_CAN_FLAG_FD | DCU_CAN_FLAG_BRS : 0;
            p.tx = dcu_can_submit(c, j, &frame);
            if (p.tx) device.probe_submitted();
        }
        if (!p.tx) {
            if (grant_.probing_start) {
                revoke_motor_grant(GrantReason::Busy);
                return;
            }
            continue;
        }
        grant_.probing_buses |= 1U << c;
        ++grant_.counts.submitted;
        if (action == ProbeAction::Enable) grant_.enable_sent |= 1U << a;
        p.sent_ms = now;
        p.awaiting = true;
        p.completed = false;
    }
    if (paused) {
        if (resume && drained && healthy && motor_grant_status().online == grant_.members) {
            state_.last_cycle = grant_.pause_sequence;
            state_.seen_cycle = true;
            grant_.probing_buses = 0;
            grant_.since_ms = now;
            s.reason = GrantReason::None;
            s.state = GrantState::Granted; // Same session; verified remains empty.
        }
        return;
    }
    if (s.state != GrantState::Pending) return;
    motor_grant_status();
    if (!healthy || s.faults) revoke_motor_grant(GrantReason::Protection);
    else if (grant_.probing_start) {
        if (grant_.enable_ack == grant_.enable_members && s.online == grant_.members) {
            grant_.probing_start = false;
            grant_.since_ms = now;
            dcu_motor_probe_tick(false);
        }
    } else if (s.online != grant_.members) revoke_motor_grant(GrantReason::Offline);
    else if (now - grant_.since_ms >= drain_ms) revoke_motor_grant(GrantReason::Busy);
    else if (drained) {
        grant_.probing_buses = 0;
        s.session = ++grant_.serial;
        s.state = GrantState::Granted;
        grant_.since_ms = now;
    }
}
}
