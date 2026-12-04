#include "irq_cycle_profile.h"
#include "detail/gateway_application_impl.hpp"
#include "can/detail/raw_can_submit.hpp"
#include "can/cfg/gateway_schedule_policy.hpp"
#include "motor_driver_binding.hpp"
#include "motor_protocol.h"
#include "can_transport.h"
#include "realtime_port.h"

#include "motor_limits.hpp"

namespace dcu::app::gateway_application::detail {
namespace policy = dcu::app::config::gateway_schedule;
using motor::RESULT_IO;
using motor::RESULT_STATE;

namespace {
#if defined(CONFIG_CAN_BATCH_SAMPLE)
struct BatchSample {
    uint32_t sequence, preview, deadline_us, queued_us, tx_eof_us, rx_eof_us, matched_us, encoded_us;
    uint32_t irq_us, enqueued_us, wake_us, dequeue_us, dequeued_us, decode_us, decoded_us;
    uint32_t collect_us, can_irq_us;

    void begin(uint32_t seq, bool prepacked, uint32_t deadline) volatile {
        sequence = seq;
        preview = prepacked;
        deadline_us = deadline;
        queued_us = tx_eof_us = 0;
        rx_eof_us = matched_us = 0;
        irq_us = enqueued_us = wake_us = dequeue_us = dequeued_us = decode_us = decoded_us = 0;
        collect_us = can_irq_us = 0;
    }
    void match(uint32_t eof_us) volatile {
        rx_eof_us = eof_us;
        matched_us = dcu_time_now_us();
    }
};
// Task-only diagnostic rows. Like the pipeline, DLM has no dirty D-cache lines at halt.
volatile BatchSample s_batch_sample[DCU_MOTOR_DEVICE_CAPACITY] __attribute__((section(".fast_ram.bss")));
static volatile uint32_t batch_return_us __attribute__((section(".fast_ram.bss")));
static volatile uint32_t owners_bound_us __attribute__((section(".fast_ram.bss")));
static uint32_t collect_begin_us;
#define DCU_BATCH_SAMPLE(device, observation) (s_batch_sample[(device)].observation)
uint32_t sample_encoded_time(dcu_batch_clock_t &clock, bool first)
{
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    const uint32_t begin = dcu_profile_cycle();
#endif
    const uint32_t stamp = dcu_batch_sample_us(&clock, first);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    const uint32_t elapsed = dcu_profile_cycle() - begin;
    dcu_profile_preview_time(elapsed, first || clock.direct_only, clock.span_ticks);
#endif
    return stamp;
}
#else
#define DCU_BATCH_SAMPLE(device, observation) ((void)0)
#endif

bool newer(uint32_t a, uint32_t b)
{
    uint32_t d = a - b;
    return d && d < 0x80000000u;
}

uint8_t initial_pure_raw_limit(unsigned bus, const ChannelConfiguration &channel)
{
    // The mixed PDO tail is not a grant to use the unrestricted pure-Raw layouts.
    return static_cast<int>(bus) == dcu_profile_pdo::sideband_bus ? 0 : channel.raw_rate_limit;
}

motor::MotorConfiguration motor_configuration(const dcu_motor_device_profile_t &device)
{
    motor::MotorConfiguration motor{};
    motor.route = {device.can_id, device.position_min_urad, device.position_max_urad,
                   device.velocity_limit_urad_s, device.torque_limit_mNm, device.current_limit_dA};
    motor.encos = device.encos;
    motor.model_profile_id = device.model_profile_id;
    motor.power_query_period_ms = device.power_query_period_ms;
    motor.bus = device.bus;
    motor.status_poll_period_ms = device.status_poll_period_ms;
    motor.status_reply_timeout_ms = device.status_reply_timeout_ms;
    motor.protocol = device.protocol;
    motor.neutral_mit_only = device.neutral_mit_only;
    motor.motion_parameters_pending = device.motion_parameters_pending;
    motor.bjcx_mit_revision = device.bjcx_mit_revision;
    motor.type = device.type;
    return motor;
}

}

unsigned GatewayApplication::frame_us(unsigned c, unsigned bytes) const
{
    return dcu::app::BusScheduler::frame_cost(state_.channels[c].frame_format != 0, bytes);
}
ControlSet GatewayApplication::controls_on_bus(unsigned c) const
{
    dcu::app::ControlSet controls{};
    controls.period_us = state_.channel_command[c].period_us;
    for (unsigned slot = 0; slot < bus_device_count_[c]; ++slot) {
        const unsigned a = devices_on_bus_[c][slot];
        auto &device = devices_[a];
        if (!device.active()) continue;
        // A timestamped MIT request belongs to its accepted PDO, never to the background resend loop.
        if ((cyclic_.required & (1U << a)) || device.requires_pdo_window())
            continue;
        controls.active_mask |= 1u << slot;
        if (!device.control_sent()) controls.first_send_mask |= 1u << slot;
    }
    return controls;
}
bool GatewayApplication::any_active() const
{
    for (unsigned a = 0; a < device_count_; a++)
        if (devices_[a].active())
            return true;
    return false;
}
bool GatewayApplication::channel_active(unsigned c) const
{
    for (unsigned j = 0; j < bus_device_count_[c]; ++j)
        if (devices_[devices_on_bus_[c][j]].active())
            return true;
    return false;
}
bool GatewayApplication::command_permitted(uint32_t now) const
{
    return startup_.running() && state_.config_ready && state_.operational && state_.pdo_session == PDO_CYCLIC && state_.seen_cycle &&
        (state_.board_command.control_bits & 1) && !(state_.board_command.control_bits & 2) &&
        now - state_.last_command_ms < state_.board_command.lease_ms;
}
void GatewayApplication::stop_all(uint16_t fault)
{
    preview_.mask = 0;
    cyclic_.required = cyclic_.submitted = cyclic_.matched = cyclic_.enabling = 0;
    cyclic_.image_valid = false;
    cyclic_.buses = 0;
    stop_neutral_run(fault != 0);
    for (unsigned a = 0; a < device_count_; a++)
        devices_[a].stop(fault);
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; c++) {
        dcu_can_cancel(c);
    }
    state_.pdo_session = dcu_session_next(state_.pdo_session, PDO_REVOKE_SESSION, false);
}

void GatewayApplication::stop_neutral_run(bool fault)
{
    if (!neutral_run_.active) return;
    for (unsigned a = 0; a < device_count_; ++a) {
        if (!(neutral_run_.active & (1U << a))) continue;
        transactions_.cancel_neutral(neutral_run_.bus, a);
        devices_[a].abort_neutral_mit(fault ? 6 : 0);
    }
    neutral_run_.closed |= neutral_run_.active; // Reconnect does not grant another run.
    neutral_run_.active = neutral_run_.awaiting = 0;
    if (fault) state_.board_fault |= 32U;
}

void GatewayApplication::set_neutral_window(uint32_t period_ns, uint32_t cutoff_us)
{
    neutral_run_.period_ns = period_ns;
    neutral_run_.cutoff_us = cutoff_us;
}

void GatewayApplication::set_cyclic_feedback_window(uint32_t period_us, uint32_t deadline_us)
{
    for (auto &device_mask : cyclic_.queued) device_mask = 0;
    for (auto &device_mask : cyclic_.prepacked) device_mask = 0;
    cyclic_.period_us = period_us;
    cyclic_.deadline_us = deadline_us;
    cyclic_.required = cyclic_.submitted = cyclic_.matched = cyclic_.enabling = 0;
    cyclic_.active = cyclic_.online = cyclic_.faults = cyclic_.ambiguous = 0;
    cyclic_.image_valid = true;
    cyclic_.buses = 0;
}

void GatewayApplication::preview_control(unsigned device, const motor::Command &command)
{
    // Stage directly in task-owned memory, but never overwrite an unsent batch.
    if (device < device_count_ && (timestamped_motors_ & (1U << device)) && !cyclic_.queued[devices_[device].bus()] &&
        devices_[device].supports_preview() && command.mode == motor::ControlMode::Impedance &&
        (command.control_bits & (motor::Arm | motor::StartMotion | motor::Stop)) ==
            (motor::Arm | motor::StartMotion) &&
        devices_[device].preview_control(command, cyclic_.frames[device])) {
        preview_.controls[device].destination = &cyclic_.frames[device];
        preview_.controls[device].command = command;
        preview_.controls[device].counter = devices_[device].preview_counter();
        const unsigned bus = devices_[device].bus();
        preview_.fd[device] = state_.channels[bus].frame_format != 0;
        const unsigned bytes = dcu_can_dlc_to_bytes(cyclic_.frames[device].dlc, preview_.fd[device]);
        preview_.wire_cost[device] = frame_us(bus, bytes) + frame_us(bus, devices_[device].reply_bytes());
#if defined(CONFIG_CAN_BATCH_SAMPLE)
        preview_.encoded_us[device] = sample_encoded_time(preview_.clock, !preview_.mask);
#endif
        preview_.mask |= 1U << device;
    }
}

void GatewayApplication::preload_preview(unsigned bus, uint32_t image_sequence)
{
    if (bus >= DCU_DEVICE_CAN_BUS_COUNT) return;
    for (unsigned index = 0; index < bus_device_count_[bus]; ++index) {
        unsigned device = devices_on_bus_[bus][index];
        if (!(preview_.mask & (1U << device))) continue;
        auto &frame = cyclic_.frames[device];
        frame.flags = state_.channels[bus].frame_format ? DCU_CAN_FLAG_FD | DCU_CAN_FLAG_BRS : 0;
        const dcu_can_batch_item_t head{index, &frame};
        dcu_can_preload_head(bus, &head, preview_.sequence, image_sequence);
        break;
    }
}

DCU_FAST_CODE bool GatewayApplication::withdraw_missing_feedback(uint32_t missing, Publication &snapshot)
{
    if (!missing || missing != cyclic_feedback_missing() || cyclic_.submitted != cyclic_.required ||
        !cyclic_.image_valid || cyclic_.ambiguous ||
        !grant_.enabled || !grant_matches(state_.board_command) || state_.board_fault ||
        dcu_tx_inhibited() || !startup_.running()) return false;
    for (auto bits = grant_.members; bits; bits &= bits - 1U)
        if (devices_[__builtin_ctz(bits)].faulted()) return false;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c)
        if (state_.channels[c].enabled && (state_.bus_fault[c] || dcu_can_is_bus_off_fast(c) ||
            dcu_can_rx_drops(c) + raw_.rx_drops(c) + state_.legacy_rx_drop[c] != state_.rx_fault_origin[c]))
            return false;
    // Close both control gates and cancel queued TX before committing SM3.
    // The same worker finishes teardown before processing another command.
    grant_.pause_sequence = state_.last_cycle;
    state_.seen_cycle = false;
    state_.last_cycle = 0;
    if (grant_.verified == grant_.members) {
        grant_.status.state = GrantState::Paused;
        grant_.status.reason = GrantReason::Offline;
        grant_.verified = 0;
        grant_.pause_acknowledged = false;
        for (auto &probe : probes_) probe.seen = false;
    } else {
        // An incomplete first zero-MIT proof cannot renew the pause window.
        revoke_motor_grant(GrantReason::Offline);
    }
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c)
        if (state_.channels[c].enabled) dcu_can_cancel(c);
    snapshot.online_devices = snapshot.fault_devices = 0;
    prepare_header(snapshot, dcu_time_now_ms(), 0);
    return true;
}

void GatewayApplication::finish_feedback_withdrawal()
{
    revoke_business();
    grant_.quiet = true;
    grant_.since_ms = dcu_time_now_ms();
}

void GatewayApplication::fault_cyclic_feedback(uint32_t missing)
{
    for (unsigned a = 0; a < device_count_; ++a) {
        if (cyclic_.required & (1U << a)) devices_[a].acknowledge_publication();
        if (missing & (1U << a)) devices_[a].stop(4); // Existing per-axis feedback timeout.
    }
}

bool GatewayApplication::neutral_window_open(uint32_t now_us) const
{
    return neutral_run_.period_ns == policy::neutral_mit_period_us * 1000U &&
           static_cast<int32_t>(neutral_run_.cutoff_us - now_us) > 0;
}

void GatewayApplication::service_neutral_run(unsigned bus, uint32_t now, bool drained)
{
    if (!neutral_run_.active || neutral_run_.bus != bus) return;
    if (!drained || dcu_can_bus_state(bus) != DCU_CAN_BUS_ERROR_ACTIVE || dcu_can_rx_drops(bus)) {
        stop_neutral_run(true);
        return;
    }
    for (unsigned slot = 0; slot < bus_device_count_[bus]; ++slot) {
        const unsigned a = devices_on_bus_[bus][slot];
        const uint32_t bit = 1U << a;
        if (!(neutral_run_.active & bit)) continue;
        if ((neutral_run_.awaiting & bit) && !transactions_.neutral_pending(bus, a)) {
            stop_neutral_run(true);
            return;
        }
        if (!devices_[a].neutral_mit_requested()) continue;
        const uint32_t submit_us = dcu_time_now_us();
        if (!command_permitted(now) || !neutral_window_open(submit_us) ||
            neutral_run_.cutoff_us - submit_us < policy::neutral_mit_reply_us ||
            (neutral_run_.awaiting & bit) || neutral_run_.submitted[a] >= neutral_run_.limit[a]) {
            stop_neutral_run(true);
            return;
        }
        if (!dcu_can_tx_serial_ready(bus)) continue;
        if (!transactions_.submit_neutral(bus, a, devices_[a], schedule_[bus], now, submit_us,
                                          static_cast<uint8_t>(neutral_run_.submitted[a]), true)) {
            stop_neutral_run(true);
            return;
        }
        ++neutral_run_.submitted[a];
        neutral_run_.awaiting |= bit;
        neutral_run_.sent_this_cycle |= bit;
    }
}

bool GatewayApplication::boot_startup(const dcu_gateway_profile_t &profile, uint64_t boot_id)
{
    return state_.config_ready && startup_.boot(profile, boot_id, dcu_time_now_ms());
}

profile_update::Policy GatewayApplication::profile_policy() const
{
    return {state_.config.max_command_lease_ms, state_.config.feedback_timeout_ms, startup_.readiness_ttl_ms()};
}

bool GatewayApplication::apply_profile_policy(uint32_t profile, uint32_t base, uint32_t revision,
                                               const profile_update::Policy &policy)
{
    if (!state_.config_ready || layout_.topology || !preop_access_allowed() || !profile_update::valid(policy) ||
        !startup_.apply_policy(profile, base, revision, policy.readiness_ttl_ms, dcu_time_now_ms()))
        return false;
    revoke_business();
    layout_fault();
    state_.config = {policy.max_command_lease_ms, policy.feedback_timeout_ms};
    return true;
}

void GatewayApplication::revoke_business()
{
    stop_all(0);
    if (grant_.enabled && (state_.seen_cycle || grant_.enable_sent || grant_.probing_start))
        revoke_motor_grant(GrantReason::Expired);
    transactions_.reset_session(RESULT_STATE);
    raw_.reset_session();
    state_.owner = OWNER_NONE;
    state_.seen_cycle = false;
    state_.board_command = {};
    state_.last_cycle = 0;
    for (unsigned i = 0; i < device_count_; ++i) devices_[i].reset_session();
}

DCU_FAST_CODE void GatewayApplication::step_startup(uint32_t now)
{
    if (startup_.running() && state_.seen_cycle &&
        now - state_.last_command_ms >= state_.board_command.lease_ms) {
        layout_fault();
        startup_.invalidate(DCU_GATEWAY_REASON_MASTER_TIMEOUT, now);
        state_.board_fault |= 4;
    }
    dcu_profile_path(PATH_LEASE);
    bool healthy = true;
    // In bridge mode a CAN fault is handled by that controller, not by the EtherCAT session.
    if (state_.mode != OperatingMode::SingleFd) {
        for (unsigned bus = 0; bus < DCU_DEVICE_CAN_BUS_COUNT; ++bus)
            if (state_.channels[bus].enabled && dcu_can_bus_state(bus) >= DCU_CAN_BUS_OFF &&
                !handle_idle_bus_off(bus, now))
                healthy = false;
    }
    dcu_profile_path(PATH_HEALTH);
    const auto before = startup_.current_state();
    if (state_.operational && layout_.running && before != DCU_GATEWAY_RUNNING) layout_fault();
    if (before == DCU_GATEWAY_HOLD && healthy) revoke_business();
    // A neutral-only profile gates local transport, not readiness to move.
    startup_.step(now, raw_only(state_.mode) ? 0 : readiness_devices_, healthy);
    dcu_profile_path(PATH_STEP);
    if (state_.operational && startup_.resume()) state_.owner = OWNER_PDO;
    const auto after = startup_.current_state();
    if (state_.operational && (layout_.phase == PDO_ACTIVE || layout_.switching()) &&
        (after == DCU_GATEWAY_FAULT || after == DCU_GATEWAY_HOLD ||
         (before == DCU_GATEWAY_RUNNING && after != before)))
        layout_fault();
    layout_.running = state_.operational && after == DCU_GATEWAY_RUNNING;
    if ((state_.owner != OWNER_NONE && after != DCU_GATEWAY_RUNNING) ||
        (before != after && (after == DCU_GATEWAY_HOLD || after == DCU_GATEWAY_FAULT)))
        revoke_business();
}

void GatewayApplication::operational(bool op)
{
    if (!op && state_.operational) {
        revoke_motor_grant(GrantReason::Expired);
        if (observer_) observer_->stop();
        layout_.motor_owner = 0;
        // 计划内退 OP 不取消协商；其他退站视为旧透传会话终结。
        layout_fault(PDO_LEAVE_OP);
        raw_.discard_frames();
        startup_.invalidate(DCU_GATEWAY_REASON_MASTER_TIMEOUT, dcu_time_now_ms());
    } else if (op && !state_.operational) {
        grant_.enable_failed = grant_.heartbeat_seen = false;
        layout_.running = false;
        layout_.started = true;
        const auto next = next_layout(PDO_ENTER_OP);
        if (next == PDO_ACTIVE) {
            startup_.tick();
            layout_.baseline = raw_drops();
            if (observer_ && state_.mode == OperatingMode::MotorWithRaw && raw_channel(observer_->bus))
                observer_->start(dcu_time_now_ms());
        }
        if (next != PDO_REFUSED) layout_.phase = next;
    }
    state_.operational = op;
    if (!op) revoke_business();
}
void GatewayApplication::cycle_fault()
{
    revoke_motor_grant(GrantReason::Protection);
    layout_fault();
    startup_.invalidate(DCU_GATEWAY_REASON_PROTOCOL_MISMATCH, dcu_time_now_ms());
    operational(false);
    /* Keep the existing invalid-PDO bit understood by the master's 0xfc mask.
     * Detailed cycle causes remain in cycle_diagnostics. */
    state_.board_fault |= 64U;
}
void GatewayApplication::check_timeouts(uint32_t now)
{
    if (!state_.operational) return;
    if (state_.seen_cycle && uint32_t(now - state_.last_command_ms) >= state_.board_command.lease_ms) {
        layout_fault();
        state_.board_fault |= 4;
        stop_all(3);
    }
    if (raw_only(state_.mode)) return;
    for (unsigned i = 0; i < device_count_; ++i)
        devices_[i].check_timeouts(now, state_.config.feedback_timeout_ms);
}
DCU_FAST_CODE bool GatewayApplication::accept_candidate(const CycleCommand &candidate, uint32_t now, ProcessResult &result)
{
    const bool online = state_.operational && startup_.running();
    if (state_.mode == OperatingMode::SingleFd) {
        const auto &batch = candidate.raw[0];
        const auto next = dcu_session_next(state_.pdo_session,
            batch.sequence && !batch.count ? PDO_EMPTY_FD_BASELINE : PDO_OTHER_FRAME, online);
        if (next == PDO_FRAME_REFUSED || layout_.phase != PDO_ACTIVE ||
            batch.kind != RawCanBatch::Kind::SingleFd || !batch.valid || batch.count > batch.capacity() ||
            (state_.seen_cycle && (!newer(batch.sequence, state_.last_cycle) ||
             now - state_.last_command_ms >= state_.config.max_command_lease_ms))) return false;
        state_.pdo_session = next;
        state_.seen_cycle = true;
        state_.last_cycle = batch.sequence;
        state_.last_command_ms = now;
        state_.board_command.lease_ms = state_.config.max_command_lease_ms;
        return true;
    }
    const auto &b = candidate.board;
    const bool stop = !(b.control_bits & 1) || (b.control_bits & 2);
    const bool granted_mode = grant_.enabled && !raw_only(state_.mode);
    if (granted_mode) {
        if (grant_.status.state == GrantState::Paused) {
            if (stop) {
                revoke_motor_grant(GrantReason::Expired);
                stop_all(0);
                state_.last_cycle = b.sequence;
                state_.board_command = b;
                state_.last_command_ms = now;
                state_.seen_cycle = true;
            } else if (online && b.pause_ack && b.layout_valid && !candidate.active_devices &&
                       !candidate.arm_requested && b.lease_ms &&
                       b.lease_ms <= state_.config.max_command_lease_ms &&
                       b.grant == grant_.status.session && b.boot_low == uint32_t(grant_.status.boot) &&
                       b.boot_high == uint32_t(grant_.status.boot >> 32) && newer(b.sequence, grant_.pause_sequence)) {
                grant_.pause_acknowledged = true;
                grant_.pause_sequence = b.sequence;
                state_.board_command = b;
                state_.last_command_ms = now;
            }
            return false; // Never route motion or sideband while paused.
        }
        // A transport-only heartbeat must never arm devices, route raw data or cancel probes.
        if (online && !b.grant && !b.boot_low && !b.boot_high && b.layout_valid &&
            !b.enabled_channels && !b.enabled_devices && !b.unmapped_device_requested &&
            b.lease_ms && b.lease_ms <= state_.config.max_command_lease_ms &&
            (b.control_bits == 1 || b.control_bits == 2)) {
            if (stop) {
                revoke_business();
                revoke_motor_grant(GrantReason::Expired);
                state_.seen_cycle = true;
                state_.board_command = b;
                state_.last_command_ms = now;
            } else if (state_.seen_cycle) return false;
            else if (b.sequence && (!grant_.heartbeat_seen || newer(b.sequence, state_.last_cycle))) {
                grant_.heartbeat_seen = true;
                grant_.heartbeat_ms = now;
            } else return false;
            state_.last_cycle = b.sequence;
            return false;
        }
        if (!online || !grant_matches(b)) {
            if (stop && state_.seen_cycle) stop_all(0);
            return false;
        }
        if (!stop && grant_.verified != grant_.members && b.enabled_devices) {
            if (b.enabled_devices != grant_.members || candidate.cyclic_mit_requested != grant_.members)
                return false;
            for (auto bits = grant_.members; bits; bits &= bits - 1U)
                if (!motor::is_zero_mit(candidate.devices[__builtin_ctz(bits)])) return false;
        }
    }
    auto event = stop && (b.enabled_devices || b.unmapped_device_requested) ? PDO_STOP_WITH_TARGETS : PDO_OTHER_FRAME;
    if (state_.pdo_session == PDO_WAIT_BASELINE && b.layout_valid && b.sequence && b.lease_ms &&
        b.lease_ms <= state_.config.max_command_lease_ms && !(b.control_bits & ~6u) &&
        !b.enabled_channels && !b.enabled_devices && !b.unmapped_device_requested)
        event = PDO_ZERO_ENABLE_BASELINE;
    const auto next_session = granted_mode ? PDO_CYCLIC : dcu_session_next(state_.pdo_session, event, online);
    if (next_session == PDO_FRAME_REFUSED) return false;
    /* Stop intent always wins, including duplicate sequence or malformed targets. */
    const bool next_cycle = state_.seen_cycle && b.sequence == state_.last_cycle + 1U;
    if (stop)
        stop_all(0);
    if (neutral_run_.active && (!next_cycle || neutral_feedback_pending())) {
        stop_neutral_run(true);
        return false;
    }
    unsigned enabled_channels = 0;
    uint32_t requested_routes = 0;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        if (state_.channels[c].enabled) enabled_channels |= 1u << c;
        if ((b.enabled_channels & (1U << c)) && (candidate.channels[c].control_bits & 3U) == 1U)
            requested_routes |= routes_[c].members;
    }
    const uint32_t requested_devices = requested_routes & b.enabled_devices & candidate.active_devices;
    if (granted_mode && !stop && grant_.verified != grant_.members && b.enabled_devices &&
        (requested_devices != grant_.members || candidate.arm_requested != grant_.members ||
         b.unmapped_device_requested)) return false;
    if (state_.mode != OperatingMode::Raw) {
        const uint32_t inventory = static_cast<uint32_t>((uint64_t{1} << device_count_) - 1U);
        for (uint32_t stopped = inventory & ~(requested_devices & candidate.arm_requested);
             stopped; stopped &= stopped - 1U) {
            const unsigned a = __builtin_ctz(stopped);
            devices_[a].stop(0);
            if (neutral_run_.active & (1U << a)) stop_neutral_run(true);
        }
    }
    if (!b.layout_valid || (b.control_bits & ~7u) || (b.enabled_channels & ~enabled_channels) || !b.lease_ms || b.lease_ms > state_.config.max_command_lease_ms) {
        state_.board_fault |= 64;
        stop_all(9);
        return false;
    }
    if (!state_.operational || (state_.seen_cycle && !newer(b.sequence, state_.last_cycle)))
        return false;
    state_.pdo_session = next_session;
    if (granted_mode) state_.owner = OWNER_PDO;
    if ((b.control_bits & 4) && !(state_.board_command.control_bits & 4) && stop) {
        state_.board_fault = 0;
        for (auto &fault : state_.bus_fault) fault = 0;
    }
    state_.last_cycle = b.sequence;
    state_.seen_cycle = true;
    state_.last_command_ms = now;
    state_.board_command = b;
    if (state_.mode == OperatingMode::Raw || stop) {
        return true;
    }
    neutral_run_.sent_this_cycle = 0;
    dcu_profile_path(PATH_SESSION);
#if defined(CONFIG_CAN_BATCH_SAMPLE)
    dcu_batch_clock_t encode_clock{};
    bool first_encode = true;
#endif
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; c++) {
        const auto &ch = candidate.channels[c];
        state_.channel_command[c] = ch;
        bool valid = !(ch.control_bits & ~3u) && ch.active_mask_valid && ch.period_us >= 1000u && ch.period_us <= 10000u && ch.period_us % 1000u == 0 && ch.expected_role == state_.channels[c].role;
        for (unsigned j = 0; j < bus_device_count_[c]; ++j) {
            const unsigned a = devices_on_bus_[c][j];
            const auto &cmd = candidate.devices[a];
            const uint32_t bit = 1U << a;
            const bool permit = valid && (requested_devices & bit);
            if (devices_[a].neutral_mit_only()) {
                if (neutral_run_.closed & bit) continue;
                const bool allowed = next_cycle && state_.owner == OWNER_PDO && permit && !b.unmapped_device_requested &&
                    ch.period_us == policy::neutral_mit_period_us && neutral_window_open(dcu_time_now_us());
                const bool accepted = devices_[a].accept_neutral_mit(cmd, allowed, neutral_run_.active & bit);
                if (accepted && devices_[a].neutral_mit_requested())
                    neutral_run_.active |= bit;
                else if (neutral_run_.active & bit)
                    stop_neutral_run(true);
                continue;
            }
            if (!valid) {
                devices_[a].stop(7);
                continue;
            }
            if (state_.owner == OWNER_PDO) {
                if (permit && devices_[a].requires_pdo_window() && (cmd.control_bits & motor::StartMotion) &&
                    (!(timestamped_motors_ & (1U << a)) || cyclic_.period_us != ch.period_us)) {
                    devices_[a].stop(7);
                    continue;
                }
                if (!raw_only(state_.mode) && permit && cyclic_.period_us == ch.period_us &&
                    (timestamped_motors_ & candidate.cyclic_mit_requested & bit)) {
                    cyclic_.required |= bit;
                    cyclic_.buses |= 1U << c;
                    cyclic_.tx_eof[a] = {};
                }
                auto &device = devices_[a];
                auto *wire = (cyclic_.required & (1U << a)) ? &cyclic_.frames[a] : nullptr;
                const auto *preview = wire && preview_.sequence == b.sequence && (preview_.mask & (1U << a))
                    ? &preview_.controls[a] : nullptr;
                bool prepacked = false;
                const bool accepted = device.accept(cmd, permit, now, wire, preview, prepacked, ch.period_us / 1000);
                const bool active = device.active();
                if (wire && accepted && active) {
                    DCU_BATCH_SAMPLE(a, begin(b.sequence, prepacked, cyclic_.deadline_us));
                    wire->flags = state_.channels[c].frame_format ? DCU_CAN_FLAG_FD | DCU_CAN_FLAG_BRS : 0;
#if defined(CONFIG_CAN_BATCH_SAMPLE)
                    DCU_BATCH_SAMPLE(a, encoded_us = prepacked ? preview_.encoded_us[a] :
                                     dcu_batch_sample_us(&encode_clock, first_encode));
                    if (!prepacked) first_encode = false;
#endif
                    cyclic_.queued[c] |= 1U << j;
                    if (prepacked) cyclic_.prepacked[c] |= 1U << j;
                }
                if (accepted && active) result.mirrored_devices |= 1u << a;
            }
        }
    }
    return true;
}
void GatewayApplication::bind_device_route(unsigned device, unsigned bus, uint16_t id)
{
    transactions_.bind_slot(device, bus_device_count_[bus]);
    devices_on_bus_[bus][bus_device_count_[bus]++] = device;
    routes_[bus].bind(device, id);
}

bool GatewayApplication::initialize(const Configuration &configuration, const CyclicCanObserver *observer)
{
    if (observer && (observer->bus >= DCU_DEVICE_CAN_BUS_COUNT || !configuration.channels[observer->bus].enabled ||
                     !observer->start || !observer->stop || !observer->receive || !observer->channel_status)) return false;
    const auto *b = &configuration.board;
    if (state_.config_ready || b->max_command_lease_ms < 2 || b->max_command_lease_ms > 10 ||
        b->feedback_timeout_ms < 5 || b->feedback_timeout_ms > 20)
        return false;
    if (configuration.device_count > DCU_MOTOR_DEVICE_CAPACITY ||
        (configuration.device_count && !configuration.devices))
        return false;
    for (const auto &channel : configuration.channels) {
        if (channel.role > 3 || channel.frame_format > 1 || channel.raw_rate_limit > 8 ||
            (!channel.enabled && channel.role))
            return false;
    }
    unsigned neutral_bus = DCU_DEVICE_CAN_BUS_COUNT;
    uint8_t counts[DCU_DEVICE_CAN_BUS_COUNT]{};
    for (unsigned a = 0; a < configuration.device_count; ++a) {
        const auto &device = configuration.devices[a];
        const unsigned bus = device.bus;
        if (bus >= DCU_DEVICE_CAN_BUS_COUNT || ++counts[bus] > DCU_MOTOR_DEVICES_PER_BUS)
            return false;
        if (device.neutral_mit_only) {
            const auto *applied = dcu_can_channel_config(bus);
            if ((neutral_bus != DCU_DEVICE_CAN_BUS_COUNT && bus != neutral_bus) || !applied || !applied->timestamp_eof ||
                device.neutral_mit_frame_limit < 2 || device.neutral_mit_frame_limit > DCU_NEUTRAL_MIT_MAX_FRAMES)
                return false;
            neutral_bus = bus;
        } else if (device.neutral_mit_frame_limit)
            return false;
        const auto &channel = configuration.channels[bus];
        if (!channel.enabled || !(channel.role & 1) ||
            !motor::validate_motor_configuration(motor_configuration(device), channel.frame_format))
            return false;
        for (unsigned previous = 0; previous < a; ++previous)
            if (configuration.devices[previous].bus == bus &&
                configuration.devices[previous].can_id == device.can_id)
                return false;
    }
    neutral_run_.bus = neutral_bus;
    readiness_devices_ = 0;
    state_.last_process_us = UINT32_MAX;
    state_.config = *b;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        state_.channels[c] = catalogue_channels_[c] = configuration.channels[c];
        layout_.limits[c] = initial_pure_raw_limit(c, configuration.channels[c]);
        schedule_[c].reset_budget(dcu_time_now_ms());
    }
    for (unsigned a = 0; a < configuration.device_count; ++a) {
        const auto &device = configuration.devices[a];
        if (!devices_[a].bind(a, motor_configuration(device), state_.channels[device.bus].frame_format)) {
            stop_all(1);
            for (unsigned i = 0; i < device_count_; ++i) devices_[i].disable();
            device_count_ = 0;
            for (auto &count : bus_device_count_) count = 0;
            for (auto &route : routes_) route = {};
            return false;
        }
        bind_device_route(a, device.bus, device.can_id);
        const auto *channel = dcu_can_channel_config(device.bus);
        if (devices_[a].cyclic_impedance() && channel && channel->timestamp_eof)
            timestamped_motors_ |= 1U << a;
        if (device.neutral_mit_only) neutral_run_.limit[a] = device.neutral_mit_frame_limit;
        else if (!devices_[a].requires_pdo_window()) readiness_devices_ |= 1U << a;
        ++device_count_;
    }
    observer_ = observer;
    state_.config_ready = true;
    return true;
}

bool GatewayApplication::commit_topology(const dcu_production_profile_t &catalogue, uint32_t buses, uint32_t enabled)
{
    if (!layout_.topology || !layout_.switching() || device_count_ != catalogue.device_count ||
        (buses >> DCU_DEVICE_CAN_BUS_COUNT) || (enabled >> device_count_)) return false;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c)
        if ((buses & (1U << c)) && !catalogue_channels_[c].enabled) return false;
    for (unsigned a = 0; a < device_count_; ++a)
        if ((enabled & (1U << a)) && !(buses & (1U << catalogue.devices[a].bus))) return false;
    if (!finish_layout(OperatingMode::MotorWithRaw, true)) return false;
    // Only this task can submit CAN. Rebind the approved drivers before releasing it;
    // the neutral command budget/closed bits belong to the boot, not to the selection.
    readiness_devices_ = timestamped_motors_ = 0;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        auto &channel = state_.channels[c];
        channel = (buses & (1U << c)) ? catalogue_channels_[c] : ChannelConfiguration{};
        if (channel.role == 1) channel.role = 0;
        layout_.limits[c] = initial_pure_raw_limit(c, channel);
        bus_device_count_[c] = state_.query_cursor[c] = 0;
        routes_[c] = {};
        schedule_[c].reset_budget(dcu_time_now_ms());
    }
    for (unsigned a = 0; a < device_count_; ++a) {
        if (!(enabled & (1U << a))) { devices_[a].disable(); continue; }
        const auto &d = catalogue.devices[a];
        auto &channel = state_.channels[d.bus];
        channel.role = catalogue_channels_[d.bus].role;
        if (!devices_[a].bind(a, motor_configuration(d), channel.frame_format)) {
            layout_.topology = true;
            layout_fault();
            return false;
        }
        bind_device_route(a, d.bus, d.can_id);
        if (!d.neutral_mit_only && !devices_[a].requires_pdo_window()) readiness_devices_ |= 1U << a;
        if (devices_[a].cyclic_impedance() && dcu_can_channel_config(d.bus)->timestamp_eof)
            timestamped_motors_ |= 1U << a;
    }
    // A first peripheral-only selection starts without a motor session. Retain
    // lifetime counters; losses during the drain or later must still inhibit OP.
    if (!enabled && !layout_.started && !state_.peripheral_rx_baselined) {
        for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c)
            if (buses & (1U << c)) state_.rx_fault_origin[c] = layout_.topology_request_rx[c];
        state_.peripheral_rx_baselined = true;
    }
    startup_.invalidate(DCU_GATEWAY_REASON_MASTER_TIMEOUT, dcu_time_now_ms());
    return true;
}
DCU_FAST_CODE bool GatewayApplication::consume_feedback(unsigned c, const dcu_can_frame_t &frame,
                                          const dcu_can_rx_stamp_t &stamp, uint32_t now, uint32_t now_us)
{
    const auto format = transactions_.reply_format(c, frame.id, state_.channels[c].frame_format);
    constexpr uint8_t fd_brs = DCU_CAN_FLAG_FD | DCU_CAN_FLAG_BRS;
    if (frame.flags != (format ? fd_brs : 0) || !dcu_can_frame_valid(&frame)) return false;
    const auto bytes = dcu_can_dlc_to_bytes(frame.dlc, format != 0);
    if (transactions_.consume_broadcast_reply(c, frame, bytes)) return true;

    const unsigned index = routes_[c].find(frame.id);
    if (index < device_count_) {
        auto &device = devices_[index];
        if (!device.accepts_payload(bytes)) return false;
        const uint32_t bit = 1U << index;
        if (grant_.enabled && probes_[index].awaiting) return probe_reply(index, frame, stamp);
        if (cyclic_.required & bit) {
            const auto tx = cyclic_.tx_eof[index];
            const uint32_t delta = stamp.eof.tick - tx.tick;
            const bool after_tx = tx.valid && stamp.eof.valid && delta && delta < 0x80000000U;
            const uint32_t lead_us = cyclic_.deadline_us - stamp.eof.us;
            if (cyclic_.enabling & bit) {
                if (after_tx && lead_us && lead_us <= cyclic_.period_us &&
                    device.accept_control_enable_reply(frame)) {
                    cyclic_.enabling &= ~bit;
                    cyclic_.tx_eof[index] = {};
                    return true;
                }
                return transactions_.consume_reply(c, index, device, frame, bytes, stamp, now, now_us);
            }
            // A pending untagged status reply before our TX EOF is distinguishable.
            // After EOF the two replies may be reversed; neither proves which sample was ours.
            if (device.poll_can_alias_control_reply()) {
                if (after_tx || ((cyclic_.submitted & bit) && !stamp.eof.valid)) cyclic_.ambiguous |= bit;
                return transactions_.consume_reply(c, index, device, frame, bytes, stamp, now, now_us);
            }
            if (cyclic_.ambiguous & bit) return false;
            if (!after_tx && transactions_.busy(c, index))
                return transactions_.consume_reply(c, index, device, frame, bytes, stamp, now, now_us);
            if (!(cyclic_.submitted & bit) || (cyclic_.matched & bit) || !after_tx ||
                !lead_us || lead_us > cyclic_.period_us) return false;
            const auto before = device.cyclic_feedback_count();
#if defined(CONFIG_CAN_BATCH_SAMPLE)
            auto &sample = s_batch_sample[index];
            sample.irq_us = stamp.irq_us;
            sample.enqueued_us = stamp.enqueued_us;
            sample.wake_us = dcu_worker_wake_us();
            sample.dequeue_us = stamp.dequeue_us;
            sample.dequeued_us = stamp.dequeued_us;
            sample.can_irq_us = stamp.can_irq_us;
            sample.collect_us = collect_begin_us;
            sample.decode_us = dcu_time_now_us();
#endif
            dcu_profile_feedback_begin(index, c, frame.id, state_.last_cycle);
            const bool consumed = device.consume_feedback(frame, stamp.observed_ms, now);
            dcu_profile_feedback_mark(FEEDBACK_END);
            if (!consumed || !device.active() ||
                device.cyclic_feedback_count() == before) return false;
            DCU_BATCH_SAMPLE(index, decoded_us = dcu_time_now_us());
            if (!stage_device(index, now)) return false;
            cyclic_.matched |= bit;
            if (grant_.enabled) {
                grant_.verified |= bit;
                probes_[index].seen = true;
                probes_[index].seen_ms = stamp.observed_ms;
            }
            DCU_BATCH_SAMPLE(index, match(stamp.eof.us));
            startup_.observe(index, stamp.observed_ms, now);
            return true;
        }
        if (device.neutral_mit_only() && neutral_run_.active &&
            (!(neutral_run_.awaiting & bit) || !neutral_window_open(now_us))) return false;
        const bool verified = transactions_.consume_reply(c, index, device, frame, bytes, stamp, now, now_us);
        if (device.neutral_mit_only() && neutral_run_.active) {
            if (!verified) return false;
            neutral_run_.awaiting &= ~bit;
            if (neutral_run_.submitted[index] == neutral_run_.limit[index]) {
                neutral_run_.active &= ~bit;
                neutral_run_.closed |= bit;
            }
            if (cyclic_feedback_missing() && !stage_device(index, now)) cyclic_.image_valid = false;
            return true;
        }
        if (verified && !device.neutral_mit_only()) {
            motor::MotorFeedback feedback{};
            motor::MotorDiagnostics diagnostics{};
            const auto status = device.read_feedback(now, state_.config.feedback_timeout_ms, feedback, diagnostics);
            // Device alarms block readiness; local motion faults remain latched for PDO ResetFault.
            if (feedback.sample.motor_fault) startup_.invalidate(DCU_GATEWAY_REASON_PROTOCOL_MISMATCH, now);
            else if (status.online && (feedback.sample.valid_fields & motor::Position))
                startup_.observe(index, stamp.observed_ms, now);
            if (cyclic_feedback_missing() && !stage_device(index, now)) cyclic_.image_valid = false;
        }
        return true;
    }
    return false;
}

DCU_FAST_CODE void GatewayApplication::collect_tx_events(unsigned c, unsigned budget, unsigned until_axis)
{
    dcu_can_tx_event_t event;
    while (budget-- && dcu_can_take_tx_event(c, &event)) {
        if (!event.batch_owner_plus_one && transactions_.finish_tx(c, event)) continue;
        const unsigned begin = event.batch_owner_plus_one ? event.batch_owner_plus_one - 1U : 0U;
        const unsigned end = event.batch_owner_plus_one ? event.batch_owner_plus_one : bus_device_count_[c];
        if (end > bus_device_count_[c]) continue;
        for (unsigned j = begin; j < end; ++j) {
            const unsigned a = devices_on_bus_[c][j];
            auto &probe = probes_[a];
            if (probe.tx && probe.tx == event.id) {
                probe.tx = 0;
                probe.completed = event.status == DCU_CAN_TX_COMPLETED && event.eof.valid;
                if (probe.completed) ++grant_.counts.completed;
                probe.eof_tick = event.eof.tick;
                if (!probe.completed) {
                    probe.awaiting = probe.seen = false;
                    if (grant_.probing_start) grant_.enable_failed = true;
                }
                break;
            }
            if (!devices_[a].finish_tx(event)) continue;
            if (((cyclic_.submitted | cyclic_.enabling) & (1U << a)) && event.status == DCU_CAN_TX_COMPLETED) {
                cyclic_.tx_eof[a] = event.eof;
                if (event.eof.valid && (cyclic_.submitted & (1U << a)))
                    DCU_BATCH_SAMPLE(a, tx_eof_us = event.eof.us);
            }
            if (a == until_axis) return;
            break;
        }
    }
}

inline __attribute__((always_inline)) void GatewayApplication::route_raw_rx(
    unsigned c, const dcu_can_frame_t &frame, uint32_t observed_ms, bool routed, bool single_fd)
{
    // PREOP drains passive traffic before a PDO consumer exists. Hardware FIFO
    // overruns remain visible separately through dcu_can_rx_drops().
    if (!state_.operational && layout_.switching()) return;
    const bool raw_enabled = raw_channel(c);
    const bool classic_slot = state_.mode == OperatingMode::MotorWithRaw &&
                              static_cast<int>(c) == dcu_profile_pdo::sideband_bus;
    if ((frame.dlc > DCU_CAN_CLASSIC_MAX_PAYLOAD && !single_fd) ||
        (classic_slot && !dcu_profile_pdo::fits_classic_slot(frame.id, frame.dlc, frame.flags))) {
        if (!routed || raw_enabled) ++state_.legacy_rx_drop[c];
    } else if (raw_enabled) {
        if (layout_.phase == PDO_ACTIVE) {
            if (observer_ && observer_->bus == c && state_.mode == OperatingMode::MotorWithRaw)
                observer_->receive(frame, observed_ms);
            raw_.receive(c, frame);
        }
        else if (layout_.switching())
            ++layout_.drops;
    }
}

DCU_FAST_CODE void GatewayApplication::submit_cyclic_batches(unsigned buses, uint32_t now, uint32_t now_us)
{
    static_assert(unsigned(DCU_CAN_BUS_COUNT) == DCU_DEVICE_CAN_BUS_COUNT);
    dcu_can_batch_item_t items[DCU_DEVICE_CAN_BUS_COUNT][DCU_MOTOR_DEVICES_PER_BUS];
    unsigned costs[DCU_DEVICE_CAN_BUS_COUNT][DCU_MOTOR_DEVICES_PER_BUS];
    dcu_can_bus_batch_t batches[DCU_DEVICE_CAN_BUS_COUNT]{};
    unsigned enabling[DCU_DEVICE_CAN_BUS_COUNT]{};
    unsigned ready = 0;
    for (unsigned mask = buses; mask; mask &= mask - 1U) {
        const unsigned c = __builtin_ctz(mask);
        auto &scheduler = schedule_[c];
        scheduler.refill(now);
        if ((cyclic_.enabling & routes_[c].members) || !dcu_can_tx_serial_ready(c)) continue;
        unsigned count = 0, total_cost = 0;
        const bool external_busy = transactions_.external_service_busy(c);
        for (unsigned queued = cyclic_.queued[c]; queued; queued &= queued - 1U) {
            const unsigned bus_device_index = __builtin_ctz(queued);
            const unsigned a = devices_on_bus_[c][bus_device_index];
            auto &device = devices_[a];
            if (!device.active()) { cyclic_.queued[c] &= ~(1U << bus_device_index); continue; }
            if (device.requires_pdo_window() ? external_busy : transactions_.busy(c, a)) {
                count = 0;
                break;
            }
            const bool fd = state_.channels[c].frame_format != 0;
            if ((cyclic_.prepacked[c] & (1U << bus_device_index)) && preview_.fd[a] == fd) {
                costs[c][count] = preview_.wire_cost[a];
            } else {
                const unsigned bytes = dcu_can_dlc_to_bytes(cyclic_.frames[a].dlc, fd);
                costs[c][count] = frame_us(c, bytes) + frame_us(c, device.reply_bytes());
            }
            total_cost += costs[c][count];
            auto &enable_frame = cyclic_.enable_frames[a];
            const auto enable = device.prepare_control_enable(enable_frame);
            if (enable == motor::ControlEnable::AwaitingReply) {
                count = 0;
                break;
            }
            if (enable == motor::ControlEnable::Request) {
                // 生产会话只能在探活阶段使能，运行中丢失使能状态不得自动重启。
                if (grant_.enabled) {
                    device.stop(8);
                    count = 0;
                    break;
                }
                // Budget both exchanges; only the enable is submitted in this batch for this axis.
                costs[c][count] = 2U * frame_us(c, enable_frame.dlc);
                total_cost += costs[c][count];
                enabling[c] |= 1U << bus_device_index;
                items[c][count++] = {bus_device_index, &enable_frame};
            } else {
                items[c][count++] = {bus_device_index, &cyclic_.frames[a]};
            }
        }
        if (count && scheduler.can_afford(total_cost)) {
            batches[c].items = items[c];
            batches[c].count = count;
            batches[c].head_prepacked = (cyclic_.prepacked[c] & ~enabling[c]) & (1U << items[c][0].owner);
            batches[c].sequence = state_.last_cycle;
            ready |= 1U << c;
        }
    }
    if (!ready) return;
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    dcu_profile_dispatch_mark(DISPATCH_STAGING);
#endif
    dcu_can_submit_batches(batches, cyclic_.deadline_us);
#if defined(CONFIG_CAN_BATCH_SAMPLE)
    batch_return_us = dcu_time_now_us();
#endif
    for (; ready; ready &= ready - 1U) {
        const unsigned c = __builtin_ctz(ready);
        const auto &batch = batches[c];
        cyclic_.queued[c] = 0;
        for (unsigned i = 0; i < batch.count; ++i) {
            const unsigned bus_device_index = items[c][i].owner;
            const unsigned a = devices_on_bus_[c][bus_device_index];
            auto &device = devices_[a];
            if (batch.first_id) {
                if (enabling[c] & (1U << bus_device_index)) {
                    schedule_[c].charge(costs[c][i]);
                    device.control_enable_submitted(batch.first_id + i);
                    cyclic_.enabling |= 1U << a;
                    cyclic_.queued[c] |= 1U << bus_device_index;
                    continue;
                }
                DCU_BATCH_SAMPLE(a, queued_us = batch.submit_us);
                // Bit 0: driver preview. Bit 1: this TX actually reused dedicated message RAM.
                if (!i && batch.head_reused_ram) DCU_BATCH_SAMPLE(a, preview |= 2U);
                schedule_[c].control_submitted(bus_device_index, now_us, cyclic_.period_us, !device.control_sent(), costs[c][i]);
                device.control_submitted(now, batch.first_id + i);
                cyclic_.submitted |= 1U << a;
            } else if (static_cast<int32_t>(cyclic_.deadline_us - dcu_time_now_us()) > 0) {
                device.record_tx_drop();
                ++state_.channel_tx_drop[c];
                ++state_.tx_total;
                device.stop(6);
            }
        }
    }
#if defined(CONFIG_CAN_BATCH_SAMPLE)
    owners_bound_us = dcu_time_now_us();
#endif
}

DCU_FAST_CODE void GatewayApplication::service_cyclic_feedback(uint32_t now, uint32_t now_us)
{
    if (!command_permitted(now) || dcu_tx_inhibited()) return;
    const bool tx_open = static_cast<int32_t>(cyclic_.deadline_us - now_us) > 0;
    unsigned live = 0, pending = 0;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        if (!(cyclic_.buses & (1U << c)) || dcu_can_is_bus_off_fast(c)) continue;
        live |= 1U << c;
        if (cyclic_.queued[c]) {
            collect_tx_events(c);
            pending |= 1U << c;
        }
    }
    if (tx_open && pending) submit_cyclic_batches(pending, now, now_us);
    if (tx_open && neutral_run_.active && !(cyclic_.buses & (1U << neutral_run_.bus)))
        process_bus(neutral_run_.bus, now, now_us);
    if (live) dcu_worker_draining_feedback();
    for (unsigned n = 0; live && n < DCU_MOTOR_DEVICE_CAPACITY; ++n) {
        const uint32_t scan_us = dcu_time_now_us();
        if (static_cast<int32_t>(cyclic_.deadline_us - scan_us) <= 0) return;
        uint32_t wire_id;
        const unsigned c = dcu_can_oldest_rx_head(live, scan_us, &wire_id);
        if (c == DCU_CAN_BUS_COUNT) {
            // TX can finish even when no reply arrives.
            for (unsigned mask = live; mask; mask &= mask - 1U)
                collect_tx_events(__builtin_ctz(mask), 1);
            return;
        }
#if defined(CONFIG_CAN_BATCH_SAMPLE)
        collect_begin_us = dcu_time_now_us();
#endif
        const unsigned a = routes_[c].find(wire_id);
        if (a < device_count_ && ((cyclic_.submitted | cyclic_.enabling) & (1U << a))) {
            if (!cyclic_.tx_eof[a].valid) {
                collect_tx_events(c, DCU_MOTOR_DEVICES_PER_BUS, a);
                if (!cyclic_.tx_eof[a].valid) return; // Keep the oldest head until its own TX is known.
            }
        } else {
            collect_tx_events(c, 1);
        }
        dcu_can_frame_t frame;
        dcu_can_rx_stamp_t stamp;
        if (!dcu_can_receive(c, &frame, &stamp)) return;
        const bool routed = consume_feedback(c, frame, stamp, dcu_time_now_ms(), dcu_time_now_us());
        route_raw_rx(c, frame, stamp.observed_ms, routed, false);
        if (!cyclic_feedback_missing()) return;
    }
}
DCU_FAST_CODE ProcessResult GatewayApplication::process(const CycleCommand *candidate, uint32_t now_us)
{
    ProcessResult result{};
    if (layout_.topology) {
        advance_layout(dcu_time_now_ms());
        result.consumed = candidate != nullptr;
        return result;
    }
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    if (candidate) dcu_profile_dispatch_mark(DISPATCH_GATEWAY);
#endif
    if (!candidate && cyclic_feedback_missing()) {
        service_cyclic_feedback(dcu_time_now_ms(), now_us);
        return result;
    }
    if (!candidate && (uint32_t)(now_us - state_.last_process_us) < policy::process_period_us)
        return result;
    state_.last_process_us = now_us;
    uint32_t now = dcu_time_now_ms();
    if (candidate) dcu_profile_path(PATH_CLOCK);
    step_startup(now);
    if (grant_.status.state == GrantState::Granted) service_motor_grant(now);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    if (candidate) dcu_profile_dispatch_mark(DISPATCH_STARTUP_CHECKED);
#endif
    result.consumed = candidate != nullptr;
    if (candidate && layout_.switching())
        reject_raw(*candidate);
    result.accepted = candidate && accept_candidate(*candidate, now, result);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    if (result.accepted && cyclic_.required) dcu_profile_dispatch_mark(DISPATCH_ACCEPTED);
#endif
    check_timeouts(now);
    if (result.accepted) dcu_profile_path(PATH_TIMEOUTS);
    if (cyclic_feedback_missing()) {
        const auto reserved_buses = cyclic_.buses;
        // Non-requested devices keep their ordinary snapshot. Requested ones are
        // written only by their own reply; a full-inventory command does no work here.
        if (result.accepted) {
            for (const auto &bus : routes_) {
                for (auto rest = bus.members & ~cyclic_.required; rest; rest &= rest - 1U) {
                    if (!stage_device(__builtin_ctz(rest), now)) cyclic_.image_valid = false;
                }
            }
        }
        service_cyclic_feedback(now, dcu_time_now_us());
        if (result.accepted && layout_.phase == PDO_ACTIVE &&
            (!grant_.enabled || grant_.verified == grant_.members))
            result.raw_mirrored = process_raw(*candidate, now, reserved_buses);
        return result;
    }
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; c++) {
        if (!state_.channels[c].enabled) continue;
        if (!candidate) dcu_profile_work(WORK_BUS0 + c);
        process_bus(c, now, now_us);
    }
    if (!candidate) dcu_profile_work(WORK_IDLE_GATEWAY);
    if (!startup_.running() && state_.owner != OWNER_NONE) {
        layout_fault();
        revoke_business();
        result.accepted = false;
        result.mirrored_devices = 0;
    }
    advance_layout(now);
    if (grant_.status.state != GrantState::Granted) service_motor_grant(dcu_time_now_ms());
    if (result.accepted && startup_.running() && layout_.phase == PDO_ACTIVE &&
        (!grant_.enabled || raw_only(state_.mode) || grant_.verified == grant_.members))
        result.raw_mirrored = process_raw(*candidate, now);
    return result;
}

void GatewayApplication::process_bus(unsigned c, uint32_t now, uint32_t now_us)
{
    const bool pure = raw_only(state_.mode);
    const bool handed_off = layout_.switching() && (layout_.pending_motor_owner & (1U << c));
    const unsigned motors = pure || handed_off ? 0 : bus_device_count_[c];
    if (neutral_run_.active && c == neutral_run_.bus && (dcu_can_bus_state(c) != DCU_CAN_BUS_ERROR_ACTIVE || dcu_can_rx_drops(c)))
        stop_neutral_run(true);
    collect_tx_events(c);
    for (unsigned j = 0; j < motors; ++j)
        transactions_.expire_poll(c, devices_on_bus_[c][j], now, now_us);
    schedule_[c].refill(now);
    dcu_can_frame_t f;
    dcu_can_rx_stamp_t stamp;
    unsigned n = 0;
    for (; n < 32 && dcu_can_receive(c, &f, &stamp); n++) {
        if (transactions_.awaiting_tx(c) || (grant_.enabled && grant_.status.state != GrantState::Granted))
            collect_tx_events(c);
        const bool routed = !pure && consume_feedback(c, f, stamp, now, dcu_time_now_us());
        if (!routed && neutral_run_.active && c == neutral_run_.bus) stop_neutral_run(true);
        route_raw_rx(c, f, stamp.observed_ms, routed, state_.mode == OperatingMode::SingleFd);
    }
    if (!pure) service_neutral_run(c, now, n < 32);
    if (dcu_can_bus_state(c) == 3) {
        if (handle_idle_bus_off(c, now)) return;
        state_.bus_fault[c] |= 8;
        transactions_.cancel(c, RESULT_IO);
        for (unsigned j = 0; j < motors; ++j)
            devices_[devices_on_bus_[c][j]].stop(5);
        return;
    }
    if (!pure) {
        transactions_.expire_legacy(c, now);
        for (unsigned j = 0; j < motors; ++j)
            devices_[devices_on_bus_[c][j]].check_startup(now);
    }
    if (schedule_[c].stalled(now, dcu_can_tx_progress(c),
                             dcu_can_pending(c, DCU_CAN_DEVICE_ANY), state_.config.feedback_timeout_ms)) {
        /* 只把“队列持续无任何发送完成”视为真正的 TX 卡死。
         * 正常多轴流水发送时 TXBRP 可以跨调度周期保持非零。 */
        dcu_can_cancel(c);
        ++state_.channel_tx_drop[c];
        ++state_.tx_total;
        state_.bus_fault[c] |= 32;
        for (unsigned j = 0; j < motors; ++j)
            if (auto &device = devices_[devices_on_bus_[c][j]]; device.active()) {
                device.record_tx_drop();
                device.stop(6);
            }
        return;
    }
    // 纯透传仍消费终态事件并检查总线，但不创建电机控制、探测或参数事务。
    if (pure || handed_off) return;
    auto controls = controls_on_bus(c);
    if (startup_.running() && state_.operational && state_.pdo_session == PDO_CYCLIC) {
        unsigned cost = 2u * frame_us(c, 8);
        const int selected = schedule_[c].next_control(controls, now_us, cost, dcu_can_tx_serial_ready(c));
        if (selected >= 0) {
            unsigned slot = static_cast<unsigned>(selected);
            auto &device = devices_[devices_on_bus_[c][slot]];
            if (device.encode_control(f)) {
                f.flags = state_.channels[c].frame_format ? 24 : 0;
                if (const auto id = dcu_can_submit(c, slot, &f)) {
                    schedule_[c].control_submitted(slot, now_us, controls.period_us, !device.control_sent(), cost);
                    device.control_submitted(now, id);
                    controls.first_send_mask &= ~(1u << slot);
                } else {
                    device.record_tx_drop();
                    ++state_.channel_tx_drop[c];
                    ++state_.tx_total;
                }
            } else {
                device.stop(2);
                controls.active_mask &= ~(1u << slot);
            }
        }
    }
    const bool fd = state_.channels[c].frame_format != 0;
    if (!(cyclic_.buses & (1U << c)) && (startup_.running() || startup_.may_probe()))
        transactions_.submit_queued(c, schedule_[c], controls, fd, now, now_us);
    const bool preparing = startup_.may_probe();
    const Owner owner = state_.owner;
    // PDO-only motors get their first feedback from the selected cyclic frame, not an idle poll.
    const uint32_t query_devices = routes_[c].members & readiness_devices_;
    if (query_devices && !(cyclic_.buses & (1U << c)) && (preparing || (startup_.running() && owner == OWNER_PDO)) &&
        state_.channels[c].role != 0) {
        /* Internal queries are strictly best effort.  Reserve one complete
         * control sweep and enough wall-clock slack before creating the
         * service, otherwise the query waits without stealing a deadline.
         * Non-active devices get the first query opportunity. Each driver
         * decides whether and what to poll. */
        unsigned query_cost = frame_us(c, 2) + frame_us(c, 8);
        if (schedule_[c].query_window(controls, now_us, query_cost, 2u * frame_us(c, 8))) {
            for (unsigned pass = 0; pass < 2; pass++) {
                for (unsigned n = 0; n < bus_device_count_[c]; n++) {
                    unsigned slot = (state_.query_cursor[c] + n) % bus_device_count_[c];
                    const unsigned index = devices_on_bus_[c][slot];
                    if (!(query_devices & (1U << index))) continue;
                    auto &device = devices_[index];
                    if (pass == 0 ? device.active() : !device.active())
                        continue;
                    if (transactions_.start_query(c, index, device, schedule_[c], controls,
                                                  preparing || owner == OWNER_PDO, fd, now, now_us)) {
                        state_.query_cursor[c] = (slot + 1) % bus_device_count_[c];
                        return; // One new query per worker pass; siblings need not wait for its reply.
                    }
                }
            }
        }
    }
}

bool GatewayApplication::process_raw(const CycleCommand &candidate, uint32_t now, uint8_t reserved_buses)
{
    const auto mode = state_.mode;
    if (mode == OperatingMode::Motor) return false;
    RawCanPolicy policy{};
    const bool single_fd = mode == OperatingMode::SingleFd;
    policy.permitted = single_fd ? state_.pdo_session == PDO_CYCLIC && state_.operational && startup_.running() :
                                   command_permitted(now);
    if (mode == OperatingMode::Raw && !policy.permitted) return false;
    for (unsigned c = 0; c < DCU_DEVICE_CAN_BUS_COUNT; ++c) {
        auto &bus = policy.buses[c];
        if (single_fd) {
            bus.can_send = raw_channel(c);
            continue;
        }
        const auto &channel = state_.channels[c];
        bus.can_send = !(reserved_buses & (1U << c)) && channel.enabled &&
            (state_.board_command.enabled_channels & (1u << c)) &&
            raw_channel(c) && transactions_.raw_send_allowed(c, now);
        bus.rate_limit = raw_only(mode) ? layout_.limits[c] : channel.raw_rate_limit;
        bus.protect_full_bus = bus_device_count_[c] != 0;
        bus.fd_response = channel.frame_format != 0;
        if (!raw_only(mode) || bus.protect_full_bus)
            bus.protected_ids[bus.protected_count++] = legacy_broadcast_id;
        for (unsigned j = 0; j < bus_device_count_[c]; ++j)
            bus.protected_ids[bus.protected_count++] = devices_[devices_on_bus_[c][j]].can_id();
    }
    const unsigned batches = mode == OperatingMode::Raw ? DCU_DEVICE_CAN_BUS_COUNT : 1;
    for (unsigned c = 0; c < batches; ++c) {
        const auto submit = single_fd ? raw_event_submit() :
            (raw_only(mode) ? raw_submit(schedule_) : raw_submit<true>(schedule_));
        const auto drops = raw_.process(candidate.raw[c], policy, now, submit);
        state_.tx_total += drops.total;
        layout_.drops += drops.total;
        for (unsigned bus = 0; bus < DCU_DEVICE_CAN_BUS_COUNT; ++bus)
            state_.channel_tx_drop[bus] += drops.channel[bus];
        if (!single_fd && drops.total && raw_drops() - layout_.baseline > config::raw_can::drop_limit) {
            layout_fault();
            return false;
        }
    }
    return true;
}
bool GatewayApplication::preop_access_allowed() const { return !state_.operational && !any_active(); }
bool GatewayApplication::owner_change_allowed() const
{
    return !any_active() && !transactions_.any_busy();
}
bool GatewayApplication::read_device(unsigned device, motor::MotorFeedback &feedback, motor::MotorDiagnostics &diagnostics) const
{
    if (device >= device_count_ || !devices_[device].configured()) return false;
    devices_[device].read_feedback(dcu_time_now_ms(), state_.config.feedback_timeout_ms, feedback, diagnostics);
    return true;
}
bool GatewayApplication::set_owner(Owner owner)
{
    if (owner != OWNER_NONE) return false;
    if (startup_.running()) {
        startup_.invalidate(DCU_GATEWAY_REASON_MASTER_TIMEOUT, dcu_time_now_ms());
        revoke_business();
    }
    return true;
}
CommandResult GatewayApplication::commit_sdo_command(unsigned device, uint32_t sequence, uint32_t now)
{
    if (raw_only(state_.mode) || device >= device_count_ || !devices_[device].configured()) return {};
    CommandResult result{};
    if (sequence == 0) {
        result.changed = false;
        return result;
    }
    // SDO motion is never authorized; the permission check still ticks readiness before stopping.
    (void)command_permitted(now);
    result.result = RESULT_STATE;
    devices_[device].stop(8);
    return result;
}
ParameterReadResult GatewayApplication::read_parameter(unsigned device, const ParameterRead &request,
                                                        uint32_t now, bool)
{
    if (raw_only(state_.mode) || device >= device_count_ || !devices_[device].configured()) return {};
    const auto &instance = devices_[device];
    const unsigned bus = instance.bus();
    constexpr bool permitted = false; // Production SDO cannot initiate a CAN parameter transaction.
    return transactions_.read_parameter(device, instance, request, state_.channels[bus].frame_format,
                                        now, permitted, channel_active(bus));
}
}
namespace {
// Static storage is intentional; the composed objects must not use the task stack.
dcu::app::gateway_application::detail::GatewayApplication application DCU_WORKER_DATA;
}

#if defined(CONFIG_IRQ_CYCLE_PROFILE)
bool dcu::app::gateway_application::detail::GatewayApplication::profile_stage(unsigned a)
{
    if (a >= DCU_MOTOR_DEVICE_CAPACITY || !devices_[a].configured()) return false;
    const auto active = cyclic_.active, online = cyclic_.online, faults = cyclic_.faults;
    const auto now = dcu_time_now_ms();
    const auto start = dcu_profile_stamp();
    const bool ok = stage_device(a, now);
    dcu_profile_result(BENCH_STAGE, start, 1, ok);
    cyclic_.active = active;
    cyclic_.online = online;
    cyclic_.faults = faults;
    return ok;
}

bool dcu_profile_stage_bench(unsigned device) { return application.profile_stage(device); }
#endif

namespace dcu::app::gateway_application {

bool initialize_profile(const dcu_production_profile_t &profile, const CyclicCanObserver *observer)
{
    if (!profile.channels || !profile.channel_count || profile.channel_count > DCU_DEVICE_CAN_BUS_COUNT ||
        profile.device_count > DCU_MOTOR_DEVICE_CAPACITY || (profile.device_count && !profile.devices) ||
        profile.passthrough_device_count > DCU_DEVICE_CAN_BUS_COUNT * 8U ||
        (profile.passthrough_device_count && !profile.passthrough_devices)) return false;
    detail::Configuration config{};
    config.board = {profile.max_command_lease_ms, profile.feedback_timeout_ms};
    config.devices = profile.devices;
    config.device_count = profile.device_count;
    for (size_t i = 0; i < profile.channel_count; ++i) {
        const auto &channel = profile.channels[i];
        if (channel.bus >= DCU_DEVICE_CAN_BUS_COUNT || config.channels[channel.bus].enabled) return false;
        const auto *active = dcu_can_channel_config(channel.bus);
        if (!active || active->fd != channel.fd || active->nominal_bitrate_bps != channel.nominal_bitrate_bps ||
            active->data_bitrate_bps != channel.data_bitrate_bps || active->timestamp_eof != channel.timestamp_eof)
            return false;
        config.channels[channel.bus].enabled = true;
        config.channels[channel.bus].frame_format = channel.fd;
        if (const auto limit = profile.raw_rate_limit[channel.bus]) {
            if (limit > 8) return false;
            config.channels[channel.bus].role = 2;
            config.channels[channel.bus].raw_rate_limit = limit;
        }
    }
    for (size_t i = 0; i < profile.device_count; ++i) {
        const unsigned bus = profile.devices[i].bus;
        if (bus >= DCU_DEVICE_CAN_BUS_COUNT || !config.channels[bus].enabled || config.channels[bus].raw_rate_limit)
            return false;
        config.channels[bus].role = 1;
    }
    uint8_t registered_ids[DCU_DEVICE_CAN_BUS_COUNT]{};
    for (size_t i = 0; i < profile.passthrough_device_count; ++i) {
        const auto &device = profile.passthrough_devices[i];
        if (device.bus >= DCU_DEVICE_CAN_BUS_COUNT || !device.can_id || device.can_id > 8 ||
            device.protocol != DCU_MOTOR_PROTOCOL_ENCOS ||
            !motor::known_motor_model(device.protocol, device.type)) return false;
        const auto &channel = config.channels[device.bus];
        if (!channel.enabled || channel.frame_format != 1 || channel.role) return false;
        const uint8_t bit = 1U << (device.can_id - 1);
        if (registered_ids[device.bus] & bit) return false;
        registered_ids[device.bus] |= bit;
    }
    return application.initialize(config, observer);
}
ChannelConfiguration channel_configuration(unsigned bus) { return application.channel_configuration(bus); }
bool boot_startup(const dcu_gateway_profile_t &profile, uint64_t boot_id)
{ return application.boot_startup(profile, boot_id); }
void select_motor_grant() { application.select_motor_grant(); }
bool request_motor_grant(uint32_t request) { return application.request_motor_grant(request); }
GrantStatus motor_grant_status() { return application.motor_grant_status(); }
bool withdraw_missing_feedback(uint32_t missing, Publication &snapshot)
{ return application.withdraw_missing_feedback(missing, snapshot); }
void finish_feedback_withdrawal() { application.finish_feedback_withdrawal(); }
ProbeCounts probe_counts() { return application.probe_counts(); }
bool clear_idle_board_faults() { return application.clear_idle_board_faults(); }
bool reset_idle_board(uint64_t boot)
{ return boot && boot == application.readiness().boot_id && clear_idle_board_faults(); }
profile_update::Policy profile_policy() { return application.profile_policy(); }
bool apply_profile_policy(uint32_t profile, uint32_t base, uint32_t revision, const profile_update::Policy &policy)
{ return application.apply_profile_policy(profile, base, revision, policy); }
dcu_gateway_readiness_t readiness() { return application.readiness(); }
ProcessResult process(const CycleCommand *candidate, uint32_t now_us) { return application.process(candidate, now_us); }
void operational(bool operational) { application.operational(operational); }
void cycle_fault() { application.cycle_fault(); }
bool preop_access_allowed() { return application.preop_access_allowed(); }
bool owner_change_allowed() { return application.owner_change_allowed(); }
bool select_mode(OperatingMode mode) { return application.select_mode(mode); }
RawState raw_state() { return application.raw_state(); }
uint32_t raw_drops() { return application.raw_drops(); }
uint32_t pure_raw_limits() { return application.pure_raw_limits(); }
bool set_pure_raw_limits(uint32_t packed) { return application.set_pure_raw_limits(packed); }
bool stage_raw_motor_owner(uint8_t buses) { return application.stage_raw_motor_owner(buses); }
uint8_t raw_motor_owner() { return application.raw_motor_owner(); }
bool request_layout(OperatingMode target, uint32_t profile, uint32_t revision,
                    const uint8_t (&digest)[DCU_GATEWAY_DIGEST_BYTES])
{ return application.request_layout(target, profile, revision, digest); }
bool map_layout(OperatingMode mode, uint32_t event_buses) { return application.map_layout(mode, event_buses); }
bool reset_layout() { return application.reset_layout(); }
bool request_topology() { return application.request_topology(); }
bool topology_pending() { return application.topology_pending(); }
bool commit_topology(const dcu_production_profile_t &catalogue, uint32_t buses, uint32_t devices)
{ return application.commit_topology(catalogue, buses, devices); }
void layout_fault(dcu_layout_event_t cause) { application.layout_fault(cause); }
OperatingMode mode() { return application.mode(); }
bool set_owner(Owner owner) { return application.set_owner(owner); }
Owner owner() { return application.owner(); }
CommandResult commit_sdo_command(unsigned device, uint32_t sequence, uint32_t now_ms)
{
    return application.commit_sdo_command(device, sequence, now_ms);
}
bool parameter_service_busy(unsigned bus) { return application.parameter_service_busy(bus); }
ParameterReadResult read_parameter(unsigned device, const ParameterRead &request, uint32_t now_ms, bool preop)
{
    return application.read_parameter(device, request, now_ms, preop);
}
bool read_device(unsigned device, motor::MotorFeedback &feedback, motor::MotorDiagnostics &diagnostics)
{
    return application.read_device(device, feedback, diagnostics);
}
void prepare_publication(Publication &snapshot) { application.prepare_publication(snapshot); }
void bind_feedback_writer(FeedbackWriter writer) { application.bind_feedback_writer(writer); }
bool finish_cyclic_publication(Publication &snapshot) { return application.finish_cyclic_publication(snapshot); }
bool neutral_feedback_pending() { return application.neutral_feedback_pending(); }
void set_cyclic_feedback_window(uint32_t period, uint32_t deadline) { application.set_cyclic_feedback_window(period, deadline); }
void reset_preview(uint32_t seq) { application.reset_preview(seq); }
void preload_preview(unsigned bus, uint32_t image_sequence) { application.preload_preview(bus, image_sequence); }
void preview_control(unsigned device, const motor::Command &command) { application.preview_control(device, command); }
uint32_t cyclic_feedback_required() { return application.cyclic_feedback_required(); }
uint32_t cyclic_feedback_missing() { return application.cyclic_feedback_missing(); }
void fault_cyclic_feedback(uint32_t missing) { application.fault_cyclic_feedback(missing); }
void set_neutral_window(uint32_t period_ns, uint32_t cutoff_us) { application.set_neutral_window(period_ns, cutoff_us); }
void neutral_feedback_deadline() { application.neutral_feedback_deadline(); }
bool take_raw_frame(unsigned bus, dcu_can_frame_t &frame) { return application.take_raw_frame(bus, frame); }
}
