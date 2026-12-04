#ifndef DCU_GATEWAY_APPLICATION_HPP
#define DCU_GATEWAY_APPLICATION_HPP

#include <cstdint>
#include "motor_feedback.hpp"
#include "cyclic_can_observer.hpp"
#include "device_config.h"
#include "can_frame.h"
#include "motor_result.hpp"
#include "can/raw_can_gateway.hpp"
#include "production_profile.h"
#include "gateway_flow.h"
#include "startup/gateway_readiness.h"
#include "policy/profile_update.hpp"

namespace dcu::app::gateway_application {

enum class OperatingMode : uint8_t {
    Motor = DCU_PDO_MOTOR, MotorWithRaw = DCU_PDO_MOTOR_WITH_RAW,
    Raw = DCU_PDO_RAW, SingleFd = DCU_PDO_SINGLE_FD
};
constexpr bool raw_only(OperatingMode mode)
{ return mode == OperatingMode::Raw || mode == OperatingMode::SingleFd; }
enum class RawState : uint8_t { Disabled = PDO_DISABLED, Requested = PDO_WAIT_CONFIRM, Armed = PDO_WAIT_OP,
    Active = PDO_ACTIVE, Draining = PDO_DRAINING, Faulted = PDO_FAULTED };
enum Owner : uint8_t { OWNER_NONE, OWNER_PDO };

struct ChannelConfiguration {
    uint8_t role{}, frame_format{};
    uint16_t raw_rate_limit{};
    bool enabled{};
};
struct BoardCommand {
    uint32_t sequence{}, enabled_devices{};
    uint16_t control_bits{}, lease_ms{};
    uint8_t enabled_channels{};
    // The adapter checks version/reserved fields; stop intent is still honored when false.
    bool layout_valid{}, unmapped_device_requested{};
    uint32_t grant{}, boot_low{}, boot_high{};
    bool pause_ack{};
};
enum class GrantState : uint32_t { Denied, Pending, Granted, Paused };
enum class GrantReason : uint32_t { None, Offline, Protection, Busy, Expired };
struct GrantStatus {
    uint32_t request{};
    GrantState state{};
    uint32_t online{}, faults{}, session{};
    uint64_t boot{};
    GrantReason reason{};
};
struct ProbeCounts {
    uint32_t submitted{}, completed{}, matched{}, expired{};
};
ProbeCounts probe_counts();
bool clear_idle_board_faults();
bool reset_idle_board(uint64_t boot);
void select_motor_grant();
bool request_motor_grant(uint32_t request);
GrantStatus motor_grant_status();
struct ChannelCommand {
    uint16_t control_bits{};
    uint8_t expected_role{};
    bool active_mask_valid{true};
    uint32_t period_us{};
};
struct CycleCommand {
    BoardCommand board{};
    ChannelCommand channels[DCU_DEVICE_CAN_BUS_COUNT]{};
    motor::Command devices[DCU_MOTOR_DEVICE_CAPACITY]{};
    uint32_t active_devices{};
    // Decoded intent only. Ownership, permits and device state are checked on acceptance.
    uint32_t arm_requested{}, cyclic_mit_requested{};
    RawCanBatch raw[DCU_DEVICE_CAN_BUS_COUNT]{};
};
struct ProcessResult {
    bool consumed{}, accepted{}, raw_mirrored{};
    uint32_t mirrored_devices{};
};
struct CommandResult {
    motor::ResultCode result{motor::RESULT_INVALID};
    bool changed{true};
};
struct ParameterRead {
    uint32_t sequence{}, done_sequence{};
    uint16_t parameter{};
};
struct ParameterReadResult {
    bool accepted{}, changed{};
    uint16_t result{};
    uint32_t done_sequence{};
};
struct Publication {
    OperatingMode mode{};
    uint32_t sequence{}, accepted_cycle_sequence{}, cycle_sequence{};
    uint16_t board_status{};
    uint8_t online_channels{}, fault_channels{};
    uint32_t online_devices{}, fault_devices{}, rx_drops{}, tx_drops{};
    struct Channel {
        uint16_t status{};
        uint8_t role{};
        uint32_t rx_drops{}, tx_drops{}, raw_drops{};
    } channels[DCU_DEVICE_CAN_BUS_COUNT]{};
    struct Device {
        motor::MotorFeedback feedback{};
        motor::MotorDiagnostics diagnostics{};
    } devices[DCU_MOTOR_DEVICE_CAPACITY]{};
};

// One task owns all operations. Inputs are borrowed only for the duration of a call.
bool initialize_profile(const dcu_production_profile_t &profile, const CyclicCanObserver *observer = nullptr);
ChannelConfiguration channel_configuration(unsigned bus);
bool boot_startup(const dcu_gateway_profile_t &, uint64_t boot_id);
dcu::app::profile_update::Policy profile_policy();
bool apply_profile_policy(uint32_t profile, uint32_t base, uint32_t revision, const profile_update::Policy &);
dcu_gateway_readiness_t readiness();
ProcessResult process(const CycleCommand *candidate, uint32_t now_us);
void operational(bool operational);
void cycle_fault();
bool preop_access_allowed();
bool owner_change_allowed();
bool select_mode(OperatingMode mode);
RawState raw_state();
bool request_layout(OperatingMode target, uint32_t profile, uint32_t revision,
                    const uint8_t (&digest)[DCU_GATEWAY_DIGEST_BYTES]);
uint32_t raw_drops();
uint32_t pure_raw_limits();
bool set_pure_raw_limits(uint32_t packed);
bool stage_raw_motor_owner(uint8_t buses);
uint8_t raw_motor_owner();
bool map_layout(OperatingMode target, uint32_t event_buses);
bool request_topology();
bool topology_pending();
bool commit_topology(const dcu_production_profile_t &catalogue, uint32_t buses, uint32_t devices);
bool reset_layout();
void layout_fault(dcu_layout_event_t cause = PDO_ABORT);
OperatingMode mode();
bool set_owner(Owner owner);
Owner owner();
CommandResult commit_sdo_command(unsigned device, uint32_t sequence, uint32_t now_ms);
bool parameter_service_busy(unsigned bus);
ParameterReadResult read_parameter(unsigned device, const ParameterRead &, uint32_t now_ms, bool preop);
// A read does not acknowledge events; only publication does.
bool read_device(unsigned device, motor::MotorFeedback &feedback, motor::MotorDiagnostics &diagnostics);
using FeedbackWriter = bool (*)(unsigned device, const Publication::Device &, bool online, bool fault);
void bind_feedback_writer(FeedbackWriter writer);
bool finish_cyclic_publication(Publication &snapshot);
bool withdraw_missing_feedback(uint32_t missing, Publication &snapshot);
void finish_feedback_withdrawal();
void prepare_publication(Publication &snapshot);
bool neutral_feedback_pending();
void set_cyclic_feedback_window(uint32_t period_us, uint32_t deadline_us);
void reset_preview(uint32_t sequence);
void preview_control(unsigned device, const motor::Command &command);
void preload_preview(unsigned bus, uint32_t image_sequence);
uint32_t cyclic_feedback_required();
uint32_t cyclic_feedback_missing();
void fault_cyclic_feedback(uint32_t missing);
void set_neutral_window(uint32_t period_ns, uint32_t cutoff_us);
void neutral_feedback_deadline();
bool take_raw_frame(unsigned bus, dcu_can_frame_t &frame);

}
#endif
