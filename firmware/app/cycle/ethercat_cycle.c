#include "ethercat_cycle.h"
#include "irq_cycle_profile.h"
#include "applInterface.h"
#include "board.h"
#include "cfg/ethercat_cycle_policy.h"
#include "cycle_config.h"
#include "cycle_timers.h"
#include "detail/ethercat_cycle_state.h"
#include "ecat_def.h"
#include "ecatappl.h"
#include "ecatslv.h"
#include "can_transport.h"
#include "hpm_ecat_hw.h"
#include "motor_ethercat.h"
#include "pdo_pipeline.h"
#include "realtime_port.h"
#if defined(CONFIG_PDO_PHASE_TRACE)
#include "detail/pdo_phase_trace.h"
#include "encos_interface.h"
#endif
#include <string.h>

static volatile dcu_cycle_diagnostics_t cycle_diagnostics;
/* Task-owned timing statistics, read via the debugger only after stopping. */
static volatile dcu_cycle_timing_t cycle_timing;
static volatile dcu_cyclic_latency_t cyclic_latency __attribute__((section(".noncacheable.bss")));
static pdo_pipeline_t pipeline __attribute__((section(".fast_ram.bss")));

/* These fields alone cross ISR/task ownership; every access is atomic. */
static dcu_cycle_handoff_t handoff;
static dcu_cycle_runtime_t runtime;
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
static uint32_t profile_wire_sequence, profile_sync_us;
static uint32_t preview_begin_us, preview_end_us;
static bool preview_eligible;
enum preview_decision { PREVIEW_NOT_SEEN = 1, PREVIEW_SKIPPED, PREVIEW_SUPERSEDED,
                        PREVIEW_IMAGE_CHANGED, PREVIEW_IMAGE_MATCHED };
typedef struct {
    uint32_t epoch, command, image_sequence, ready_us, sync_us;
    uint32_t preview_sequence, begin_us, end_us, worker_us, decision;
} preview_trace_t;
static preview_trace_t candidate_trace;
static volatile preview_trace_t preview_shot __attribute__((section(".noncacheable.bss")));
#endif
static dcu_raw_pdo_t raw_pdo;

#if defined(CONFIG_PDO_PHASE_TRACE)
static volatile dcu_pdo_phase_trace_t pdo_phase_trace;

static uint32_t sync_retx_baseline;
static uint32_t sample_retx_baseline;

static uint32_t phase_le32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

static volatile dcu_pdo_phase_sample_t *phase_record_latch(const pdo_pipeline_view_t *view,
                                                           uint32_t worker_us)
{
    const uint32_t baseline = __atomic_load_n(&sync_retx_baseline, __ATOMIC_ACQUIRE);
    if (pdo_phase_trace.count) {
        volatile dcu_pdo_phase_sample_t *prev =
            &pdo_phase_trace.sample[(pdo_phase_trace.count - 1U) % DCU_PDO_PHASE_SAMPLES];
        if (view->epoch - prev->epoch == 1U) prev->retx_count = baseline - sample_retx_baseline;
    }
    sample_retx_baseline = baseline;
    uint32_t i = pdo_phase_trace.count++ % DCU_PDO_PHASE_SAMPLES;
    volatile dcu_pdo_phase_sample_t *sample = &pdo_phase_trace.sample[i];
    *sample = (dcu_pdo_phase_sample_t){.sequence = phase_le32(view->data), .epoch = view->epoch,
        .last_consumed_offset_from_sync0 = UINT32_MAX,
        .rx_ready_us = view->ready_us, .sync0_us = view->sync_us, .worker_us = worker_us};
    return sample;
}

static volatile dcu_pdo_phase_sample_t *phase_current(uint32_t epoch)
{
    uint32_t count = pdo_phase_trace.count;
    if (!count) return NULL;
    volatile dcu_pdo_phase_sample_t *sample = &pdo_phase_trace.sample[(count - 1U) % DCU_PDO_PHASE_SAMPLES];
    return sample->epoch == epoch ? sample : NULL;
}

void dcu_trace_neutral_consumed(uint32_t consumed_us)
{
    volatile dcu_pdo_phase_sample_t *sample = phase_current(__atomic_load_n(&pipeline.epoch, __ATOMIC_ACQUIRE));
    if (sample && runtime.outputs_running && !sample->published_us)
        sample->last_consumed_offset_from_sync0 = consumed_us - sample->sync0_us;
}

static uint32_t phase_command_after_release(const volatile dcu_pdo_phase_sample_t *sample,
                                            uint32_t begin_us, uint32_t end_us)
{
    const uint32_t release = sample->sync0_us + pdo_pipeline_build_offset(&pipeline);
    if ((int32_t)(end_us - release) <= 0) return 0U;
    return end_us - ((int32_t)(begin_us - release) < 0 ? release : begin_us);
}

static void phase_record_publish(volatile dcu_pdo_phase_sample_t *sample, uint32_t end_us)
{
    if (!sample) return;
    uint16_t capacity;
    const uint8_t *wire = dcu_ssc_txpdo_buffer(&capacity);
    // 单帧档没有 AcceptedCycleSeq，偏移 4 是 ValidMask。
    if (wire && capacity >= 8U && !motor_control_event_pdo())
        sample->accepted = phase_le32(wire + 4);
    sample->published_us = end_us;
    sample->retx_count = dcu_can_observed_retx_count() - sample_retx_baseline;
    uint32_t dc_low;
    HW_EscReadDWord(dc_low, ESC_SYSTEMTIME_OFFSET);
    sample->dc_sample_us = dcu_time_now_us();
    sample->dc_low_ns = SWAPDWORD(dc_low);
}
#endif

void dcu_cycle_read_diagnostics(dcu_cycle_diagnostics_t *snapshot)
{
    *snapshot = cycle_diagnostics;
}

static bool dc_configuration_matches(uint32_t period_ns)
{
    uint32_t actual_period = 0, activation = 0;
    HW_EscReadDWord(actual_period, ESC_DC_SYNC0_CYCLETIME_OFFSET);
    HW_EscReadDWord(activation, ESC_DC_UNIT_CONTROL_OFFSET);
    return bDcSyncActive && SWAPDWORD(actual_period) == period_ns &&
           (SWAPDWORD(activation) & (ESC_DC_SYNC_UNIT_ACTIVE_MASK |
                                     ESC_DC_SYNC0_ACTIVE_MASK | ESC_DC_SYNC1_ACTIVE_MASK)) ==
               (ESC_DC_SYNC_UNIT_ACTIVE_MASK | ESC_DC_SYNC0_ACTIVE_MASK) &&
           sSyncManOutPar.u16SyncType == SYNCTYPE_DCSYNC0 &&
           sSyncManInPar.u16SyncType == SYNCTYPE_DCSYNC0;
}

static uint32_t take(uint32_t *value)
{
    return __atomic_exchange_n(value, 0U, __ATOMIC_ACQ_REL);
}

static inline uint32_t read_handoff(const uint32_t *value)
{
    return __atomic_load_n(value, __ATOMIC_ACQUIRE);
}

static inline void write_handoff(uint32_t *value, uint32_t next)
{
    __atomic_store_n(value, next, __ATOMIC_RELEASE);
}

static DCU_FAST_CODE void raw_pdo_fault(void)
{
    if (__atomic_exchange_n(&raw_pdo.fault, 1U, __ATOMIC_ACQ_REL)) return;
    dcu_tx_inhibit();
    const uint32_t irq = disable_global_irq(CSR_MSTATUS_MIE_MASK);
    for (unsigned c = 0; c < DCU_CAN_BUS_COUNT; ++c) dcu_can_cancel_from_isr(c);
    restore_global_irq(irq & CSR_MSTATUS_MIE_MASK);
}

static DCU_FAST_CODE uint32_t *raw_pdo_reserve(uint16_t size, uint32_t *write)
{
    if (!read_handoff(&raw_pdo.enabled) || size != raw_pdo.bytes) return NULL;
    *write = read_handoff(&raw_pdo.write);
    if (*write - read_handoff(&raw_pdo.read) >= DCU_RAW_PDO_QUEUE_DEPTH) {
        raw_pdo_fault();
        return NULL;
    }
    return raw_pdo.image[*write % DCU_RAW_PDO_QUEUE_DEPTH];
}

static bool sm2_sync_selected(void)
{
    return !bDcSyncActive && sSyncManOutPar.u16SyncType == SYNCTYPE_SM_SYNCHRON &&
           sSyncManInPar.u16SyncType == SYNCTYPE_SM2_SYNCHRON;
}

static bool sm2_configuration_matches(void)
{
    uint32_t activation = 0;
    HW_EscReadDWord(activation, ESC_DC_UNIT_CONTROL_OFFSET);
    return sm2_sync_selected() &&
           !(SWAPDWORD(activation) & (ESC_DC_SYNC_UNIT_ACTIVE_MASK |
                                     ESC_DC_SYNC_UNIT_AUTO_ACTIVE_MASK |
                                     ESC_DC_SYNC0_ACTIVE_MASK | ESC_DC_SYNC1_ACTIVE_MASK));
}

static bool cycle_configuration_matches(void)
{
    return read_handoff(&handoff.sm2_cycles) ? sm2_configuration_matches() :
                                             dc_configuration_matches(pipeline.period_ns);
}

static void check_sm2_gap(uint32_t now_us)
{
    if (read_handoff(&handoff.sm2_cycles) && read_handoff(&pipeline.enabled) &&
        (int32_t)(now_us - read_handoff(&handoff.sm2_event_us)) >
            (int32_t)(pipeline.period_us + DCU_WORKER_PERIOD_US))
        pdo_pipeline_fault(&pipeline, PDO_PIPELINE_RX_MISSING);
}

static void timing_sample(volatile dcu_cycle_timing_histogram_t *stats, uint32_t us)
{
    if (!stats->count || us < stats->min_us) stats->min_us = us;
    if (us > stats->max_us) stats->max_us = us;
    ++stats->count;
    stats->sum_us += us;
    if (us < DCU_CYCLE_TIMING_BINS) ++stats->histogram[us];
    else ++stats->overflow;
}

static void record_timing(const pdo_pipeline_view_t *view)
{
    if (cycle_timing.rx_ready_lead.count && view->epoch - cycle_timing.previous_epoch == 1U)
        timing_sample(&cycle_timing.sync_interval, view->sync_us - cycle_timing.previous_sync_us);
    timing_sample(&cycle_timing.rx_ready_lead, view->sync_us - view->ready_us);
    cycle_timing.previous_epoch = view->epoch;
    cycle_timing.previous_sync_us = view->sync_us;
}

void dcu_cycle_init(void)
{
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    __asm volatile("csrci mcountinhibit, 5" ::: "memory"); /* CY and IR, not the other counters. */
#endif
    (void)pdo_pipeline_configure(&pipeline, 0, 0, 0);
}

bool dcu_cycle_event_enabled(void) { return read_handoff(&raw_pdo.enabled) != 0; }

DCU_FAST_CODE bool dcu_cycle_stage_motor_input(uint16_t offset, const void *data, uint16_t bytes)
{
    /* Outside a DC three-buffer session the writer only updates the SSC mirror. */
    if (!runtime.outputs_running || !b3BufferMode || read_handoff(&handoff.sm2_cycles)) return true;
    const uint32_t epoch = runtime.pending_epoch;
    if (!read_handoff(&pipeline.enabled) || epoch != read_handoff(&pipeline.epoch) ||
        read_handoff(&pipeline.faults) || read_handoff(&pipeline.published)) return false;
    return hw_esc_stage_sm3(epoch, nEscAddrInputData, nPdInputSize, offset, data, bytes);
}

uint16_t dcu_cycle_configure(void)
{
    if (runtime.outputs_running)
        return ALSTATUSCODE_DCINVALIDSYNCCFG;
    runtime.configured = false;
    raw_pdo.configured = false;
    const bool sm2 = sm2_sync_selected();
    const bool single_fd = motor_control_event_pdo();
    if (single_fd) {
        if (!sm2_configuration_matches() || nPdOutputSize != motor_control_event_bytes() ||
            nPdOutputSize > sizeof(raw_pdo.image[0]) || nPdOutputSize != nPdInputSize)
            return ALSTATUSCODE_SYNCHRONNOTSUPPORTED;
        raw_pdo.bytes = nPdOutputSize;
        write_handoff(&handoff.sm2_cycles, 0U);
        raw_pdo.configured = runtime.configured = true;
        raw_pdo.published = false;
        cycle_diagnostics.configured_period_ns = 0;
        motor_control_prepare_input();
        return ALSTATUSCODE_NOERROR;
    }
    uint32_t period_ns = DCU_SM2_CYCLE_NS;
    if (sm2) {
        if (!sm2_configuration_matches())
            return ALSTATUSCODE_DCINVALIDSYNCCFG;
    } else {
        if (!bDcSyncActive || sSyncManOutPar.u16SyncType != SYNCTYPE_DCSYNC0 ||
            sSyncManInPar.u16SyncType != SYNCTYPE_DCSYNC0)
            return ALSTATUSCODE_SYNCHRONNOTSUPPORTED;
        HW_EscReadDWord(period_ns, ESC_DC_SYNC0_CYCLETIME_OFFSET);
        period_ns = SWAPDWORD(period_ns);
        if (!dc_configuration_matches(period_ns))
            return ALSTATUSCODE_DCINVALIDSYNCCFG;
    }
    intc_m_disable_irq(IRQn_ESC_SYNC0);
    runtime.configured = pdo_pipeline_configure(&pipeline, period_ns,
                                                DCU_TX_PUBLISH_ADVANCE_US, nPdOutputSize);
    write_handoff(&handoff.sm2_cycles, runtime.configured && sm2);
    intc_m_enable_irq_with_priority(IRQn_ESC_SYNC0, DCU_IRQ_SYNC0_PRIORITY);
    cycle_diagnostics.configured_period_ns = runtime.configured ? period_ns : 0;
    if (!runtime.configured)
        return ALSTATUSCODE_DCSYNC0CYCLETIME;
    /* PREOP 转 SAFEOP 时只尝试一次，先清锁存再发布首份输入。 */
    motor_control_clear_startup_board_faults();
    motor_control_prepare_input();
    return ALSTATUSCODE_NOERROR;
}

uint16_t dcu_cycle_start_outputs(void)
{
    if (!runtime.configured)
        return ALSTATUSCODE_DCINVALIDSYNCCFG;
    if (raw_pdo.configured) {
        if (!sm2_configuration_matches()) return ALSTATUSCODE_DCINVALIDSYNCCFG;
        const uint32_t lease = motor_control_event_lease_us();
        if (!lease) return ALSTATUSCODE_DCINVALIDSYNCCFG;
        write_handoff(&raw_pdo.read, 0);
        write_handoff(&raw_pdo.write, 0);
        write_handoff(&raw_pdo.fault, 0);
        write_handoff(&raw_pdo.worker_us, dcu_time_now_us());
        write_handoff(&raw_pdo.lease_us, lease);
        raw_pdo.published = false;
        runtime.command_pending = false;
        runtime.outputs_running = true;
        motor_control_set_neutral_window(0, 0);
        dcu_tx_allow();
        /* Only the event-mode PDI may wake the RTOS worker directly. */
        intc_set_irq_priority(IRQn_ESC, DCU_IRQ_KERNEL_PRIORITY);
        write_handoff(&raw_pdo.enabled, 1);
        return ALSTATUSCODE_NOERROR;
    }
    if (!cycle_configuration_matches())
        return ALSTATUSCODE_DCINVALIDSYNCCFG;
    memset((void *)&cycle_timing, 0, sizeof(cycle_timing));
    /* A new session must not reuse a command staged before OP. */
    intc_m_disable_irq(IRQn_ESC_SYNC0);
    if (!pdo_pipeline_configure(&pipeline, pipeline.period_ns,
                                pipeline.advance_us, nPdOutputSize)) {
        runtime.configured = false;
        intc_m_enable_irq_with_priority(IRQn_ESC_SYNC0, DCU_IRQ_SYNC0_PRIORITY);
        return ALSTATUSCODE_DCINVALIDSYNCCFG;
    }
    (void)take(&handoff.sync0_pending);
    (void)take(&handoff.sync1_pending);
    write_handoff(&handoff.stage_sequence, 0U);
    runtime.preview_sequence = 0U;
    runtime.preview_complete = false;
    write_handoff(&handoff.stage_busy, 0U);
    write_handoff(&handoff.stage_done_us, 0U);
    cycle_diagnostics.faults = 0;
    cycle_diagnostics.latched_sequence = 0;
    cycle_diagnostics.published_epoch = 0;
    cycle_diagnostics.worker_max_us = 0;
    cycle_diagnostics.publish_max_us = 0;
    cycle_diagnostics.publish_start_delay_max_us = 0;
    cycle_diagnostics.prepare_max_us = 0;
    cycle_diagnostics.esc_write_max_us = 0;
    cycle_diagnostics.fault_al_status = 0;
    cycle_diagnostics.fault_handled_us = 0;
    cycle_diagnostics.first_rx_miss_epoch = 0;
    cycle_diagnostics.first_rx_miss_sync_us = 0;
    cycle_diagnostics.first_rx_miss_last_stage_us = 0;
    cycle_diagnostics.first_rx_miss_stage_busy = 0;
    cycle_diagnostics.first_rx_miss_stage_start_us = 0;
    cycle_diagnostics.fault_last_stage_us = 0;
    cycle_diagnostics.missing_can_devices = 0;
#if defined(CONFIG_PDO_PHASE_TRACE)
    pdo_phase_trace.count = 0;
    pdo_phase_trace.fault_flags = 0;
#endif
    /* Keep SSC's Sync0 watchdog and SM checks, but use only the scheduled
     * SSC write in OP. Sync1 is already excluded by the DC configuration. */
    runtime.ssc_sync0_latch = LatchInputSync0Value;
    LatchInputSync0Value = 0U;
    LatchInputSync0Counter = 0U;
    runtime.command_pending = false;
    runtime.processed_epoch = 0U;
    runtime.outputs_running = true;
    pipeline.ordered_outputs = motor_control_event_pdo();
    raw_pdo.published = false;
    motor_control_set_neutral_window(0, 0);
    dcu_tx_allow();
    pipeline.stage_clock_us = dcu_time_now_us;
    cyclic_latency = (dcu_cyclic_latency_t){.tick_hz = dcu_time_tick_hz()};
    if (!read_handoff(&handoff.sm2_cycles)) pipeline.latch_clock_ticks = dcu_time_ticks;
    if (read_handoff(&handoff.sm2_cycles))
        write_handoff(&handoff.sm2_event_us, dcu_time_now_us());
    pdo_pipeline_enable(&pipeline, true);
    intc_m_enable_irq_with_priority(IRQn_ESC_SYNC0, DCU_IRQ_SYNC0_PRIORITY);
    return ALSTATUSCODE_NOERROR;
}

void dcu_cycle_stop_outputs(void)
{
    hw_esc_reset_sm3();
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    dcu_profile_stop();
#endif
    write_handoff(&raw_pdo.enabled, 0);
    if (raw_pdo.configured) intc_set_irq_priority(IRQn_ESC, DCU_IRQ_PDI_PRIORITY);
    raw_pdo.published = false;
    pdo_pipeline_enable(&pipeline, false);
    if (runtime.outputs_running && !raw_pdo.configured) {
        LatchInputSync0Value = runtime.ssc_sync0_latch;
        LatchInputSync0Counter = 0U;
    }
    runtime.outputs_running = false;
    runtime.command_pending = false;
}

void dcu_cycle_stop_inputs(void)
{
    dcu_cycle_stop_outputs();
    runtime.configured = false;
    raw_pdo.configured = false;
    dcu_tx_allow();
}

void dcu_cycle_ack_safeop_error(void)
{
    if (runtime.local_sync_fault && !runtime.outputs_running)
        runtime.safeop_error_acknowledged = true;
}

static void service_local_sync_recovery(void)
{
    if (!runtime.local_sync_fault || runtime.outputs_running || bEcatWaitForAlControlRes)
        return;
    const uint8_t state = nAlStatus & STATE_MASK;
    if (state != STATE_PREOP && state != STATE_INIT &&
        !(state == STATE_SAFEOP && runtime.safeop_error_acknowledged))
        return;

    /* With no pending transition, the SSC API only clears its local latch.
     * Do not complete a transition or acknowledge an AL error for the master. */
    if (u8LocalErrorState == STATE_SAFEOP && u16LocalErrorCode == ALSTATUSCODE_SYNCERROR) {
        ECAT_StateChange(state, ALSTATUSCODE_NOERROR);
        ++cycle_diagnostics.local_sync_error_clears;
    }
    runtime.local_sync_fault = false;
    runtime.safeop_error_acknowledged = false;
}

static inline __attribute__((always_inline)) uint32_t stage_begin(void)
{
    write_handoff(&handoff.stage_start_us, dcu_time_now_us());
    write_handoff(&handoff.stage_busy, 1U);
    return __atomic_add_fetch(&handoff.stage_sequence, 1U, __ATOMIC_RELAXED);
}

DCU_FAST_CODE void dcu_cycle_sm2_event_isr(void)
{
    if (read_handoff(&handoff.sm2_cycles) && read_handoff(&pipeline.enabled)) {
        const uint32_t now_us = dcu_time_now_us();
        check_sm2_gap(now_us);
        write_handoff(&handoff.sm2_event_us, now_us);
    }
}

static void stage_finish(bool committed, const void *data, bool direct, uint32_t direct_read_end_us)
{
    if (committed) {
        const uint32_t done_us = dcu_time_now_us();
        write_handoff(&handoff.stage_done_us, done_us);
        /* The ready slot is complete. Budget from the SM event, not copy end. */
        if (read_handoff(&handoff.sm2_cycles))
            (void)pdo_pipeline_sync(&pipeline, read_handoff(&handoff.sm2_event_us));
        else if (read_handoff(&pipeline.enabled))
            dcu_wake_pdo_worker();
#if defined(CONFIG_PDO_PHASE_TRACE)
        dcu_pdo_phase_record_rx(data, read_handoff(&handoff.stage_start_us), done_us,
                                direct, direct_read_end_us);
#else
        (void)data;
        (void)direct;
        (void)direct_read_end_us;
#endif
    }
    write_handoff(&handoff.stage_busy, 0U);
}

void dcu_cycle_stage(const void *data)
{
    if (read_handoff(&raw_pdo.enabled)) {
        uint32_t write;
        uint32_t *destination = raw_pdo_reserve(nPdOutputSize, &write);
        if (destination) {
            memcpy(destination, data, raw_pdo.bytes);
            write_handoff(&raw_pdo.write, write + 1U);
        }
        return;
    }
    if (!read_handoff(&pipeline.enabled)) return;
    uint32_t sequence = stage_begin();
    stage_finish(pdo_pipeline_stage(&pipeline, data, nPdOutputSize, sequence), data, false, 0U);
}

DCU_FAST_CODE bool dcu_cycle_stage_read(uint16_t address, uint16_t size,
                                        uint32_t (*read_output)(void *, uint16_t, uint16_t))
{
    if (read_handoff(&raw_pdo.enabled)) {
        uint32_t write;
        uint32_t *destination = raw_pdo_reserve(size, &write);
        if (!destination) return false;
        (void)read_output(destination, address, size);
        write_handoff(&raw_pdo.write, write + 1U);
        return true;
    }
    uint32_t index;
    uint8_t *destination = pdo_pipeline_reserve(&pipeline, size, &index);
    if (!destination) return false;
    uint32_t sequence = stage_begin();
    const uint32_t read_end_us = read_output(destination, address, size);
    const bool committed = pdo_pipeline_commit(&pipeline, index, sequence, read_end_us);
    stage_finish(committed, destination, true, read_end_us);
    return true;
}

DCU_FAST_CODE void dcu_cycle_sync0_isr(void)
{
    if (read_handoff(&handoff.sm2_cycles))
        return;
    const uint32_t sync_us = dcu_time_now_us();
#if defined(CONFIG_PDO_PHASE_TRACE)
    __atomic_store_n(&sync_retx_baseline, dcu_can_observed_retx_count(), __ATOMIC_RELEASE);
#endif
    if (pdo_pipeline_sync(&pipeline, sync_us)) {
        const uint32_t busy = read_handoff(&handoff.stage_busy);
        write_handoff(&handoff.miss_epoch, read_handoff(&pipeline.epoch));
        write_handoff(&handoff.miss_sync_us, sync_us);
        write_handoff(&handoff.miss_last_stage_us, read_handoff(&handoff.stage_done_us));
        write_handoff(&handoff.miss_stage_busy, busy);
        write_handoff(&handoff.miss_stage_start_us, busy ? read_handoff(&handoff.stage_start_us) : 0U);
    }
    __atomic_fetch_add(&handoff.sync0_pending, 1U, __ATOMIC_RELEASE);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    dcu_profile_sync(read_handoff(&pipeline.enabled) ? read_handoff(&pipeline.epoch) : 0U);
#endif
    if (read_handoff(&pipeline.latched) < PDO_PIPELINE_SLOT_COUNT && read_handoff(&pipeline.enabled)) {
        dcu_profile_wake_mark(WAKE_REQUEST);
        dcu_wake_pdo_worker();
    }
}

void dcu_cycle_sync1_isr(void)
{
    if (!read_handoff(&handoff.sm2_cycles))
        __atomic_fetch_add(&handoff.sync1_pending, 1U, __ATOMIC_RELEASE);
}

void dcu_cycle_timer_isr(void)
{
    __atomic_fetch_add(&handoff.timer_pending, 1U, __ATOMIC_RELEASE);
}

static bool check_faults(uint32_t now_us)
{
    check_sm2_gap(now_us);
    uint32_t faults = pdo_pipeline_check(&pipeline, now_us);
    if (!runtime.outputs_running || !faults)
        return false;
    cycle_diagnostics.faults |= faults;
    cycle_diagnostics.fault_al_status = nAlStatus;
    cycle_diagnostics.fault_handled_us = now_us;
    cycle_diagnostics.fault_last_stage_us = read_handoff(&handoff.stage_done_us);
    if (faults & PDO_PIPELINE_CAN_FEEDBACK_MISSING)
        cycle_diagnostics.missing_can_devices = read_handoff(&pipeline.cyclic_missing);
#if defined(CONFIG_PDO_PHASE_TRACE)
    pdo_phase_trace.fault_epoch = read_handoff(&pipeline.epoch);
    volatile dcu_pdo_phase_sample_t *sample = phase_current(pdo_phase_trace.fault_epoch);
    if (sample) sample->retx_count = dcu_can_observed_retx_count() - sample_retx_baseline;
    pdo_phase_trace.fault_us = now_us;
    pdo_phase_trace.fault_flags = faults;
#endif
    if ((faults & PDO_PIPELINE_RX_MISSING) && !read_handoff(&handoff.sm2_cycles)) {
        cycle_diagnostics.first_rx_miss_epoch = read_handoff(&handoff.miss_epoch);
        cycle_diagnostics.first_rx_miss_sync_us = read_handoff(&handoff.miss_sync_us);
        cycle_diagnostics.first_rx_miss_last_stage_us = read_handoff(&handoff.miss_last_stage_us);
        cycle_diagnostics.first_rx_miss_stage_busy = read_handoff(&handoff.miss_stage_busy);
        cycle_diagnostics.first_rx_miss_stage_start_us = read_handoff(&handoff.miss_stage_start_us);
    }
    dcu_tx_inhibit();
    if (read_handoff(&pipeline.cyclic_active))
        motor_control_fault_cyclic_feedback((faults & PDO_PIPELINE_CAN_FEEDBACK_MISSING) ?
                                            cycle_diagnostics.missing_can_devices : 0U);
    dcu_cycle_stop_outputs();
    motor_control_cycle_fault();
    runtime.local_sync_fault = true;
    runtime.safeop_error_acknowledged = false;
    ECAT_StateChange(STATE_SAFEOP, ALSTATUSCODE_SYNCERROR);
    return true;
}

static volatile struct {
    uint32_t epoch, missing, budget_us, prepared_us, committed_us, cleaned_us;
} withdrawal_trace __attribute__((section(".fast_ram.bss")));

static void publish_due(void)
{
    const uint32_t epoch = read_handoff(&pipeline.epoch);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    const uint32_t entry = dcu_profile_cycle();
#endif
    uint32_t now_us = dcu_time_now_us();
    if (check_faults(now_us)) return;
    bool withdrawn = false;
    if (!pdo_pipeline_publish_due(&pipeline, now_us)) {
        const uint32_t missing = read_handoff(&pipeline.cyclic_missing);
        if (!missing || read_handoff(&pipeline.published) || !read_handoff(&pipeline.cyclic_active) ||
            read_handoff(&pipeline.cyclic_epoch) != epoch || runtime.processed_epoch != epoch) return;
        // Reserve time for cancellation and a negative acknowledgement, not extra CAN time.
        const uint32_t cutoff = pdo_pipeline_cyclic_deadline(&pipeline, read_handoff(&pipeline.sync_us));
        if (cutoff - now_us > 120U) return;
        withdrawal_trace.epoch = epoch;
        withdrawal_trace.missing = missing;
        withdrawal_trace.budget_us = cutoff - now_us;
        withdrawal_trace.prepared_us = withdrawal_trace.committed_us = withdrawal_trace.cleaned_us = 0;
        if (!motor_control_prepare_missing_input(missing)) return;
        withdrawal_trace.prepared_us = dcu_time_now_us() - now_us;
        cycle_diagnostics.missing_can_devices = missing;
        withdrawn = true;
        pdo_pipeline_update_cyclic(&pipeline, epoch, 0);
        if (!pdo_pipeline_publish_due(&pipeline, dcu_time_now_us())) return;
    }
    uint32_t sync_us = read_handoff(&pipeline.sync_us);
    if (epoch != read_handoff(&pipeline.epoch)) return;
    /* DC carries its processed epoch; SM2 publishes the latest available feedback. */
    const bool sm2 = read_handoff(&handoff.sm2_cycles);
    if (!sm2 && read_handoff(&pipeline.received) && runtime.processed_epoch != epoch)
        return;
    const bool cyclic = !sm2 && read_handoff(&pipeline.cyclic_active) && read_handoff(&pipeline.cyclic_epoch) == epoch;
    const uint32_t deadline = cyclic ? pdo_pipeline_cyclic_deadline(&pipeline, sync_us) :
                                      sync_us + pdo_pipeline_normal_deadline_offset(&pipeline);
#if defined(CONFIG_PDO_PHASE_TRACE)
    volatile dcu_pdo_phase_sample_t *sample = !sm2 ? phase_current(epoch) : NULL;
#endif
    if (motor_control_neutral_feedback_pending()) {
#if defined(CONFIG_PDO_PHASE_TRACE)
        if (sample) {
            ++sample->neutral_wait_checks;
            sample->neutral_last_wait_us = now_us;
        }
#endif
        motor_control_neutral_feedback_deadline();
    }
    /* Do not pop another raw frame before the master has read the last image. */
    if (pipeline.ordered_outputs && raw_pdo.published &&
        !(SWAPWORD(HW_GetALEventRegister()) & PROCESS_INPUT_EVENT)) {
        if (pdo_pipeline_mark_published(&pipeline, epoch, dcu_time_now_us()))
            cycle_diagnostics.published_epoch = epoch;
        return;
    }
    uint32_t offset_us = now_us - sync_us;
    uint32_t release_us = pdo_pipeline_build_offset(&pipeline);
    if (offset_us >= release_us && offset_us - release_us > cycle_diagnostics.publish_start_delay_max_us)
        cycle_diagnostics.publish_start_delay_max_us = offset_us - release_us;
#if defined(CONFIG_PDO_PHASE_TRACE)
    if (sample) sample->publish_begin_us = now_us;
#endif
    if (cyclic) {
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
        dcu_profile_sm3_begin(entry);
#endif
        if (!withdrawn && !motor_control_prepare_cyclic_input()) {
            pdo_pipeline_fault(&pipeline, PDO_PIPELINE_CAN_FEEDBACK_MISSING);
            (void)check_faults(dcu_time_now_us());
            return;
        }
    } else {
        motor_control_prepare_input();
    }
    uint32_t packed_us = dcu_time_now_us();
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    if (cyclic) {
        dcu_profile_sm3_mark(SM3_EXIT);
        dcu_profile_prepare(epoch, packed_us - now_us);
    }
#endif
#if defined(CONFIG_PDO_PHASE_TRACE)
    if (sample) sample->pack_end_us = packed_us;
#endif
    if (packed_us - now_us > cycle_diagnostics.prepare_max_us)
        cycle_diagnostics.prepare_max_us = packed_us - now_us;
    if (check_faults(packed_us) || epoch != read_handoff(&pipeline.epoch))
        return;
#if defined(CONFIG_PDO_PHASE_TRACE)
    if (sample) sample->esc_begin_us = dcu_time_now_us();
#endif
    uint32_t elapsed_ticks = 0;
    if (cyclic) {
        const uint32_t latch_ticks = read_handoff(&pipeline.latch_ticks);
        uint16_t capacity;
        const void *image = dcu_ssc_txpdo_buffer(&capacity);
        // With zero replies SM3 has not been opened. Replace even partially staged
        // measurements, leaving the terminal word to the deadline-checked commit.
        if (!image || capacity < nPdInputSize ||
            (withdrawn && b3BufferMode && (nPdInputSize < 8 ||
             !hw_esc_stage_sm3(epoch, nEscAddrInputData, nPdInputSize, 4,
                               (const uint8_t *)image + 4, nPdInputSize - 4))) ||
            !hw_esc_publish_pdo_before(epoch, nEscAddrInputData, image, nPdInputSize, deadline)) {
            pdo_pipeline_fault(&pipeline, PDO_PIPELINE_TX_LATE);
            (void)check_faults(dcu_time_now_us());
            return;
        }
        elapsed_ticks = dcu_time_ticks() - latch_ticks;
    } else {
        PDO_InputMapping();
        if (pipeline.ordered_outputs) raw_pdo.published = true;
    }
    uint32_t end_us = dcu_time_now_us();
#if defined(CONFIG_PDO_PHASE_TRACE)
    if (sample) sample->esc_end_us = end_us;
#endif
    if (end_us - packed_us > cycle_diagnostics.esc_write_max_us)
        cycle_diagnostics.esc_write_max_us = end_us - packed_us;
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
    if (cyclic) dcu_profile_written(epoch, end_us - packed_us, cycle_diagnostics.esc_write_max_us);
#endif
    if (end_us - now_us > cycle_diagnostics.publish_max_us)
        cycle_diagnostics.publish_max_us = end_us - now_us;
    const bool marked = pdo_pipeline_mark_published(&pipeline, epoch, end_us);
    if (marked) {
        if (withdrawn) {
            withdrawal_trace.committed_us = end_us - now_us;
            motor_control_finish_feedback_withdrawal();
            withdrawal_trace.cleaned_us = dcu_time_now_us() - now_us;
        }
        if (cyclic && !withdrawn) {
            if (!cyclic_latency.count) {
                cyclic_latency.first_epoch = epoch;
                cyclic_latency.min_ticks = elapsed_ticks;
            }
            if (elapsed_ticks < cyclic_latency.min_ticks) cyclic_latency.min_ticks = elapsed_ticks;
            if (elapsed_ticks > cyclic_latency.max_ticks) cyclic_latency.max_ticks = elapsed_ticks;
            cyclic_latency.last_epoch = epoch;
            cyclic_latency.last_sync_us = sync_us;
            cyclic_latency.last_end_us = end_us;
            ++cyclic_latency.count;
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
            uint16_t capacity;
            const void *reference = dcu_ssc_txpdo_buffer(&capacity);
            if (capacity >= nPdInputSize) hw_esc_record_sm3(epoch, reference, nPdInputSize);
#endif
        }
        cycle_diagnostics.published_epoch = epoch;
#if defined(CONFIG_PDO_PHASE_TRACE)
        phase_record_publish(sample, end_us);
#endif
    }
    (void)check_faults(dcu_time_now_us());
}

static void raw_pdo_step(void)
{
    if (runtime.outputs_running && !sm2_configuration_matches()) raw_pdo_fault();
    if (runtime.outputs_running && take(&raw_pdo.fault)) {
        dcu_cycle_stop_outputs();
        motor_control_cycle_fault();
        ECAT_StateChange(STATE_SAFEOP, ALSTATUSCODE_UNSPECIFIEDERROR);
    }
    uint32_t read = read_handoff(&raw_pdo.read);
    if (runtime.outputs_running && !runtime.command_pending && read != read_handoff(&raw_pdo.write)) {
        motor_control_output(raw_pdo.image[read % DCU_RAW_PDO_QUEUE_DEPTH]);
        write_handoff(&raw_pdo.read, read + 1U);
        runtime.command_pending = true;
    }
    if (motor_control_process(dcu_time_now_us())) runtime.command_pending = false;
    write_handoff(&raw_pdo.worker_us, dcu_time_now_us());
    if (bEcatInputUpdateRunning) {
        const bool free = !raw_pdo.published || (SWAPWORD(HW_GetALEventRegister()) & PROCESS_INPUT_EVENT);
        /* A real RX can replace an unread heartbeat, never an unread CAN frame. */
        if ((free || !raw_pdo.has_frame) && motor_control_prepare_event_input(free, &raw_pdo.has_frame)) {
            PDO_InputMapping();
            raw_pdo.published = true;
        }
    }
}

bool dcu_cycle_can_preload(uint32_t image_sequence)
{
    return read_handoff(&pipeline.ready) < PDO_PIPELINE_SLOT_COUNT &&
           read_handoff(&handoff.stage_sequence) == image_sequence;
}

// Do not begin a background pass between a completed motor preview and an
// imminent latch. Interrupts stay enabled; there is at most one wait per new
// image, never longer in worker CPU time than one normal polling interval.
static DCU_FAST_CODE void handoff_prepared_preview(void)
{
    if (!read_handoff(&pipeline.published) || runtime.command_pending ||
        !dcu_cycle_can_preload(runtime.preview_sequence) || read_handoff(&pipeline.faults)) return;
    const uint32_t ticks_per_us = dcu_time_tick_hz() / 1000000U;
    const uint32_t due = read_handoff(&pipeline.latch_ticks) + pipeline.period_us * ticks_per_us;
    const uint32_t begin = dcu_time_ticks();
    const uint32_t budget = DCU_WORKER_PERIOD_US * ticks_per_us;
    if (!ticks_per_us || (uint32_t)(due - begin) > budget) return;
    dcu_profile_work(WORK_HANDOFF);
    while (dcu_cycle_can_preload(runtime.preview_sequence) && !read_handoff(&pipeline.faults) &&
           dcu_time_ticks() - begin < budget) {}
}

static bool preview_ready_sm2(void)
{
    if (!runtime.outputs_running || read_handoff(&handoff.sm2_cycles) ||
        read_handoff(&pipeline.ready) >= PDO_PIPELINE_SLOT_COUNT ||
        runtime.preview_sequence == read_handoff(&handoff.stage_sequence)) return false;
    uint8_t *image = motor_control_preview_buffer(pipeline.output_size);
    if (!image) return false;
    // Only the PDI producer can recycle or write the image. Sync0 remains unmasked.
    intc_m_disable_irq(IRQn_ESC);
    const uint32_t index = read_handoff(&pipeline.ready);
    if (index < PDO_PIPELINE_SLOT_COUNT) {
        runtime.preview_sequence = pipeline.slot[index].sequence;
        memcpy(image, pipeline.slot[index].data, pipeline.output_size);
    }
    intc_m_enable_irq_with_priority(IRQn_ESC, DCU_IRQ_PDI_PRIORITY);
    if (index < PDO_PIPELINE_SLOT_COUNT) {
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
        preview_begin_us = dcu_time_now_us();
#endif
        dcu_profile_work(WORK_PREVIEW);
        const bool prepared = motor_control_preview(runtime.preview_sequence);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
        preview_eligible = prepared;
        preview_end_us = dcu_time_now_us();
#endif
        // Sync0 can consume ready while we prepare this private copy. The acquired
        // generation and complete wire image, not the next ready image, decide reuse.
        runtime.preview_complete = prepared;
        if (prepared) handoff_prepared_preview();
        return prepared;
    }
    return false;
}

DCU_FAST_CODE dcu_cycle_work_t dcu_cycle_service_pdo_can(uint32_t start)
{
    dcu_profile_wake_mark(WAKE_SERVICE);
    dcu_profile_work(WORK_PDO);
    if (raw_pdo.configured) {
        raw_pdo_step();
        return DCU_CYCLE_ALLOW_SSC;
    }
    const bool sm2 = read_handoff(&handoff.sm2_cycles);
    const uint32_t current_epoch = read_handoff(&pipeline.epoch);
    if (!sm2 && runtime.outputs_running && read_handoff(&pipeline.cyclic_active) &&
        read_handoff(&pipeline.cyclic_epoch) == current_epoch && !read_handoff(&pipeline.published)) {
        if (!check_faults(start)) {
            (void)motor_control_process(start);
            pdo_pipeline_update_cyclic(&pipeline, current_epoch, motor_control_cyclic_feedback_missing());
            publish_due();
        }
        if (runtime.outputs_running && !read_handoff(&pipeline.published)) return DCU_CYCLE_SERVICE_AGAIN;
        return DCU_CYCLE_ALLOW_SSC;
    }
    // A new SM2 image has a limited lead over Sync0. Keep open feedback and
    // already latched commands first, but do not wait for ordinary SSC work.
    if (!sm2 && !runtime.command_pending && read_handoff(&pipeline.published) &&
        read_handoff(&pipeline.latched) >= PDO_PIPELINE_SLOT_COUNT && !read_handoff(&pipeline.faults) &&
        preview_ready_sm2()) {
        if (read_handoff(&pipeline.latched) < PDO_PIPELINE_SLOT_COUNT) return DCU_CYCLE_SERVICE_AGAIN;
        dcu_profile_work(WORK_PDO);
        start = dcu_time_now_us();
    }
    dcu_profile_wake_mark(WAKE_CONFIG_BEGIN);
    if (runtime.outputs_running && !cycle_configuration_matches())
        pdo_pipeline_fault(&pipeline, PDO_PIPELINE_CONFIG_CHANGED);
    dcu_profile_wake_mark(WAKE_CONFIG_END);
    uint32_t count = take(&handoff.sync0_pending);
    cycle_diagnostics.sync0_count += count;
    if (count) {
        if (count > 1 && runtime.outputs_running)
            pdo_pipeline_fault(&pipeline, PDO_PIPELINE_RX_OVERRUN);
        /* SSC Sync and watchdog handlers share this task, never preempt each other. */
        Sync0_Isr();
    }
    if (take(&handoff.sync1_pending))
        Sync1_Isr();

    dcu_profile_wake_mark(WAKE_SSC_END);
    (void)check_faults(start);
    dcu_profile_wake_mark(WAKE_CHECKED);
    pdo_pipeline_view_t view;
    if (pdo_pipeline_acquire(&pipeline, &view)) {
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
        const uint32_t latch_ticks = read_handoff(&pipeline.latch_ticks);
#endif
        if (runtime.outputs_running && view.epoch == __atomic_load_n(&pipeline.epoch, __ATOMIC_ACQUIRE)) {
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
            memcpy(&profile_wire_sequence, view.data, sizeof(profile_wire_sequence));
            profile_sync_us = view.sync_us;
            if (!sm2) dcu_profile_dispatch_begin(view.epoch, profile_wire_sequence, latch_ticks, view.ready_us, view.sync_us);
#endif
            if (!sm2) record_timing(&view);
            const uint32_t cutoff_us = view.sync_us + pdo_pipeline_build_offset(&pipeline);
            motor_control_set_neutral_window(sm2 ? 0U : pipeline.period_ns, cutoff_us);
            motor_control_set_cyclic_feedback_window(sm2 ? 0U : pipeline.period_us,
                                                    pdo_pipeline_cyclic_deadline(&pipeline, view.sync_us));
#if defined(CONFIG_PDO_PHASE_TRACE)
            volatile dcu_pdo_phase_sample_t *sample = sm2 ? NULL : phase_record_latch(&view, start);
            uint32_t output_begin_us = sample ? dcu_time_now_us() : 0U;
#endif
            const bool same_image = !sm2 && runtime.preview_complete && runtime.preview_sequence == view.sequence;
            const bool matched = motor_control_latched_output(view.data, same_image);
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
            if (!sm2) dcu_profile_dispatch_mark(DISPATCH_DECODED);
            candidate_trace = (preview_trace_t){view.epoch, profile_wire_sequence, view.sequence,
                view.ready_us, view.sync_us, runtime.preview_sequence, preview_begin_us, preview_end_us, start,
                runtime.preview_sequence != view.sequence ? PREVIEW_NOT_SEEN :
                !preview_eligible ? PREVIEW_SKIPPED : !runtime.preview_complete ? PREVIEW_SUPERSEDED :
                !matched ? PREVIEW_IMAGE_CHANGED : PREVIEW_IMAGE_MATCHED};
#else
            (void)matched;
#endif
            runtime.preview_complete = false;
#if defined(CONFIG_PDO_PHASE_TRACE)
            if (sample) {
                uint32_t output_end_us = dcu_time_now_us();
                sample->output_begin_us = output_begin_us;
                sample->output_end_us = output_end_us;
                sample->command_after_release_us = phase_command_after_release(sample, output_begin_us,
                                                                                output_end_us);
            }
#endif
            runtime.pending_epoch = view.epoch;
            runtime.command_pending = true;
            cycle_diagnostics.latched_sequence = view.sequence;
        }
        pdo_pipeline_release(&pipeline, &view);
    }
    uint32_t process_us;
    if (!sm2 && runtime.command_pending && runtime.pending_epoch == read_handoff(&pipeline.epoch)) {
        // This epoch cannot publish until the command is processed; keep the fresh fault check.
        process_us = dcu_time_now_us();
        (void)check_faults(process_us);
    } else {
        if (!sm2) publish_due();
        process_us = dcu_time_now_us();
    }
#if defined(CONFIG_PDO_PHASE_TRACE)
    volatile dcu_pdo_phase_sample_t *sample = !sm2 && runtime.command_pending ?
                                             phase_current(runtime.pending_epoch) : NULL;
    uint32_t process_begin_us = sample ? dcu_time_now_us() : 0U;
#endif
    if (!runtime.command_pending) dcu_profile_work(WORK_IDLE_GATEWAY);
    const bool processed = motor_control_process(process_us);
    dcu_profile_work(WORK_PDO);
#if defined(CONFIG_PDO_PHASE_TRACE)
    if (sample) {
        uint32_t process_end_us = dcu_time_now_us();
        sample->process_us += process_end_us - process_begin_us;
        ++sample->process_calls;
        sample->command_after_release_us += phase_command_after_release(sample, process_begin_us, process_end_us);
        if (processed) sample->command_done_us = process_end_us;
    }
#endif
    if (processed && runtime.command_pending) {
        runtime.processed_epoch = runtime.pending_epoch;
        runtime.command_pending = false;
        if (!sm2 && motor_control_cyclic_feedback_required()) {
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
            dcu_profile_select(runtime.processed_epoch, profile_sync_us, profile_wire_sequence,
                               cycle_diagnostics.prepare_max_us, cycle_diagnostics.esc_write_max_us);
            if (!preview_shot.epoch) preview_shot = candidate_trace;
#endif
            pdo_pipeline_update_cyclic(&pipeline, runtime.processed_epoch, motor_control_cyclic_feedback_missing());
        }
    }
    publish_due();
    if (!sm2 && runtime.outputs_running && read_handoff(&pipeline.cyclic_active) &&
        read_handoff(&pipeline.cyclic_epoch) == read_handoff(&pipeline.epoch) && !read_handoff(&pipeline.published))
        return DCU_CYCLE_SERVICE_AGAIN;
    return DCU_CYCLE_ALLOW_SSC;
}

void dcu_cycle_service_ethercat_al(void)
{
    if (!raw_pdo.configured && !read_handoff(&handoff.sm2_cycles)) {
        (void)preview_ready_sm2();
        if (runtime.outputs_running && read_handoff(&pipeline.latched) < PDO_PIPELINE_SLOT_COUNT) {
            // One intervening latch gets its normal bounded feedback window before SSC maintenance.
            while (dcu_cycle_service_pdo_can(dcu_time_now_us()) == DCU_CYCLE_SERVICE_AGAIN) {}
        }
    }
    dcu_profile_work(WORK_AL_TIMER);
    uint32_t ticks = take(&handoff.timer_pending);
    if (ticks > DCU_MAX_DEFERRED_SSC_TICKS) {
        if (runtime.outputs_running && !raw_pdo.configured)
            pdo_pipeline_fault(&pipeline, PDO_PIPELINE_SYNC_LOST);
        ticks = DCU_MAX_DEFERRED_SSC_TICKS;
    }
    bool update_idle_input = ticks != 0U;
    while (ticks--)
        ECAT_CheckTimer();
    dcu_profile_work(WORK_AL_MAIN);
    MainLoop();
    dcu_profile_work(WORK_AL_RECOVERY);
    service_local_sync_recovery();
    if (!runtime.outputs_running && update_idle_input) {
        if (!raw_pdo.configured) motor_control_prepare_input();
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
        if (!raw_pdo.configured && nAlStatus == STATE_PREOP && !bEcatWaitForAlControlRes &&
            !bEcatInputUpdateRunning)
            dcu_profile_preop();
#endif
        if (runtime.configured && !raw_pdo.configured && read_handoff(&handoff.sm2_cycles) && bEcatInputUpdateRunning)
            PDO_InputMapping();
#if defined(ESC_EEPROM_EMULATION) && ESC_EEPROM_EMULATION
        /* A Store request deferred in SAFEOP/OP must still reach flash once
         * PREOP/INIT maintenance resumes. The port enforces the state gate. */
        ecat_flash_eeprom_flush();
#endif
    }
    if (!raw_pdo.configured) (void)check_faults(dcu_time_now_us());
}

void dcu_cycle_record_worker_duration(uint32_t start_us)
{
    uint32_t duration = dcu_time_now_us() - start_us;
    if (duration > cycle_diagnostics.worker_max_us)
        cycle_diagnostics.worker_max_us = duration;
}

DCU_FAST_CODE bool dcu_cyclic_tx_window_current(uint32_t cutoff_us)
{
    return read_handoff(&pipeline.enabled) && !read_handoff(&pipeline.faults) &&
           !read_handoff(&pipeline.published) &&
           pdo_pipeline_cyclic_deadline(&pipeline, read_handoff(&pipeline.sync_us)) == cutoff_us;
}

DCU_FAST_CODE void dcu_cycle_watchdog_isr(void)
{
    /* Independent of task progress; never mutate SSC or motor objects here. */
    const uint32_t now_us = dcu_time_now_us();
    if (read_handoff(&raw_pdo.enabled)) {
        if (now_us - read_handoff(&raw_pdo.worker_us) >= read_handoff(&raw_pdo.lease_us))
            raw_pdo_fault();
        return;
    }
    check_sm2_gap(now_us);
    if (__atomic_load_n(&pipeline.enabled, __ATOMIC_ACQUIRE) &&
        pdo_pipeline_check(&pipeline, now_us)) {
        dcu_tx_inhibit();
        for (unsigned c = 0; c < DCU_CAN_BUS_COUNT; ++c)
            dcu_can_cancel_from_isr(c);
    }
}
