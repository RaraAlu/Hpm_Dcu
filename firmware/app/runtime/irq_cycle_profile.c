#include "irq_cycle_profile.h"
#include "cycle_config.h"
#include "hpm_clock_drv.h"
#include "realtime_port.h"
#include "board.h"

#define PROFILE_RAM __attribute__((section(".noncacheable.bss")))
typedef struct { uint32_t epoch, count, total_cycles, max_cycles; } irq_stat_t;
typedef struct { uint32_t count, cycles, instructions, value; } bench_result_t;

/* Each source has one non-reentrant writer. Epoch tags avoid clearing a table
 * in Sync0. An interrupted handler belongs to its entry epoch. */
static volatile irq_stat_t irq_profile[2][PROFILE_SOURCE_COUNT] PROFILE_RAM;
volatile uint32_t dcu_profile_epoch;
static volatile struct {
    uint32_t epoch, sync_us, sequence, prepare_max_us, esc_write_max_us;
    uint32_t prepared, prepare_us, written, esc_us;
} profile_shot PROFILE_RAM;
static volatile struct {
    uint32_t done, cpu_hz, bus, esc_offset;
    bench_result_t operations[BENCH_COUNT];
} preop_profile PROFILE_RAM;

/* Single worker timeline. Interrupts only append intervals, which the reader
 * unions offline so nested interrupts are not charged twice. */
enum { GAP_EVENTS = 24, GAP_WORK = 16, GAP_CONTEXT = 48 };
typedef struct {
    uint32_t epoch, begin, end, phase, current, count;
    uint32_t events[GAP_EVENTS][3];
} wake_gap_t;
static volatile struct {
    uint32_t command, image, start, ends[3], count;
    uint32_t writes[4][2], intervals[32][3];
    uint32_t timestamps, direct_reads, sampling_cycles, anchor_span_ticks, machine_hz;
    uint32_t dispatch_epoch, dispatch_command, dispatch_hz, latch_ticks, dispatch_mask;
    uint32_t dispatch_ticks[DISPATCH_BOUNDARIES];
    uint32_t wake_mask, wake_ticks[WAKE_BOUNDARIES];
    wake_gap_t gaps[2]; // Selected epoch and its predecessor; never copy a trace before TX.
    struct {
        uint32_t mask, marks[PATH_COUNT], count, irq[GAP_EVENTS][3];
    } path;
} preview_phases PROFILE_RAM;
static uint32_t path_epoch;

/* Worker-owned markers; only ISR exits append intervals. The reader clips
 * intervals to the marker pair and removes nesting, including mcycle wrap. */
enum { FEEDBACK_RECORDS = 32, FEEDBACK_IRQS = 96 };
static volatile struct {
    uint32_t epoch, command, count;
    struct { uint32_t bus, id, mask, ticks[FEEDBACK_MARKS]; } motors[FEEDBACK_RECORDS];
    uint32_t irq[FEEDBACK_IRQS][3];
} feedback_profile PROFILE_RAM;
static uint32_t feedback_open;
#if defined(CONFIG_PREOP_ACK1_REPLAY)
volatile uint32_t ack1_recording;
static volatile struct {
    uint32_t count, spans[128][3];
} ack1_irq PROFILE_RAM;
#endif
static volatile struct {
    uint32_t epoch, command, mask, ticks[SM3_MARKS];
} sm3_phases PROFILE_RAM;

DCU_FAST_CODE void dcu_profile_sm3_mark(unsigned mark)
{
    if (!sm3_phases.epoch || sm3_phases.epoch != dcu_profile_epoch) return;
    sm3_phases.ticks[mark] = dcu_profile_cycle();
    sm3_phases.mask |= 1U << mark;
}

DCU_FAST_CODE void dcu_profile_sm3_begin(uint32_t entry)
{
    if (sm3_phases.epoch || !feedback_profile.epoch || feedback_profile.epoch != dcu_profile_epoch) return;
    sm3_phases.epoch = feedback_profile.epoch;
    sm3_phases.command = feedback_profile.command;
    sm3_phases.ticks[SM3_ENTRY] = entry;
    sm3_phases.mask = 1U << SM3_ENTRY;
    dcu_profile_sm3_mark(SM3_GATEWAY_BEGIN);
}

DCU_FAST_CODE void dcu_profile_feedback_mark(unsigned mark)
{
    unsigned open = __atomic_load_n(&feedback_open, __ATOMIC_RELAXED);
    if (!open) return;
    const unsigned i = open - 1U;
    feedback_profile.motors[i].ticks[mark] = dcu_profile_cycle();
    feedback_profile.motors[i].mask |= 1U << mark;
    if (mark == FEEDBACK_END) __atomic_store_n(&feedback_open, 0U, __ATOMIC_RELEASE);
}

DCU_FAST_CODE void dcu_profile_feedback_begin(unsigned device, unsigned bus, uint32_t id, uint32_t command)
{
    const uint32_t epoch = dcu_profile_epoch;
    if (!epoch || preview_phases.dispatch_epoch != epoch || preview_phases.dispatch_command != command ||
        device >= FEEDBACK_RECORDS || feedback_profile.motors[device].mask) return;
    if (feedback_profile.epoch && (feedback_profile.epoch != epoch || feedback_profile.command != command)) return;
    feedback_profile.epoch = epoch;
    feedback_profile.command = command;
    feedback_profile.motors[device].bus = bus;
    feedback_profile.motors[device].id = id;
    __atomic_store_n(&feedback_open, device + 1U, __ATOMIC_RELEASE);
    dcu_profile_feedback_mark(FEEDBACK_BEGIN);
}

DCU_FAST_CODE void dcu_profile_path(unsigned mark)
{
    if (!path_epoch || path_epoch != dcu_profile_epoch) return;
    const uint32_t bit = 1U << mark;
    if (!(preview_phases.path.mask & bit)) {
        preview_phases.path.marks[mark] = dcu_profile_cycle();
        preview_phases.path.mask |= bit;
    }
}
static uint32_t gap_epoch;
static volatile uint32_t worker_phase, worker_current;

static inline void gap_event(unsigned kind, uint32_t begin, uint32_t end)
{
    uint32_t e = __atomic_load_n(&gap_epoch, __ATOMIC_ACQUIRE);
    if (!e) return;
    volatile wake_gap_t *g = &preview_phases.gaps[e & 1U];
    unsigned i = __atomic_fetch_add(&g->count, 1U, __ATOMIC_RELAXED);
    if (i < GAP_EVENTS) {
        g->events[i][0] = kind;
        g->events[i][1] = begin;
        g->events[i][2] = end;
    }
}

DCU_FAST_CODE void dcu_profile_work(unsigned phase)
{
    worker_phase = phase;
    if (__atomic_load_n(&gap_epoch, __ATOMIC_RELAXED)) {
        const uint32_t now = dcu_profile_cycle();
        gap_event(GAP_WORK + phase, now, now);
    }
}

void dcu_profile_current(bool worker)
{
    worker_current = worker;
    if (__atomic_load_n(&gap_epoch, __ATOMIC_RELAXED)) {
        const uint32_t now = dcu_profile_cycle();
        gap_event(GAP_CONTEXT + worker, now, now);
    }
}
// Each boundary has one writing context. Join by epoch, not by the most recent IRQ.
static volatile struct { uint32_t epoch, ticks; } wake_marks[WAKE_BOUNDARIES];

DCU_FAST_CODE void dcu_profile_wake_mark(unsigned boundary)
{
    const uint32_t epoch = dcu_profile_epoch;
    if (!epoch || wake_marks[boundary].epoch == epoch) return;
    const uint32_t ticks = dcu_time_ticks();
    if (epoch != dcu_profile_epoch) return;
    wake_marks[boundary].ticks = ticks;
    wake_marks[boundary].epoch = epoch;
    volatile wake_gap_t *g = &preview_phases.gaps[epoch & 1U];
    if (boundary == WAKE_NOTIFY && !profile_shot.epoch && wake_marks[WAKE_SERVICE].epoch != epoch) {
        g->epoch = epoch;
        g->begin = dcu_profile_cycle();
        g->phase = worker_phase;
        g->current = worker_current;
        g->end = g->count = 0;
        __atomic_store_n(&gap_epoch, epoch, __ATOMIC_RELEASE);
    } else if (boundary == WAKE_SERVICE && __atomic_load_n(&gap_epoch, __ATOMIC_ACQUIRE) == epoch) {
        g->end = dcu_profile_cycle();
        __atomic_store_n(&gap_epoch, 0U, __ATOMIC_RELEASE);
    }
}
static uint32_t preview_open;
/* The diagnostic shot freezes this ring before later idle PDOs can replace
 * the ten predecessors. Join to RK acknowledgements by command AND epoch. */
static volatile struct {
    uint32_t epoch, command, ready_us, sync_us, acquire_ticks;
} warmup_latches[16] PROFILE_RAM;
static volatile uint32_t warmup_clock PROFILE_RAM;

void dcu_profile_dispatch_begin(uint32_t epoch, uint32_t command, uint32_t latch_ticks,
                                uint32_t ready_us, uint32_t sync_us)
{
    if (profile_shot.epoch) return;
    preview_phases.dispatch_epoch = epoch;
    preview_phases.dispatch_command = command;
    preview_phases.dispatch_hz = warmup_clock;
    preview_phases.latch_ticks = latch_ticks;
    preview_phases.dispatch_mask = 0;
    __atomic_store_n(&path_epoch, 0U, __ATOMIC_RELEASE);
    preview_phases.path.mask = preview_phases.path.count = 0;
    __atomic_store_n(&path_epoch, epoch, __ATOMIC_RELEASE);
    dcu_profile_dispatch_mark(DISPATCH_ACQUIRED);
    if (preview_phases.dispatch_mask & (1U << DISPATCH_ACQUIRED)) {
        const unsigned i = epoch % 16U;
        warmup_latches[i].command = command;
        warmup_latches[i].ready_us = ready_us;
        warmup_latches[i].sync_us = sync_us;
        warmup_latches[i].acquire_ticks = preview_phases.dispatch_ticks[DISPATCH_ACQUIRED];
        warmup_latches[i].epoch = epoch;
    }
}

DCU_FAST_CODE void dcu_profile_dispatch_mark(unsigned boundary)
{
    if (profile_shot.epoch || preview_phases.dispatch_epoch != dcu_profile_epoch) return;
    const uint32_t bit = 1U << boundary;
    if (!(preview_phases.dispatch_mask & bit)) {
        preview_phases.dispatch_ticks[boundary] = dcu_time_ticks() - preview_phases.latch_ticks;
        preview_phases.dispatch_mask |= bit;
        static const unsigned char path[] = {PATH_ACQUIRE, PATH_MATCH, PATH_ACCEPT, PATH_PLAN,
            PATH_CAN0, PATH_CAN1, PATH_CAN2, PATH_CAN3, PATH_GATEWAY, PATH_STARTUP};
        if (boundary < sizeof(path)) dcu_profile_path(path[boundary]);
        else if (boundary == DISPATCH_TAIL_FILL) __atomic_store_n(&path_epoch, 0U, __ATOMIC_RELEASE);
    }
}

void dcu_profile_preview_begin(uint32_t command, uint32_t image)
{
    if (profile_shot.epoch) return;
    preview_phases.command = command;
    preview_phases.image = image;
    preview_phases.count = 0;
    preview_phases.timestamps = preview_phases.direct_reads = preview_phases.sampling_cycles = 0;
    preview_phases.anchor_span_ticks = 0;
    preview_phases.machine_hz = dcu_time_tick_hz();
    for (unsigned bus = 0; bus < 4; ++bus)
        preview_phases.writes[bus][0] = preview_phases.writes[bus][1] = 0;
    __atomic_store_n(&preview_open, 1U, __ATOMIC_RELEASE);
    preview_phases.start = dcu_profile_cycle();
}

void dcu_profile_preview_mark(unsigned boundary)
{
    if (!__atomic_load_n(&preview_open, __ATOMIC_ACQUIRE)) return;
    preview_phases.ends[boundary] = dcu_profile_cycle();
    if (boundary == PREVIEW_LOADED) __atomic_store_n(&preview_open, 0U, __ATOMIC_RELEASE);
}

void dcu_profile_preview_write(unsigned bus, uint32_t begin, uint32_t end)
{
    if (__atomic_load_n(&preview_open, __ATOMIC_ACQUIRE)) {
        preview_phases.writes[bus][0] = begin;
        preview_phases.writes[bus][1] = end;
    }
}

void dcu_profile_preview_time(uint32_t elapsed, bool direct, uint32_t span_ticks)
{
    if (!__atomic_load_n(&preview_open, __ATOMIC_ACQUIRE)) return;
    ++preview_phases.timestamps;
    preview_phases.direct_reads += direct;
    preview_phases.sampling_cycles += elapsed;
    preview_phases.anchor_span_ticks = span_ticks;
}

DCU_FAST_CODE void dcu_profile_irq(unsigned source, uint32_t epoch, uint32_t begin, uint32_t end)
{
#if defined(CONFIG_PREOP_ACK1_REPLAY)
    if (ack1_recording && source != PROFILE_GPTMR2_PERIODIC && source != PROFILE_GPTMR2_GAP) {
        unsigned i = __atomic_fetch_add(&ack1_irq.count, 1U, __ATOMIC_RELAXED);
        if (i < 128) {
            ack1_irq.spans[i][0] = source;
            ack1_irq.spans[i][1] = begin;
            ack1_irq.spans[i][2] = end;
        }
    }
#endif
    if (epoch && feedback_profile.epoch == epoch &&
        source != PROFILE_GPTMR2_PERIODIC && source != PROFILE_GPTMR2_GAP) {
        unsigned i = __atomic_fetch_add(&feedback_profile.count, 1U, __ATOMIC_RELAXED);
        if (i < FEEDBACK_IRQS) {
            feedback_profile.irq[i][0] = source;
            feedback_profile.irq[i][1] = begin;
            feedback_profile.irq[i][2] = end;
        }
    }
    if (epoch && __atomic_load_n(&path_epoch, __ATOMIC_ACQUIRE) == epoch &&
        source != PROFILE_GPTMR2_PERIODIC && source != PROFILE_GPTMR2_GAP) {
        unsigned i = __atomic_fetch_add(&preview_phases.path.count, 1U, __ATOMIC_RELAXED);
        if (i < GAP_EVENTS) {
            preview_phases.path.irq[i][0] = source;
            preview_phases.path.irq[i][1] = begin;
            preview_phases.path.irq[i][2] = end;
        }
    }
    if (source != PROFILE_GPTMR2_PERIODIC && source != PROFILE_GPTMR2_GAP)
        gap_event(source, begin, end);
    if (__atomic_load_n(&preview_open, __ATOMIC_ACQUIRE) &&
        source != PROFILE_GPTMR2_PERIODIC && source != PROFILE_GPTMR2_GAP) {
        unsigned i = __atomic_fetch_add(&preview_phases.count, 1U, __ATOMIC_RELAXED);
        if (i < 32) {
            preview_phases.intervals[i][0] = source;
            preview_phases.intervals[i][1] = begin;
            preview_phases.intervals[i][2] = end;
        }
    }
    if (!epoch) return;
    const uint32_t elapsed = end - begin;
    volatile irq_stat_t *row = &irq_profile[epoch & 1U][source];
    if (row->epoch != epoch) *row = (irq_stat_t){.epoch = epoch};
    ++row->count;
    row->total_cycles += elapsed;
    if (elapsed > row->max_cycles) row->max_cycles = elapsed;
}

DCU_FAST_CODE void dcu_profile_mtimer_end(uint32_t epoch, uint32_t begin, uint32_t end)
{
    dcu_profile_irq(PROFILE_MTIMER, epoch, begin, end);
}

DCU_FAST_CODE void dcu_profile_sync(uint32_t epoch)
{
    __atomic_store_n(&gap_epoch, 0U, __ATOMIC_RELEASE);
    dcu_profile_epoch = profile_shot.epoch ? 0U : epoch;
}

void dcu_profile_select(uint32_t epoch, uint32_t sync_us, uint32_t sequence, uint32_t prepare_max, uint32_t write_max)
{
    if (!epoch || profile_shot.epoch) return;
    profile_shot.sync_us = sync_us;
    profile_shot.sequence = sequence;
    profile_shot.prepare_max_us = prepare_max;
    profile_shot.esc_write_max_us = write_max;
    profile_shot.epoch = epoch;
    for (unsigned i = 0; i < WAKE_BOUNDARIES; ++i) {
        const uint32_t ticks = wake_marks[i].ticks - preview_phases.latch_ticks;
        if (wake_marks[i].epoch == epoch && ticks <= preview_phases.dispatch_ticks[DISPATCH_ACQUIRED]) {
            preview_phases.wake_ticks[i] = ticks;
            preview_phases.wake_mask |= 1U << i;
        }
    }
}

void dcu_profile_stop(void) { dcu_profile_epoch = 0; }

void dcu_profile_prepare(uint32_t epoch, uint32_t us)
{
    if (epoch != profile_shot.epoch) return;
    profile_shot.prepared = 1;
    profile_shot.prepare_us = us;
    if (us > profile_shot.prepare_max_us) profile_shot.prepare_max_us = us;
}

void dcu_profile_written(uint32_t epoch, uint32_t us, uint32_t write_max)
{
    if (epoch != profile_shot.epoch) return;
    profile_shot.written = 1;
    profile_shot.esc_us = us;
    profile_shot.esc_write_max_us = write_max;
}

void dcu_profile_result(unsigned op, dcu_profile_stamp_t start, unsigned count, uint32_t value)
{
    const dcu_profile_stamp_t end = dcu_profile_stamp();
    preop_profile.operations[op] = (bench_result_t){count, end.cycles - start.cycles,
        end.instructions - start.instructions, value};
}

void dcu_profile_preop(void)
{
    unsigned bus;
    if (preop_profile.done || !dcu_profile_can_idle(&bus)) return;
    warmup_clock = dcu_time_tick_hz();
    preop_profile.cpu_hz = clock_get_frequency(clock_cpu0);
    preop_profile.bus = bus;
    dcu_profile_stamp_t start = dcu_profile_stamp();
    for (unsigned i = 0; i < 1000; ++i) __asm volatile("" ::: "memory");
    dcu_profile_result(BENCH_LOOP, start, 1000, 0);
    uint32_t value = 0;
    start = dcu_profile_stamp();
    for (unsigned i = 0; i < 1000; ++i) value = dcu_time_now_us();
    dcu_profile_result(BENCH_NOW_US, start, 1000, value);
    start = dcu_profile_stamp();
    for (unsigned i = 0; i < 1000; ++i) value = dcu_time_now_ms();
    dcu_profile_result(BENCH_NOW_MS, start, 1000, value);
    dcu_profile_can_bench(bus);

    /* Last aligned DPRAM word, only if outside all SM ranges (including all
     * three copies of buffered SMs). Never benchmark a mailbox or SM3. */
    const unsigned end = 0x1000U + HPM_ESC->RAM_SIZE * 1024U;
    bool free = end > 0x1000U && end <= 0x10000U && HPM_ESC->SYNCM_NUM <= 8U;
    for (unsigned i = 0; free && i < HPM_ESC->SYNCM_NUM; ++i) {
        const unsigned addr = HPM_ESC->SYNCM[i].PHYSICAL_START_ADDR;
        const unsigned length = HPM_ESC->SYNCM[i].LENGTH;
        if (length && addr < end && addr + 3U * length > end - 4U) free = false;
    }
    if (free) {
        volatile uint32_t *scratch = (volatile uint32_t *)((uintptr_t)HPM_ESC + end - 4U);
        const uint32_t saved = *scratch;
        start = dcu_profile_stamp();
        for (unsigned i = 0; i < 1000; ++i) *scratch = saved;
        __asm volatile("fence iorw, iorw" ::: "memory");
        dcu_profile_result(BENCH_ESC_WRITE, start, 1000, saved);
        preop_profile.esc_offset = end - 4U;
    }
    dcu_profile_motor_bench();
#if defined(CONFIG_PREOP_ACK1_REPLAY)
    dcu_profile_ack1_replay();
#endif
    preop_profile.done = 1;
}
