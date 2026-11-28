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

DCU_FAST_CODE void dcu_profile_irq(unsigned source, uint32_t epoch, uint32_t elapsed)
{
    if (!epoch) return;
    volatile irq_stat_t *row = &irq_profile[epoch & 1U][source];
    if (row->epoch != epoch) *row = (irq_stat_t){.epoch = epoch};
    ++row->count;
    row->total_cycles += elapsed;
    if (elapsed > row->max_cycles) row->max_cycles = elapsed;
}

DCU_FAST_CODE void dcu_profile_mtimer_end(uint32_t epoch, uint32_t elapsed)
{
    dcu_profile_irq(PROFILE_MTIMER, epoch, elapsed);
}

DCU_FAST_CODE void dcu_profile_sync(uint32_t epoch)
{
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
    preop_profile.done = 1;
}
