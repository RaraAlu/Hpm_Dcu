#ifndef DCU_IRQ_CYCLE_PROFILE_H
#define DCU_IRQ_CYCLE_PROFILE_H

#if defined(CONFIG_IRQ_CYCLE_PROFILE)
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

enum dcu_profile_source {
    PROFILE_SYNC0, PROFILE_PDI, PROFILE_ECAT_MS, PROFILE_GPTMR2,
    PROFILE_GPTMR2_PERIODIC, PROFILE_GPTMR2_GAP, PROFILE_MCAN0,
    PROFILE_MCAN1, PROFILE_MCAN2, PROFILE_MCAN3, PROFILE_MTIMER, PROFILE_SOURCE_COUNT
};
extern volatile uint32_t dcu_profile_epoch;
static inline uint32_t dcu_profile_cycle(void)
{
    uint32_t value;
    __asm volatile("csrr %0, mcycle" : "=r"(value) :: "memory");
    return value;
}
static inline uint32_t dcu_profile_instret(void)
{
    uint32_t value;
    __asm volatile("csrr %0, minstret" : "=r"(value) :: "memory");
    return value;
}
void dcu_profile_irq(unsigned source, uint32_t epoch, uint32_t begin, uint32_t end);
enum dcu_feedback_mark { FEEDBACK_BEGIN, DRIVER_BEGIN, DRIVER_END, FEEDBACK_END, FEEDBACK_MARKS };
void dcu_profile_feedback_begin(unsigned device, unsigned bus, uint32_t id, uint32_t command);
void dcu_profile_feedback_mark(unsigned mark);
enum dcu_sm3_mark { SM3_ENTRY, SM3_GATEWAY_BEGIN, SM3_GATEWAY_END, SM3_BOARD_END, SM3_CHANNELS_END, SM3_EXIT, SM3_MARKS };
void dcu_profile_sm3_begin(uint32_t entry);
void dcu_profile_sm3_mark(unsigned mark);
enum dcu_preview_boundary { PREVIEW_DECODED, PREVIEW_ENCODED, PREVIEW_LOADED };
void dcu_profile_preview_begin(uint32_t command, uint32_t image);
void dcu_profile_preview_mark(unsigned boundary);
void dcu_profile_preview_write(unsigned bus, uint32_t begin, uint32_t end);
void dcu_profile_preview_time(uint32_t elapsed, bool direct, uint32_t span_ticks);
enum dcu_dispatch_boundary {
    DISPATCH_ACQUIRED, DISPATCH_DECODED, DISPATCH_ACCEPTED, DISPATCH_STAGING,
    DISPATCH_REQUEST_BASE, DISPATCH_GATEWAY = DISPATCH_REQUEST_BASE + 4,
    DISPATCH_STARTUP_CHECKED, DISPATCH_TAIL_FILL, DISPATCH_BOUNDARIES
};
void dcu_profile_dispatch_begin(uint32_t epoch, uint32_t sequence, uint32_t latch_ticks,
                                uint32_t ready_us, uint32_t sync_us);
void dcu_profile_dispatch_mark(unsigned boundary);
enum dcu_path_mark {
    PATH_ACQUIRE, PATH_MATCH, PATH_GATEWAY, PATH_CLOCK, PATH_LEASE, PATH_HEALTH,
    PATH_STEP, PATH_STARTUP, PATH_SESSION, PATH_ACCEPT, PATH_TIMEOUTS, PATH_PLAN,
    PATH_STAGED, PATH_CAN0, PATH_CAN1, PATH_CAN2, PATH_CAN3, PATH_COUNT
};
void dcu_profile_path(unsigned mark);
void dcu_profile_sync(uint32_t epoch);
enum dcu_wake_boundary {
    WAKE_REQUEST, WAKE_IRQ_ACK, WAKE_NOTIFY, WAKE_TASK, WAKE_SERVICE,
    WAKE_CONFIG_BEGIN, WAKE_CONFIG_END, WAKE_SSC_END, WAKE_CHECKED, WAKE_BOUNDARIES
};
void dcu_profile_wake_mark(unsigned boundary);
enum dcu_worker_phase {
    WORK_WAIT, WORK_WAKE_CLOCK, WORK_PDO, WORK_PREVIEW, WORK_HANDOFF, WORK_IDLE_GATEWAY,
    WORK_AL_ENTRY, WORK_AL_TIMER, WORK_AL_MAIN, WORK_AL_RECOVERY, WORK_HOUSEKEEPING,
    WORK_BUS0, WORK_BUS1, WORK_BUS2, WORK_BUS3
};
void dcu_profile_work(unsigned phase);
void dcu_profile_current(bool worker);
void dcu_profile_select(uint32_t epoch, uint32_t sync_us, uint32_t sequence, uint32_t prepare_max, uint32_t write_max);
void dcu_profile_stop(void);
void dcu_profile_prepare(uint32_t epoch, uint32_t us);
void dcu_profile_written(uint32_t epoch, uint32_t us, uint32_t write_max);
enum dcu_profile_operation {
    BENCH_LOOP, BENCH_NOW_US, BENCH_NOW_MS, BENCH_IR, BENCH_ATB, BENCH_TS_SEL,
    BENCH_MESSAGE_RAM, BENCH_ESC_WRITE, BENCH_DECODE, BENCH_STAGE, BENCH_COUNT
};
typedef struct { uint32_t cycles, instructions; } dcu_profile_stamp_t;
static inline dcu_profile_stamp_t dcu_profile_stamp(void)
{
    dcu_profile_stamp_t stamp;
    stamp.cycles = dcu_profile_cycle();
    stamp.instructions = dcu_profile_instret();
    return stamp;
}
void dcu_profile_result(unsigned operation, dcu_profile_stamp_t start, unsigned count, uint32_t value);
void dcu_profile_preop(void);
bool dcu_profile_can_idle(unsigned *first_bus);
void dcu_profile_can_bench(unsigned bus);
void dcu_profile_motor_bench(void);
#if defined(CONFIG_PREOP_ACK1_REPLAY)
void dcu_profile_ack1_replay(void);
extern volatile uint32_t ack1_recording;
#endif
bool dcu_profile_stage_bench(unsigned device);

#define DCU_PROFILE_BEGIN() const uint32_t profile_start = dcu_profile_cycle(); \
                            const uint32_t profile_epoch = dcu_profile_epoch
#define DCU_PROFILE_END(source) dcu_profile_irq(source, profile_epoch, profile_start, dcu_profile_cycle())
#ifdef __cplusplus
}
#endif
#else
#define dcu_profile_feedback_begin(device, bus, id, command) ((void)0)
#define dcu_profile_feedback_mark(mark) ((void)0)
#define dcu_profile_sm3_mark(mark) ((void)0)
#define dcu_profile_path(mark) ((void)0)
#define dcu_profile_work(phase) ((void)0)
#define dcu_profile_wake_mark(boundary) ((void)0)
#define DCU_PROFILE_BEGIN() ((void)0)
#define DCU_PROFILE_END(source) ((void)0)
#endif
#endif
