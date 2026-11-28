#ifndef DCU_CYCLE_TIMERS_H
#define DCU_CYCLE_TIMERS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Once after board clocks are configured, before CAN IRQs or the worker.
 * MCHTMR stays free-running; this never resets the FreeRTOS time source. */
bool dcu_timebase_init(void);
void dcu_worker_timer_start(void);
bool dcu_worker_timer_ack(void);
void dcu_wake_latched_worker(void);
bool dcu_latch_wake_ack(void);
bool dcu_can_wake_timer_ack(void);

#ifdef __cplusplus
}
#endif

#endif
