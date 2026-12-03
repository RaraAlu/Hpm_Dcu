/*
 * Copyright (c) 2024 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include "production_init.h"
#include "ethercat_can_task.h"
#include "runtime/detail/ethercat_can_task_state.h"
#include "realtime_port.h"
#include "irq_cycle_profile.h"

static dcu_ethercat_can_task_state_t ecat_can;
static StaticTask_t probe_tcb;
static StackType_t probe_stack[512];
static TaskHandle_t probe_handle;
static uint32_t probe_enabled, probe_due;
static uint32_t probe_wake_ms;

// Only ecat-can touches device state and CAN queues. Coalesce missed ticks.
static void motor_probe_task(void *unused)
{
    (void)unused;
    uint32_t round = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!__atomic_load_n(&probe_enabled, __ATOMIC_ACQUIRE)) continue;
        if (++round == 0) round = 1;
        __atomic_store_n(&probe_due, round, __ATOMIC_RELEASE);
    }
}

uint32_t dcu_motor_probe_tick(bool enabled)
{
    if (!probe_handle) return false;
    __atomic_store_n(&probe_enabled, enabled, __ATOMIC_RELEASE);
    // The production worker uses the hardware timebase, not the RTOS tick.
    const uint32_t now = dcu_time_now_ms();
    if (enabled && now - probe_wake_ms >= 2U) {
        probe_wake_ms = now;
        xTaskNotifyGive(probe_handle);
        // Only while ungranted. Under heavy SSC maintenance the worker may never block.
        taskYIELD();
    }
    const uint32_t round = __atomic_exchange_n(&probe_due, 0, __ATOMIC_ACQ_REL);
    return enabled ? round : 0;
}
#if defined(CONFIG_IRQ_CYCLE_PROFILE)
void dcu_profile_switched_in(const void *task)
{
    dcu_profile_current(task == ecat_can.handle);
}
#endif
_Static_assert(DCU_WORKER_TASK_PRIORITY < configMAX_PRIORITIES, "ecat-can priority exceeds the ready lists");

int main(void)
{
    if (!dcu_production_boot(DCU_PDO_MOTOR_WITH_RAW)) return 0;

    ecat_can.handle = xTaskCreateStatic(ecat_can_task, "ecat-can", DCU_WORKER_STACK_WORDS, NULL,
                                        DCU_WORKER_TASK_PRIORITY, ecat_can.stack, &ecat_can.tcb);
    configASSERT(ecat_can.handle != NULL);
    probe_handle = xTaskCreateStatic(motor_probe_task, "mit-probe", 512, NULL,
                                     DCU_WORKER_TASK_PRIORITY, probe_stack, &probe_tcb);
    configASSERT(probe_handle != NULL);
    vTaskStartScheduler();
    dcu_rtos_assert(__FILE__, __LINE__);
    return 0;
}

void dcu_notify_ecat_can_from_isr(void)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(ecat_can.handle, &wake);
    portYIELD_FROM_ISR(wake);
}
