#include "os_hooks.h"
#include "main.h"
#include "perf.h"
#include "platform_bus.h"
#include <stdio.h>
#include <string.h>

extern void xPortSysTickHandler(void);

#define TRACE_CAP 64U
typedef struct {
    uint32_t t_us;
    char name[8];
} TraceRec_t;

static TraceRec_t s_trace[TRACE_CAP];
static volatile uint8_t s_trace_idx = 0U;
static volatile bool s_trace_armed = false;

static PerfStat_t st_os_tick;
static TaskStatus_t s_task_status[12];
static uint32_t prev_idle_us = 0U;
static uint32_t prev_total_us = 0U;
static uint32_t last_idle_pct = 0U;

void os_hooks_init(void) {
    perf_stat_reset(&st_os_tick, "os_tick");
}

/* Спільний SysTick: до старту планувальника працює лише HAL, після старту — обидва */
#undef SysTick_Handler
void SysTick_Handler(void) {
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        uint32_t t0 = perf_now_us();
        xPortSysTickHandler();
        uint32_t dt = perf_now_us() - t0;
        perf_stat_add(&st_os_tick, dt);
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    __disable_irq();
    platform_uart_print("\r\nFATAL stack overflow in ");
    platform_uart_print(pcTaskName ? pcTaskName : "?");
    platform_uart_print("\r\n");
    while (1) {}
}

void vApplicationMallocFailedHook(void) {
    __disable_irq();
    platform_uart_print("\r\nFATAL malloc failed (heap OS)\r\n");
    while (1) {}
}

void trace_switch_in(void *tcb) {
    if (!s_trace_armed || tcb == NULL) return;
    uint8_t idx = s_trace_idx;
    if (idx < TRACE_CAP) {
        s_trace[idx].t_us = perf_now_us();
        const char *nm = pcTaskGetName((TaskHandle_t)tcb);
        strncpy(s_trace[idx].name, nm ? nm : "?", 7);
        s_trace[idx].name[7] = '\0';
        s_trace_idx = (uint8_t)(idx + 1U);
        if (s_trace_idx >= TRACE_CAP) {
            s_trace_armed = false;
        }
    }
}

void os_trace_arm(void) {
    s_trace_idx = 0U;
    s_trace_armed = true;
}

void os_trace_print(void) {
    s_trace_armed = false;
    char line[80];
    uint8_t n = s_trace_idx;
    for (uint8_t i = 0U; i < n; i++) {
        snprintf(line, sizeof(line), "TRACE i=%u t_us=%lu task=%s\r\n",
                 (unsigned)i, (unsigned long)s_trace[i].t_us, s_trace[i].name);
        platform_uart_print(line);
    }
}

void os_print_tasks_and_stacks(void) {
    uint32_t total_rt = 0U;
    UBaseType_t n = uxTaskGetSystemState(s_task_status, 12U, &total_rt);
    char line[128];

    for (UBaseType_t i = 0U; i < n; i++) {
        uint32_t pct10 = (total_rt > 0U) ? (uint32_t)(((uint64_t)s_task_status[i].ulRunTimeCounter * 1000ULL) / total_rt) : 0U;
        snprintf(line, sizeof(line),
                 "TASK name=%s prio=%lu runtime_us=%lu pct=%lu.%lu stack_free_min_words=%u\r\n",
                 s_task_status[i].pcTaskName,
                 (unsigned long)s_task_status[i].uxCurrentPriority,
                 (unsigned long)s_task_status[i].ulRunTimeCounter,
                 (unsigned long)(pct10 / 10U), (unsigned long)(pct10 % 10U),
                 (unsigned)s_task_status[i].usStackHighWaterMark);
        platform_uart_print(line);

        if (strcmp(s_task_status[i].pcTaskName, "IDLE") == 0) {
            uint32_t d_idle = s_task_status[i].ulRunTimeCounter - prev_idle_us;
            uint32_t d_tot  = total_rt - prev_total_us;
            if (d_tot > 0U) {
                last_idle_pct = (d_idle * 100U) / d_tot;
                if (last_idle_pct > 100U) last_idle_pct = 100U;
            }
            prev_idle_us = s_task_status[i].ulRunTimeCounter;
            prev_total_us = total_rt;
        }
    }
    snprintf(line, sizeof(line), "TASKS total_us=%lu n=%lu\r\n",
             (unsigned long)total_rt, (unsigned long)n);
    platform_uart_print(line);
}

void os_print_heap(void) {
    char line[96];
    snprintf(line, sizeof(line), "OSHEAP free=%u min_ever_free=%u total=%u\r\n",
             (unsigned)xPortGetFreeHeapSize(),
             (unsigned)xPortGetMinimumEverFreeHeapSize(),
             (unsigned)configTOTAL_HEAP_SIZE);
    platform_uart_print(line);
}

uint32_t os_get_idle_pct(void) {
    return last_idle_pct;
}

uint32_t os_get_tick_avg_us(void) {
    return (st_os_tick.count > 0U) ? (uint32_t)(st_os_tick.sum_us / st_os_tick.count) : 0U;
}

uint32_t os_get_tick_max_us(void) {
    return st_os_tick.max_us;
}

uint32_t os_get_tick_count(void) {
    return st_os_tick.count;
}
