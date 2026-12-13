#ifndef OS_HOOKS_H
#define OS_HOOKS_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

void os_hooks_init(void);
void os_trace_arm(void);
void os_trace_print(void);
void os_print_tasks_and_stacks(void);
void os_print_heap(void);
uint32_t os_get_idle_pct(void);
void os_record_tick_cost(uint32_t dt_us);
uint32_t os_get_tick_avg_us(void);
uint32_t os_get_tick_max_us(void);
uint32_t os_get_tick_count(void);
void trace_switch_in(void *tcb);

#endif /* OS_HOOKS_H */
