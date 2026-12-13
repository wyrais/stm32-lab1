#ifndef PLATFORM_PERF_H
#define PLATFORM_PERF_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    const char *name;
    uint32_t count;
    uint32_t min_us;
    uint32_t max_us;
    uint64_t sum_us;
} PerfStat_t;

void perf_init(void);
uint32_t perf_now_us(void);
void perf_stat_reset(PerfStat_t *s, const char *name);
void perf_stat_add(PerfStat_t *s, uint32_t dt_us);

void stack_paint(void);
uint32_t stack_used_bytes(void);
uint32_t stack_total_bytes(void);

#endif
