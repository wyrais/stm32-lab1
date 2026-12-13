#include "perf.h"
#include "main.h"

#define STACK_PATTERN 0xDEADBEEFU

extern uint32_t _estack;
extern uint32_t _Min_Stack_Size;

void perf_init(void) {
    /* SysTick is already configured at 1 kHz (48,000 ticks/ms) by HAL_Init() */
}

uint32_t perf_now_us(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t ms1 = HAL_GetTick();
    uint32_t val = SysTick->VAL;
    uint32_t load = SysTick->LOAD + 1U;
    uint32_t ms2 = HAL_GetTick();

    /* Guard against SysTick wrap-around right between reading ms1 and VAL */
    if (ms2 != ms1) {
        val = SysTick->VAL;
        ms1 = ms2;
    }

    if (primask == 0U) {
        __enable_irq();
    }

    uint32_t elapsed_ticks = load - 1U - val;
    uint32_t sub_us = (elapsed_ticks * 1000U) / load;
    return (ms1 * 1000U) + sub_us;
}

void perf_stat_reset(PerfStat_t *s, const char *name) {
    s->name = name;
    s->count = 0U;
    s->min_us = 0U;
    s->max_us = 0U;
    s->sum_us = 0ULL;
}

void perf_stat_add(PerfStat_t *s, uint32_t dt_us) {
    if (s->count == 0U || dt_us < s->min_us) {
        s->min_us = dt_us;
    }
    if (dt_us > s->max_us) {
        s->max_us = dt_us;
    }
    s->sum_us += dt_us;
    s->count++;
}

static uint32_t *stack_bottom(void) {
    return (uint32_t *)((uintptr_t)&_estack - (uintptr_t)&_Min_Stack_Size);
}

void stack_paint(void) {
    uint32_t *p = stack_bottom();
    uint32_t *sp = (uint32_t *)__get_MSP();
    while (p < (sp - 16)) {
        *p++ = STACK_PATTERN;
    }
}

uint32_t stack_used_bytes(void) {
    uint32_t *p = stack_bottom();
    while (p < &_estack && *p == STACK_PATTERN) {
        p++;
    }
    return (uint32_t)((uintptr_t)&_estack - (uintptr_t)p);
}

uint32_t stack_total_bytes(void) {
    return (uint32_t)(uintptr_t)&_Min_Stack_Size;
}
