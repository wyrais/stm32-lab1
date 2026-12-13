#include "platform_button.h"
#include "perf.h"
#include "main.h"
#include <stdio.h>

#define BTN_LOCKOUT_US      200000U /* min spacing between two accepted presses */
#define BTN_POLL_STABLE_MS  20U     /* polling path: level must be stable this long */
#define BTN_COUNT           2U

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       raw_prev;   /* last raw sample, 1 = pressed (active low) */
    uint8_t       stable;     /* debounced state, 1 = pressed */
    uint32_t      changed_ms; /* tick of the last raw change */
} BtnPoll_t;

static BtnPoll_t s_btn[BTN_COUNT];
static bool s_poll_ready = false;

static volatile uint8_t  s_pending = 0U;
static volatile uint32_t s_event_us = 0U;
static volatile char     s_last_src = '-';

static bool     s_have_accepted = false;
static uint32_t s_last_accepted_us = 0U;

static volatile uint32_t s_isr_entries = 0U;
static volatile uint32_t s_isr_accepted = 0U;
static volatile uint32_t s_poll_accepted = 0U;

/* Shared by ISR and polling path. Caller guarantees it cannot be pre-empted
 * by the other path (ISR context, or IRQs masked in the polling path). */
static void btn_accept(uint32_t now_us, char src) {
    if (s_have_accepted && ((now_us - s_last_accepted_us) < BTN_LOCKOUT_US)) {
        return;
    }
    s_have_accepted = true;
    s_last_accepted_us = now_us;
    s_event_us = now_us;
    s_last_src = src;
    s_pending = 1U;
    if (src == 'I') {
        s_isr_accepted++;
    } else {
        s_poll_accepted++;
    }
}

void platform_isr_button_pa8(void) {
    s_isr_entries++;
    btn_accept(perf_now_us(), 'I');
}

void platform_button_poll(void) {
    uint32_t now_ms = HAL_GetTick();
    bool fire = false;

    if (!s_poll_ready) {
        s_btn[0].port = GPIOA;
        s_btn[0].pin  = GPIO_PIN_8;
        s_btn[1].port = GPIOC;
        s_btn[1].pin  = GPIO_PIN_13;
    }

    for (uint32_t i = 0U; i < BTN_COUNT; i++) {
        uint8_t raw = ((s_btn[i].port->IDR & s_btn[i].pin) == 0U) ? 1U : 0U;

        if (!s_poll_ready) {
            /* Baseline: a line that is already low at start-up is NOT a press. */
            s_btn[i].raw_prev = raw;
            s_btn[i].stable = raw;
            s_btn[i].changed_ms = now_ms;
            continue;
        }

        if (raw != s_btn[i].raw_prev) {
            s_btn[i].raw_prev = raw;
            s_btn[i].changed_ms = now_ms;
        } else if ((raw != s_btn[i].stable) &&
                   ((now_ms - s_btn[i].changed_ms) >= BTN_POLL_STABLE_MS)) {
            s_btn[i].stable = raw;
            if (raw != 0U) {
                fire = true; /* released -> pressed */
            }
        }
    }
    s_poll_ready = true;

    if (fire) {
        uint32_t now_us = perf_now_us();
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        btn_accept(now_us, 'P');
        if (primask == 0U) {
            __enable_irq();
        }
    }
}

bool platform_button_consume_event(uint32_t *out_event_us) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool has = (s_pending != 0U);
    if (has) {
        s_pending = 0U;
        if (out_event_us != NULL) {
            *out_event_us = s_event_us;
        }
    }
    if (primask == 0U) {
        __enable_irq();
    }
    return has;
}

char platform_button_last_src(void) {
    return s_last_src;
}

void platform_button_diag(char *out, size_t len) {
    snprintf(out, len,
             "BTN pa8=%u pc13=%u irq=%lu isr_ok=%lu poll_ok=%lu last=%c "
             "IMR1=0x%04lX FTSR1=0x%04lX FPR1=0x%04lX EXTICR3=0x%08lX ISER=0x%08lX\r\n",
             (unsigned)((GPIOA->IDR >> 8) & 1U),
             (unsigned)((GPIOC->IDR >> 13) & 1U),
             (unsigned long)s_isr_entries,
             (unsigned long)s_isr_accepted,
             (unsigned long)s_poll_accepted,
             s_last_src,
             (unsigned long)(EXTI->IMR1 & 0xFFFFU),
             (unsigned long)(EXTI->FTSR1 & 0xFFFFU),
             (unsigned long)(EXTI->FPR1 & 0xFFFFU),
             (unsigned long)EXTI->EXTICR[2],
             (unsigned long)NVIC->ISER[0]);
}
