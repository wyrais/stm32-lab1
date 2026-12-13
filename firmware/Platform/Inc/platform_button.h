#ifndef PLATFORM_BUTTON_H
#define PLATFORM_BUTTON_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/*
 * MODE button input (PA8 = Nucleo D7, and the on-board USER button PC13).
 *
 * Two independent detection paths feed ONE pending flag:
 *   - EXTI falling-edge ISR  (fast path)            -> source 'I'
 *   - IDR polling + 20 ms stability (fallback path) -> source 'P'
 * A shared 200 ms lock-out guarantees that one physical press produces exactly
 * one event even when both paths see it (or when the simulator bounces).
 */

/* Called from EXTI4_15_IRQHandler on a falling edge of PA8 / PC13. */
void platform_isr_button_pa8(void);

/* Call from the super-loop as often as possible (cheap: 2 register reads). */
void platform_button_poll(void);

/* Returns true once per accepted press; fills the timestamp (perf_now_us domain). */
bool platform_button_consume_event(uint32_t *out_event_us);

/* 'I' (EXTI) or 'P' (polling) for the last accepted press, '-' if none yet. */
char platform_button_last_src(void);

/* One-line human-readable state: pin levels, EXTI registers, counters. */
void platform_button_diag(char *out, size_t len);

#endif
