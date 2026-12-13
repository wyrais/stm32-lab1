#ifndef PLATFORM_BUS_H
#define PLATFORM_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include "platform_button.h"

bool platform_i2c_read_regs(uint8_t dev_addr7, uint8_t reg, uint8_t *buf, uint16_t len);
bool platform_i2c_write_reg(uint8_t dev_addr7, uint8_t reg, uint8_t value);
void platform_i2c_set_fault(bool enabled, uint32_t timeout_ms);
bool platform_i2c_get_fault(void);
uint32_t platform_i2c_get_timeout_ms(void);

bool platform_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len);
bool platform_adc_read_4ch(uint16_t out_vals[4]);
void platform_pwm_set_pulse_us(uint8_t channel, uint16_t pulse_us);
void platform_leds_set(bool green_on, bool yellow_on);
void platform_uart_print(const char *str);
uint32_t platform_millis(void);

/* Lab 3: Interrupt-driven UART RX ring buffer, Button EXTI, Logic Analyzer Probes */
void platform_uart_rx_start_it(void);
bool platform_uart_rx_pop(uint8_t *out_byte);
uint32_t platform_uart_rx_dropped(void);
void platform_uart_rx_reset_stats(void);

void platform_probe_set(uint8_t probe_idx, bool high);

/* ISR hooks called from stm32c0xx_it.c */
void platform_isr_uart2_rx(void);

#endif
