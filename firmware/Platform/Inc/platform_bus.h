#ifndef PLATFORM_BUS_H
#define PLATFORM_BUS_H

#include <stdint.h>
#include <stdbool.h>

bool platform_i2c_read_regs(uint8_t dev_addr7, uint8_t reg, uint8_t *buf, uint16_t len);
bool platform_i2c_write_reg(uint8_t dev_addr7, uint8_t reg, uint8_t value);
bool platform_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len);
bool platform_adc_read_4ch(uint16_t out_vals[4]);
void platform_pwm_set_pulse_us(uint8_t channel, uint16_t pulse_us);
void platform_leds_set(bool green_on, bool yellow_on);
void platform_uart_print(const char *str);
uint32_t platform_millis(void);

#endif
