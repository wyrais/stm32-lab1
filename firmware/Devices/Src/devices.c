#include "devices.h"
#include "platform_bus.h"

#define MPU6050_ADDR7     0x68
#define MPU6050_REG_PWR   0x6B
#define MPU6050_REG_ACCEL 0x3B
#define MPU6050_REG_WHO   0x75

bool mpu6050_init(void) {
    uint8_t who = 0xFF;
    if (!platform_i2c_read_regs(MPU6050_ADDR7, MPU6050_REG_WHO, &who, 1) || who != 0x68) {
        return false;
    }
    return platform_i2c_write_reg(MPU6050_ADDR7, MPU6050_REG_PWR, 0x00);
}

ImuSample_t mpu6050_read_accel(void) {
    ImuSample_t s = {0, 0, 0, false};
    uint8_t raw[6] = {0};
    if (!platform_i2c_read_regs(MPU6050_ADDR7, MPU6050_REG_ACCEL, raw, 6)) {
        return s;
    }
    s.ax = (int16_t)((raw[0] << 8) | raw[1]);
    s.ay = (int16_t)((raw[2] << 8) | raw[3]);
    s.az = (int16_t)((raw[4] << 8) | raw[5]);
    s.valid = true;
    return s;
}

bool sd_card_probe_cmd0(uint8_t *rx0_out) {
    const uint8_t tx_cmd[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95};
    uint8_t rx_buf[6] = {0};
    bool ok = platform_spi_transfer(tx_cmd, rx_buf, 6);
    if (rx0_out) *rx0_out = rx_buf[0];
    return ok;
}

LdrSample_t ldr_array_read(void) {
    uint16_t vals[4] = {0};
    platform_adc_read_4ch(vals);
    LdrSample_t s = {vals[0], vals[1], vals[2], vals[3]};
    return s;
}

static uint16_t angle_to_pulse_us(uint8_t deg) {
    if (deg > 180U) deg = 180U;
    return (uint16_t)(500U + ((uint32_t)deg * 2000U) / 180U);
}

void servo_gimbal_set_angles(uint8_t az_deg, uint8_t el_deg) {
    platform_pwm_set_pulse_us(0, angle_to_pulse_us(az_deg));
    platform_pwm_set_pulse_us(1, angle_to_pulse_us(el_deg));
}

void status_leds_update(bool is_park) {
    platform_leds_set(!is_park, is_park);
}
