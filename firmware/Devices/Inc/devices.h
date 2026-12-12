#ifndef DEVICES_H
#define DEVICES_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t ax, ay, az;
    bool valid;
} ImuSample_t;

typedef struct {
    uint16_t tl, tr, bl, br;
} LdrSample_t;

bool mpu6050_init(void);
ImuSample_t mpu6050_read_accel(void);
bool sd_card_probe_cmd0(uint8_t *rx0_out);
LdrSample_t ldr_array_read(void);
void servo_gimbal_set_angles(uint8_t az_deg, uint8_t el_deg);
void status_leds_update(bool is_park);

#endif
