#ifndef HELIOSTAT_APP_H
#define HELIOSTAT_APP_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t cur_az;
    uint8_t cur_el;
    uint8_t out_az;
    uint8_t out_el;
    uint16_t avg_light;
    bool is_park;
} HeliostatState_t;

typedef struct {
    int8_t az_offset;
    int8_t el_offset;
    uint16_t night_thresh;
    uint16_t deadband;
    bool force_park;
} HeliostatConfig_t;

typedef struct {
    uint32_t timestamp_s;
    uint8_t az;
    uint8_t el;
    uint16_t avg_light;
    char mode;
    uint8_t crc8;
} JournalEntry_t;

void heliostat_state_init(HeliostatState_t *st);
void heliostat_step(HeliostatState_t *st, const HeliostatConfig_t *cfg,
                    uint16_t tl, uint16_t tr, uint16_t bl, uint16_t br);

uint8_t heliostat_journal_calc_crc(const JournalEntry_t *entry);
bool heliostat_journal_verify_crc(const JournalEntry_t *entry);

#endif
