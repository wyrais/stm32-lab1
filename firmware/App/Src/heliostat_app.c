#include "heliostat_app.h"

void heliostat_state_init(HeliostatState_t *st) {
    st->cur_az = 90U;
    st->cur_el = 45U;
    st->out_az = 90U;
    st->out_el = 45U;
    st->avg_light = 0U;
    st->is_park = false;
}

void heliostat_step(HeliostatState_t *st, const HeliostatConfig_t *cfg,
                    uint16_t tl, uint16_t tr, uint16_t bl, uint16_t br) {
    st->avg_light = (uint16_t)(((uint32_t)tl + tr + bl + br) / 4U);
    st->is_park = (cfg->force_park || (st->avg_light < cfg->night_thresh));

    if (st->is_park) {
        if (st->cur_az < 90U) {
            uint8_t diff = (uint8_t)(90U - st->cur_az);
            st->cur_az += (diff > 4U) ? 4U : diff;
        } else if (st->cur_az > 90U) {
            uint8_t diff = (uint8_t)(st->cur_az - 90U);
            st->cur_az -= (diff > 4U) ? 4U : diff;
        }
        if (st->cur_el > 0U) {
            st->cur_el -= (st->cur_el > 4U) ? 4U : st->cur_el;
        }
    } else {
        int32_t dx = ((int32_t)tr + (int32_t)br) - ((int32_t)tl + (int32_t)bl);
        int32_t dy = ((int32_t)tl + (int32_t)tr) - ((int32_t)bl + (int32_t)br);

        if (dx > (int32_t)cfg->deadband) {
            uint8_t step = (dx > 400) ? 4U : 1U;
            st->cur_az = (st->cur_az + step <= 180U) ? (uint8_t)(st->cur_az + step) : 180U;
        } else if (dx < -(int32_t)cfg->deadband) {
            uint8_t step = (-dx > 400) ? 4U : 1U;
            st->cur_az = (st->cur_az >= step) ? (uint8_t)(st->cur_az - step) : 0U;
        }

        if (dy > (int32_t)cfg->deadband) {
            uint8_t step = (dy > 400) ? 4U : 1U;
            st->cur_el = (st->cur_el + step <= 180U) ? (uint8_t)(st->cur_el + step) : 180U;
        } else if (dy < -(int32_t)cfg->deadband) {
            uint8_t step = (-dy > 400) ? 4U : 1U;
            st->cur_el = (st->cur_el >= step) ? (uint8_t)(st->cur_el - step) : 0U;
        }
    }

    int16_t raw_az = (int16_t)st->cur_az + cfg->az_offset;
    int16_t raw_el = (int16_t)st->cur_el + cfg->el_offset;

    if (raw_az < 0) raw_az = 0;
    if (raw_az > 180) raw_az = 180;
    if (raw_el < 0) raw_el = 0;
    if (raw_el > 180) raw_el = 180;

    st->out_az = (uint8_t)raw_az;
    st->out_el = (uint8_t)raw_el;
}

static uint8_t crc8_update(uint8_t crc, uint8_t data) {
    crc ^= data;
    for (uint8_t i = 0U; i < 8U; i++) {
        if ((crc & 0x80U) != 0U) {
            crc = (uint8_t)((crc << 1) ^ 0x07U);
        } else {
            crc <<= 1;
        }
    }
    return crc;
}

uint8_t heliostat_journal_calc_crc(const JournalEntry_t *e) {
    uint8_t crc = 0x00U;
    crc = crc8_update(crc, (uint8_t)(e->timestamp_s & 0xFFU));
    crc = crc8_update(crc, (uint8_t)((e->timestamp_s >> 8) & 0xFFU));
    crc = crc8_update(crc, (uint8_t)((e->timestamp_s >> 16) & 0xFFU));
    crc = crc8_update(crc, (uint8_t)((e->timestamp_s >> 24) & 0xFFU));
    crc = crc8_update(crc, e->az);
    crc = crc8_update(crc, e->el);
    crc = crc8_update(crc, (uint8_t)(e->avg_light & 0xFFU));
    crc = crc8_update(crc, (uint8_t)((e->avg_light >> 8) & 0xFFU));
    crc = crc8_update(crc, (uint8_t)e->mode);
    return crc;
}

bool heliostat_journal_verify_crc(const JournalEntry_t *e) {
    return heliostat_journal_calc_crc(e) == e->crc8;
}
