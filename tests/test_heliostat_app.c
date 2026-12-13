#include <stdio.h>
#include <assert.h>
#include "heliostat_app.h"

static void test_initial_state(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    assert(st.cur_az == 90U && st.cur_el == 45U);
    assert(st.out_az == 90U && st.out_el == 45U);
    assert(!st.is_park);
    printf("[PASS] test_initial_state\n");
}

static void test_deadband_hold(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};

    heliostat_step(&st, &cfg, 2010, 2020, 2000, 2015);
    assert(st.cur_az == 90U && st.cur_el == 45U);
    assert(!st.is_park);
    printf("[PASS] test_deadband_hold\n");
}

static void test_proportional_tracking_steps(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};

    /* Small error -> 1 deg step */
    heliostat_step(&st, &cfg, 1000, 1050, 1000, 1050);
    assert(st.cur_az == 91U);

    /* Large error -> 4 deg step */
    heliostat_step(&st, &cfg, 1000, 1500, 1000, 1500);
    assert(st.cur_az == 95U);
    printf("[PASS] test_proportional_tracking_steps\n");
}

static void test_night_park_transition(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    st.cur_az = 100U;
    st.cur_el = 20U;
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};

    heliostat_step(&st, &cfg, 100, 100, 100, 100);
    assert(st.is_park);
    assert(st.cur_az == 96U);
    assert(st.cur_el == 16U);
    printf("[PASS] test_night_park_transition\n");
}

static void test_angle_clamping_with_offsets(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    st.cur_az = 179U;
    st.cur_el = 1U;
    HeliostatConfig_t cfg = {10, -10, 450, 60, false};

    heliostat_step(&st, &cfg, 2000, 2000, 2000, 2000);
    assert(st.out_az == 180U);
    assert(st.out_el == 0U);
    printf("[PASS] test_angle_clamping_with_offsets\n");
}

static void test_journal_crc8_integrity(void) {
    JournalEntry_t e = {
        .timestamp_s = 125U,
        .az = 112U,
        .el = 38U,
        .avg_light = 2890U,
        .mode = 'T',
        .crc8 = 0U
    };
    e.crc8 = heliostat_journal_calc_crc(&e);
    assert(heliostat_journal_verify_crc(&e));

    /* Corrupt single bit in elevation and ensure CRC catches it */
    e.el ^= 0x04U;
    assert(!heliostat_journal_verify_crc(&e));
    printf("[PASS] test_journal_crc8_integrity\n");
}

int main(void) {
    test_initial_state();
    test_deadband_hold();
    test_proportional_tracking_steps();
    test_night_park_transition();
    test_angle_clamping_with_offsets();
    test_journal_crc8_integrity();
    printf("ALL 6 HELIOSTAT APP UNIT TESTS PASSED!\n");
    return 0;
}
