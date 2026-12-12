#include <assert.h>
#include <stdio.h>
#include "heliostat_app.h"

static void test_init_defaults(void) {
    HeliostatState_t st;
    heliostat_state_init(&st);
    assert(st.cur_az == 90 && st.cur_el == 45);
    assert(!st.is_park);
}

static void test_deadband_no_move(void) {
    HeliostatState_t st;
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};
    heliostat_state_init(&st);
    heliostat_step(&st, &cfg, 2010, 2000, 2005, 2000);
    assert(st.out_az == 90 && st.out_el == 45);
}

static void test_fast_tracking_step_4(void) {
    HeliostatState_t st;
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};
    heliostat_state_init(&st);
    heliostat_step(&st, &cfg, 1000, 2500, 1000, 2500);
    assert(st.out_az == 94);
}

static void test_night_parking(void) {
    HeliostatState_t st;
    HeliostatConfig_t cfg = {0, 0, 450, 60, false};
    heliostat_state_init(&st);
    st.cur_az = 120;
    st.cur_el = 20;
    heliostat_step(&st, &cfg, 100, 100, 100, 100);
    assert(st.is_park);
    assert(st.out_az == 116 && st.out_el == 16);
}

static void test_calibration_offset_clamp(void) {
    HeliostatState_t st;
    HeliostatConfig_t cfg = {10, -50, 450, 60, false};
    heliostat_state_init(&st);
    heliostat_step(&st, &cfg, 2000, 2000, 2000, 2000);
    assert(st.out_az == 100);
    assert(st.out_el == 0);
}

int main(void) {
    test_init_defaults();
    test_deadband_no_move();
    test_fast_tracking_step_4();
    test_night_parking();
    test_calibration_offset_clamp();
    printf("ALL 5 HELIOSTAT APP UNIT TESTS PASSED!\n");
    return 0;
}
