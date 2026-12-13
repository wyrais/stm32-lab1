#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "platform_bus.h"
#include "perf.h"
#include "devices.h"
#include "heliostat_app.h"

#define JOURNAL_SIZE 64U

ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

static HeliostatState_t helio_state;
static HeliostatConfig_t helio_cfg = {
    .az_offset = 0,
    .el_offset = 0,
    .night_thresh = 450,
    .deadband = 60,
    .force_park = false
};

static JournalEntry_t journal[JOURNAL_SIZE];
static uint16_t journal_head = 0U;
static uint16_t journal_count = 0U;
static uint32_t journal_total_written = 0U;

static char cli_buf[64];
static uint8_t cli_idx = 0U;
static uint32_t cmd_first_byte_us = 0U;
static bool telem_enabled = false;

/* Performance metrics */
static PerfStat_t st_imu;
static PerfStat_t st_track;
static PerfStat_t st_button;
static PerfStat_t st_cli;
static PerfStat_t st_journal;
static PerfStat_t st_led;
static PerfStat_t st_loop;
static PerfStat_t st_btn_latency;
static PerfStat_t st_cmd_latency;
static PerfStat_t st_dump;
static PerfStat_t st_printf_40b;

static uint32_t imu_period_us = 10000U;
static uint32_t imu_prev_us = 0U;
static int32_t imu_jitter_min_us = 0;
static int32_t imu_jitter_max_us = 0;
static bool imu_jitter_init = false;
static uint32_t imu_missed = 0U;

static uint32_t busy_us_window = 0U;
static uint32_t load_window_start_us = 0U;
static uint32_t last_cpu_load_pct = 0U;

typedef struct {
    const char *name;
    uint32_t period_us;
    uint32_t last_run_us;
    void (*fn)(uint32_t now_us);
    PerfStat_t *stat;
} TaskDesc_t;

void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);

static void Journal_Add(uint32_t t_s, uint8_t az, uint8_t el, uint16_t light, char mode) {
    JournalEntry_t e;
    e.timestamp_s = t_s;
    e.az = az;
    e.el = el;
    e.avg_light = light;
    e.mode = mode;
    e.crc8 = heliostat_journal_calc_crc(&e);

    journal[journal_head] = e;
    journal_head = (uint16_t)((journal_head + 1U) % JOURNAL_SIZE);
    if (journal_count < JOURNAL_SIZE) {
        journal_count++;
    }
    journal_total_written++;
}

static void Reset_All_Metrics(void) {
    perf_stat_reset(&st_imu, "imu");
    perf_stat_reset(&st_track, "track");
    perf_stat_reset(&st_button, "button");
    perf_stat_reset(&st_cli, "cli");
    perf_stat_reset(&st_journal, "journal");
    perf_stat_reset(&st_led, "led");
    perf_stat_reset(&st_loop, "loop");
    perf_stat_reset(&st_btn_latency, "btn_latency");
    perf_stat_reset(&st_cmd_latency, "cmd_latency");
    perf_stat_reset(&st_dump, "dump");
    perf_stat_reset(&st_printf_40b, "printf_40B");

    imu_prev_us = 0U;
    imu_jitter_min_us = 0;
    imu_jitter_max_us = 0;
    imu_jitter_init = false;
    imu_missed = 0U;
    busy_us_window = 0U;
    load_window_start_us = perf_now_us();
    platform_uart_rx_reset_stats();
}

static void Print_Stat_Line(const PerfStat_t *s) {
    char line[128];
    uint32_t avg = (s->count > 0U) ? (uint32_t)(s->sum_us / s->count) : 0U;
    snprintf(line, sizeof(line), "STAT name=%s n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n",
             s->name, (unsigned long)s->count,
             (unsigned long)s->min_us, (unsigned long)avg, (unsigned long)s->max_us);
    platform_uart_print(line);
}

static void Print_Stats(void) {
    char line[144];
    Print_Stat_Line(&st_imu);
    Print_Stat_Line(&st_track);
    Print_Stat_Line(&st_button);
    Print_Stat_Line(&st_cli);
    Print_Stat_Line(&st_journal);
    Print_Stat_Line(&st_led);
    Print_Stat_Line(&st_loop);
    Print_Stat_Line(&st_btn_latency);
    Print_Stat_Line(&st_cmd_latency);
    Print_Stat_Line(&st_dump);
    Print_Stat_Line(&st_printf_40b);

    snprintf(line, sizeof(line),
             "JITTER name=imu period_us=%lu min_us=%ld max_us=%ld missed=%lu\r\n",
             (unsigned long)imu_period_us,
             (long)imu_jitter_min_us, (long)imu_jitter_max_us,
             (unsigned long)imu_missed);
    platform_uart_print(line);

    snprintf(line, sizeof(line),
             "LOAD pct=%lu uart_dropped=%lu journal_total=%lu\r\n",
             (unsigned long)last_cpu_load_pct,
             (unsigned long)platform_uart_rx_dropped(),
             (unsigned long)journal_total_written);
    platform_uart_print(line);
}

static void Print_Mem(void) {
    char line[128];
    uint32_t used = stack_used_bytes();
    uint32_t total = stack_total_bytes();
    uint32_t free_b = (total >= used) ? (total - used) : 0U;
    snprintf(line, sizeof(line),
             "MEM stack_used=%lu stack_total=%lu stack_free=%lu journal_buf=%u\r\n",
             (unsigned long)used, (unsigned long)total,
             (unsigned long)free_b, (unsigned)(JOURNAL_SIZE * sizeof(JournalEntry_t)));
    platform_uart_print(line);
}

static void Run_Dump(uint16_t count) {
    if (count == 0U) count = 20U;
    if (count > 200U) count = 200U;

    uint32_t t0 = perf_now_us();
    platform_probe_set(2U, true); /* PB13 (D5): DUMP active */

    char line[112];
    snprintf(line, sizeof(line), "--- DUMP %u RECORDS START ---\r\n", (unsigned)count);
    platform_uart_print(line);

    for (uint16_t i = 0U; i < count; i++) {
        uint16_t idx = (journal_count > 0U) ? (uint16_t)(i % journal_count) : 0U;
        const JournalEntry_t *e = &journal[idx];
        bool crc_ok = heliostat_journal_verify_crc(e);
        snprintf(line, sizeof(line),
                 "REC #%03u t=%lus AZ=%03u EL=%03u LIGHT=%04u MODE=%c CRC=0x%02X(%s)\r\n",
                 (unsigned)(i + 1U),
                 (unsigned long)e->timestamp_s,
                 e->az, e->el, e->avg_light, e->mode,
                 e->crc8, crc_ok ? "OK" : "BAD");
        platform_uart_print(line);
    }

    platform_uart_print("--- DUMP COMPLETE ---\r\n");
    platform_probe_set(2U, false);
    perf_stat_add(&st_dump, perf_now_us() - t0);
}

static void Run_SelfTest(void) {
    char buf[128];
    uint32_t t0 = perf_now_us();
    platform_uart_print("\r\n=== SELF-TEST START ===\r\n");

    bool mpu_ok = mpu6050_init();
    uint32_t t_mpu = perf_now_us() - t0;
    snprintf(buf, sizeof(buf), "EVT t_us=%lu name=mpu_init_%s dt_us=%lu\r\n",
             (unsigned long)perf_now_us(), mpu_ok ? "ok" : "fail", (unsigned long)t_mpu);
    platform_uart_print(buf);

    uint8_t rx0 = 0xFF;
    bool spi_ok = sd_card_probe_cmd0(&rx0);
    snprintf(buf, sizeof(buf), "EVT t_us=%lu name=sd_cmd0_%s rx0=0x%02X\r\n",
             (unsigned long)perf_now_us(), spi_ok ? "ok" : "fail", rx0);
    platform_uart_print(buf);

    LdrSample_t ldr = ldr_array_read();
    snprintf(buf, sizeof(buf), "EVT t_us=%lu name=adc_ok tl=%u tr=%u bl=%u br=%u\r\n",
             (unsigned long)perf_now_us(), ldr.tl, ldr.tr, ldr.bl, ldr.br);
    platform_uart_print(buf);

    servo_gimbal_set_angles(90, 45);
    platform_uart_print("=== SELF-TEST COMPLETE ===\r\n\r\n");
}

static void CLI_ProcessCommand(char *cmd, uint32_t rx_start_us) {
    char out[128];

    if (strcmp(cmd, "HELP") == 0) {
        platform_uart_print("Commands: HELP, STATUS, STATS, STATS RESET, MEM, DUMP <n>, FAULT ON [ms], FAULT OFF, IMU_PERIOD <us>, INC, PARK, AUTO, BTN, TELEM ON/OFF\r\n");
    } else if (strcmp(cmd, "STATS") == 0) {
        Print_Stats();
    } else if (strcmp(cmd, "STATS RESET") == 0) {
        Reset_All_Metrics();
        platform_uart_print("OK STATS RESET\r\n");
    } else if (strcmp(cmd, "MEM") == 0) {
        Print_Mem();
    } else if (strcmp(cmd, "BTN") == 0) {
        char dbg[200];
        platform_button_diag(dbg, sizeof(dbg));
        platform_uart_print(dbg);
    } else if (strncmp(cmd, "DUMP", 4) == 0) {
        unsigned n = 20U;
        (void)sscanf(cmd + 4, "%u", &n);
        Run_Dump((uint16_t)n);
    } else if (strncmp(cmd, "FAULT ON", 8) == 0) {
        unsigned tmo = 100U;
        (void)sscanf(cmd + 8, "%u", &tmo);
        platform_i2c_set_fault(true, tmo);
        snprintf(out, sizeof(out), "OK FAULT ON timeout_ms=%lu\r\n", (unsigned long)platform_i2c_get_timeout_ms());
        platform_uart_print(out);
    } else if (strcmp(cmd, "FAULT OFF") == 0) {
        platform_i2c_set_fault(false, 100U);
        platform_uart_print("OK FAULT OFF\r\n");
    } else if (strncmp(cmd, "IMU_PERIOD ", 11) == 0) {
        unsigned p_us = 10000U;
        if (sscanf(cmd + 11, "%u", &p_us) == 1 && p_us >= 500U && p_us <= 1000000U) {
            imu_period_us = p_us;
            imu_prev_us = 0U;
            imu_jitter_init = false;
            imu_missed = 0U;
            snprintf(out, sizeof(out), "OK IMU_PERIOD=%lu us\r\n", (unsigned long)imu_period_us);
            platform_uart_print(out);
        }
    } else if (strcmp(cmd, "INC") == 0) {
        Journal_Add(platform_millis() / 1000U, helio_state.out_az, helio_state.out_el, helio_state.avg_light, 'E');
        snprintf(out, sizeof(out), "EVT t_us=%lu name=manual_event_logged\r\n", (unsigned long)perf_now_us());
        platform_uart_print(out);
    } else if (strcmp(cmd, "PARK") == 0) {
        helio_cfg.force_park = true;
        platform_uart_print("OK MODE=PARK\r\n");
    } else if (strcmp(cmd, "AUTO") == 0) {
        helio_cfg.force_park = false;
        platform_uart_print("OK MODE=AUTO\r\n");
    } else if (strcmp(cmd, "TELEM ON") == 0) {
        telem_enabled = true;
        platform_uart_print("OK TELEM ON\r\n");
    } else if (strcmp(cmd, "TELEM OFF") == 0) {
        telem_enabled = false;
        platform_uart_print("OK TELEM OFF\r\n");
    } else if (strcmp(cmd, "STATUS") == 0) {
        snprintf(out, sizeof(out),
                 "STATUS mode=%s az=%u el=%u light=%u fault=%u\r\n",
                 helio_state.is_park ? "PARK" : "TRCK",
                 helio_state.out_az, helio_state.out_el,
                 helio_state.avg_light, platform_i2c_get_fault() ? 1U : 0U);
        platform_uart_print(out);
    } else if (strlen(cmd) > 0U) {
        platform_uart_print("ERR UNKNOWN\r\n");
    }

    if (rx_start_us != 0U) {
        perf_stat_add(&st_cmd_latency, perf_now_us() - rx_start_us);
    }
}

/* --- Super-loop tasks --- */

static void task_imu(uint32_t now_us) {
    platform_probe_set(1U, true); /* PB12 (D4): IMU task */
    if (imu_prev_us != 0U) {
        int32_t dt = (int32_t)(now_us - imu_prev_us);
        int32_t jitter = dt - (int32_t)imu_period_us;
        if (!imu_jitter_init || jitter < imu_jitter_min_us) {
            imu_jitter_min_us = jitter;
        }
        if (!imu_jitter_init || jitter > imu_jitter_max_us) {
            imu_jitter_max_us = jitter;
        }
        imu_jitter_init = true;
        if (dt > (int32_t)(2U * imu_period_us)) {
            imu_missed++;
        }
    }
    imu_prev_us = now_us;

    ImuSample_t imu = mpu6050_read_accel();
    /* Wind/tilt protection: if extreme tilt on X/Y > 14000 (~0.85g), trigger park */
    if (imu.valid && (abs(imu.ax) > 14000 || abs(imu.ay) > 14000)) {
        helio_cfg.force_park = true;
    }
    platform_probe_set(1U, false);
}

static void task_track(uint32_t now_us) {
    (void)now_us;
    LdrSample_t ldr = ldr_array_read();
    heliostat_step(&helio_state, &helio_cfg, ldr.tl, ldr.tr, ldr.bl, ldr.br);
    status_leds_update(helio_state.is_park);
    servo_gimbal_set_angles(helio_state.out_az, helio_state.out_el);
}

static void task_button(uint32_t now_us) {
    (void)now_us;
    uint32_t evt_us = 0U;

    /* Fallback path: samples PA8/PC13 directly, so the button works even if the
     * EXTI interrupt never arrives (shares one lock-out with the ISR path). */
    platform_button_poll();

    if (!platform_button_consume_event(&evt_us)) {
        return;
    }

    platform_probe_set(3U, true); /* PB14 (D6): button reaction */
    uint32_t react_us = perf_now_us();
    perf_stat_add(&st_btn_latency, react_us - evt_us);

    helio_cfg.force_park = !helio_cfg.force_park;
    char msg[96];
    snprintf(msg, sizeof(msg), "EVT t_us=%lu name=btn_toggle mode=%s lat_us=%lu src=%c\r\n",
             (unsigned long)react_us,
             helio_cfg.force_park ? "PARK" : "AUTO",
             (unsigned long)(react_us - evt_us),
             platform_button_last_src());
    platform_uart_print(msg);
    platform_probe_set(3U, false);
}

static void task_cli(uint32_t now_us) {
    (void)now_us;
    uint8_t ch = 0U;
    while (platform_uart_rx_pop(&ch)) {
        if (cli_idx == 0U && ch != '\r' && ch != '\n') {
            cmd_first_byte_us = perf_now_us();
        }
        if (ch == '\r' || ch == '\n') {
            if (cli_idx > 0U) {
                cli_buf[cli_idx] = '\0';
                CLI_ProcessCommand(cli_buf, cmd_first_byte_us);
                cli_idx = 0U;
                cmd_first_byte_us = 0U;
            }
        } else if (ch == 8U || ch == 127U) {
            if (cli_idx > 0U) {
                cli_idx--;
            }
        } else if (cli_idx < (sizeof(cli_buf) - 1U)) {
            cli_buf[cli_idx++] = (char)ch;
        }
    }
}

static void task_journal(uint32_t now_us) {
    (void)now_us;
    char mode_ch = helio_state.is_park ? 'P' : 'T';
    Journal_Add(platform_millis() / 1000U, helio_state.out_az, helio_state.out_el, helio_state.avg_light, mode_ch);
}

static void task_led(uint32_t now_us) {
    (void)now_us;
    static bool blink = false;
    blink = !blink;
    if (!helio_state.is_park) {
        platform_leds_set(blink, false);
    } else {
        platform_leds_set(false, blink);
    }
    if (telem_enabled) {
        char tele[128];
        snprintf(tele, sizeof(tele), "[%s] AZ=%03u EL=%03u LIGHT=%04u\r\n",
                 helio_state.is_park ? "PARK" : "TRCK",
                 helio_state.out_az, helio_state.out_el, helio_state.avg_light);
        platform_uart_print(tele);
    }
}

static TaskDesc_t s_tasks[] = {
    { "imu",     10000U,   0U, task_imu,     &st_imu     },
    { "track",   50000U,   0U, task_track,   &st_track   },
    { "button",      0U,   0U, task_button,  &st_button  },
    { "cli",         0U,   0U, task_cli,     &st_cli     },
    { "journal", 1000000U, 0U, task_journal, &st_journal },
    { "led",     500000U,  0U, task_led,     &st_led     }
};

#define TASK_COUNT (sizeof(s_tasks) / sizeof(s_tasks[0]))

int main(void) {
    stack_paint();

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_USART1_UART_Init();
    MX_ADC1_Init();
    MX_TIM3_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();

    perf_init();
    Reset_All_Metrics();

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK) Error_Handler();

    heliostat_state_init(&helio_state);
    servo_gimbal_set_angles(helio_state.out_az, helio_state.out_el);

    platform_uart_print("\r\nFW super-loop-v3 build " __DATE__ " " __TIME__ "\r\n");
    platform_uart_print("HELIOSTAT LAB3 (bare-metal super loop). Type HELP\r\n");

    /* Measure baseline 40-byte UART print cost */
    uint32_t tp0 = perf_now_us();
    platform_uart_print("01234567890123456789012345678901234567\r\n");
    perf_stat_add(&st_printf_40b, perf_now_us() - tp0);

    Run_SelfTest();
    Journal_Add(0U, 90U, 45U, 2048U, 'T');

    platform_uart_rx_start_it();
    Reset_All_Metrics();
    load_window_start_us = perf_now_us();

    {   /* One-shot button/EXTI state at boot; type BTN later to compare. */
        char dbg[200];
        platform_button_diag(dbg, sizeof(dbg));
        platform_uart_print(dbg);
    }

    while (1) {
        uint32_t t_loop_start = perf_now_us();
        platform_probe_set(0U, true); /* PB11 (D3): main loop pass */

        for (size_t i = 0U; i < TASK_COUNT; i++) {
            uint32_t now_us = perf_now_us();
            bool should_run = false;

            if (s_tasks[i].period_us == 0U) {
                /* Event-driven task: check if work pending */
                if (s_tasks[i].fn == task_button) {
                    should_run = true;
                } else if (s_tasks[i].fn == task_cli) {
                    should_run = true;
                }
            } else if ((now_us - s_tasks[i].last_run_us) >= s_tasks[i].period_us) {
                s_tasks[i].last_run_us = now_us;
                should_run = true;
            }

            if (should_run) {
                uint32_t t0 = perf_now_us();
                s_tasks[i].fn(t0);
                uint32_t dt = perf_now_us() - t0;
                /* Only record task stats when periodic or when event actually occurred */
                if (s_tasks[i].period_us > 0U || dt > 15U) {
                    perf_stat_add(s_tasks[i].stat, dt);
                    busy_us_window += dt;
                }
            }
        }

        uint32_t t_loop_end = perf_now_us();
        platform_probe_set(0U, false);
        perf_stat_add(&st_loop, t_loop_end - t_loop_start);

        uint32_t win_us = t_loop_end - load_window_start_us;
        if (win_us >= 1000000U) {
            last_cpu_load_pct = (busy_us_window * 100U) / win_us;
            if (last_cpu_load_pct > 100U) last_cpu_load_pct = 100U;
            busy_us_window = 0U;
            load_window_start_us = t_loop_end;
        }
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void) {
    ADC_ChannelConfTypeDef sConfig = {0};
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.LowPowerAutoPowerOff = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;
    hadc1.Init.OversamplingMode = DISABLE;
    hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    sConfig.Channel = ADC_CHANNEL_0;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
    sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void) {
    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = 0xB0420F13;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) Error_Handler();
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void) {
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_TIM3_Init(void) {
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 47;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 19999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
    HAL_TIM_MspPostInit(&htim3);
}

static void MX_USART1_UART_Init(void) {
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_USART2_UART_Init(void) {
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* LEDs (PB1, PB2) and Logic Analyzer Probes (PB11..PB14) */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_RESET);
    /* SD Card CS (PB10) inactive HIGH */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);

    GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Pushbutton btn_mode on PA8 (Nucleo D7) with internal pull-up, falling edge EXTI */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Built-in Nucleo USER button on PC13 (active-low falling edge) */
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* Drop any stale pending edge (line 8 / 13) before the IRQ is unmasked. */
    EXTI->RPR1 = (uint32_t)(GPIO_PIN_8 | GPIO_PIN_13);
    EXTI->FPR1 = (uint32_t)(GPIO_PIN_8 | GPIO_PIN_13);

    HAL_NVIC_SetPriority(EXTI4_15_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}

void Error_Handler(void) {
    __disable_irq();
    while (1) {}
}
