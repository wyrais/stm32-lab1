/* USER CODE BEGIN Header */
/**
  * @file    main.c
  * @brief   Heliostat 2-axis Solar Tracker + Sensor Bring-up
  */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "platform_bus.h"
#include "devices.h"
#include "heliostat_app.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define JOURNAL_SIZE        16
/* USER CODE END PD */

/* Private variables */
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

typedef struct {
    uint32_t timestamp_s;
    uint8_t az;
    uint8_t el;
    uint16_t avg_light;
    char mode;
} JournalEntry_t;

static HeliostatState_t helio_state;
static HeliostatConfig_t helio_cfg = {
    .az_offset = 0,
    .el_offset = 0,
    .night_thresh = 450,
    .deadband = 60,
    .force_park = false
};

static JournalEntry_t journal[JOURNAL_SIZE];
static uint8_t journal_head = 0;
static uint8_t journal_count = 0;

static char cli_buf[64];
static uint8_t cli_idx = 0;

/* USER CODE END PV */

/* Function prototypes */
void SystemClock_Config(void);
void Error_Handler(void);

static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);

/* USER CODE BEGIN PFP */

static void Journal_Add(
    uint32_t t_s,
    uint8_t az,
    uint8_t el,
    uint16_t light,
    char mode
);

static void Journal_Print(void);
static void Run_SelfTest(void);
static void CLI_ProcessCommand(char *cmd);

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static void Journal_Add(
    uint32_t t_s,
    uint8_t az,
    uint8_t el,
    uint16_t light,
    char mode
)
{
    journal[journal_head].timestamp_s = t_s;
    journal[journal_head].az = az;
    journal[journal_head].el = el;
    journal[journal_head].avg_light = light;
    journal[journal_head].mode = mode;

    journal_head = (uint8_t)((journal_head + 1U) % JOURNAL_SIZE);

    if (journal_count < JOURNAL_SIZE) {
        journal_count++;
    }
}

static void Journal_Print(void)
{
    char line[96];

    snprintf(
        line,
        sizeof(line),
        "--- JOURNAL (%u entries) ---\r\n",
        journal_count
    );

    platform_uart_print(line);

    for (uint8_t i = 0; i < journal_count; i++) {

        uint8_t idx = (uint8_t)(
            (journal_head + JOURNAL_SIZE - journal_count + i)
            % JOURNAL_SIZE
        );

        snprintf(
            line,
            sizeof(line),
            "#%u t=%lus AZ=%u EL=%u LIGHT=%u MODE=%c\r\n",
            (unsigned)(i + 1U),
            (unsigned long)journal[idx].timestamp_s,
            journal[idx].az,
            journal[idx].el,
            journal[idx].avg_light,
            journal[idx].mode
        );

        platform_uart_print(line);
    }
}

static void Run_SelfTest(void)
{
    char buf[160];

    platform_uart_print("\r\n=== SELF-TEST START ===\r\n");

    /* 1. MPU6050 I2C read + wake via Devices layer */
    HAL_Delay(100);

    if (mpu6050_init()) {
        platform_uart_print("[I2C1][MPU6050] OK ADDR=0x68 WHO_AM_I=0x68\r\n");
    } else {
        platform_uart_print("[I2C1][MPU6050] INIT FAIL\r\n");
    }

    /* 2. SPI1 SD probe via Devices layer */
    uint8_t rx0 = 0xFF;
    bool spi_ok = sd_card_probe_cmd0(&rx0);

    snprintf(
        buf,
        sizeof(buf),
        "[SPI1][SD CS=PB10] %s RX0=0x%02X\r\n",
        spi_ok ? "OK" : "FAIL",
        rx0
    );

    platform_uart_print(buf);

    /* 3. ADC 4-channel LDR read via Devices layer */
    LdrSample_t ldr = ldr_array_read();

    snprintf(
        buf,
        sizeof(buf),
        "[ADC1] TL=%u TR=%u BL=%u BR=%u\r\n",
        ldr.tl, ldr.tr, ldr.bl, ldr.br
    );

    platform_uart_print(buf);

    /* 4. Servo PWM test via Devices layer */
    servo_gimbal_set_angles(90, 45);

    platform_uart_print("[TIM3][PWM] AZ=90 EL=45\r\n");

    platform_uart_print("=== SELF-TEST COMPLETE ===\r\n\r\n");
}

static void CLI_ProcessCommand(char *cmd)
{
    char out[128];

    if (strcmp(cmd, "HELP") == 0) {

        platform_uart_print(
            "Commands: HELP, STATUS, TEST, CAL <az> <el>, "
            "PARK, AUTO, SET <night_th> <deadband>, LOG\r\n"
        );

    } else if (strcmp(cmd, "STATUS") == 0) {

        snprintf(
            out,
            sizeof(out),
            "[CFG] AZ_OFF=%d EL_OFF=%d NIGHT_TH=%u "
            "DEADBAND=%u MODE=%s\r\n",
            helio_cfg.az_offset,
            helio_cfg.el_offset,
            helio_cfg.night_thresh,
            helio_cfg.deadband,
            helio_cfg.force_park ? "PARK" : "AUTO"
        );

        platform_uart_print(out);

    } else if (strcmp(cmd, "TEST") == 0) {

        Run_SelfTest();

    } else if (strncmp(cmd, "CAL ", 4) == 0) {

        int a = 0;
        int e = 0;

        if (sscanf(cmd + 4, "%d %d", &a, &e) == 2) {

            if (a < -90) a = -90;
            if (a > 90) a = 90;

            if (e < -90) e = -90;
            if (e > 90) e = 90;

            helio_cfg.az_offset = (int8_t)a;
            helio_cfg.el_offset = (int8_t)e;

            snprintf(
                out,
                sizeof(out),
                "[CLI] Calibration: AZ_OFF=%d EL_OFF=%d\r\n",
                helio_cfg.az_offset,
                helio_cfg.el_offset
            );

            platform_uart_print(out);

        } else {

            platform_uart_print("[ERR] Usage: CAL <az_off> <el_off>\r\n");
        }

    } else if (strcmp(cmd, "PARK") == 0) {

        helio_cfg.force_park = true;
        platform_uart_print("[CLI] PARK mode enabled\r\n");

    } else if (strcmp(cmd, "AUTO") == 0) {

        helio_cfg.force_park = false;
        platform_uart_print("[CLI] AUTO mode enabled\r\n");

    } else if (strncmp(cmd, "SET ", 4) == 0) {

        unsigned nt = 0;
        unsigned db = 0;

        if (sscanf(cmd + 4, "%u %u", &nt, &db) == 2) {

            if (nt > 4095U) nt = 4095U;
            if (db > 4095U) db = 4095U;

            helio_cfg.night_thresh = (uint16_t)nt;
            helio_cfg.deadband = (uint16_t)db;

            snprintf(
                out,
                sizeof(out),
                "[CLI] NIGHT_TH=%u DEADBAND=%u\r\n",
                helio_cfg.night_thresh,
                helio_cfg.deadband
            );

            platform_uart_print(out);

        } else {

            platform_uart_print("[ERR] Usage: SET <night_th> <deadband>\r\n");
        }

    } else if (strcmp(cmd, "LOG") == 0) {

        Journal_Print();

    } else if (strlen(cmd) > 0) {

        platform_uart_print("[ERR] Unknown command. Type HELP\r\n");
    }
}

/* USER CODE END 0 */

/**
  * @brief Application entry point
  */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();

    MX_USART2_UART_Init();
    MX_USART1_UART_Init();

    MX_ADC1_Init();
    MX_TIM3_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();

    /* USER CODE BEGIN 2 */

    /* Keep SD card deselected */
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_10,
        GPIO_PIN_SET
    );

    /* Start servo PWM outputs */
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }

    heliostat_state_init(&helio_state);
    servo_gimbal_set_angles(helio_state.out_az, helio_state.out_el);

    platform_uart_print("\r\n=== HELIOSTAT BOOT ===\r\n");
    platform_uart_print("[FW] layered-arch-v1 " __DATE__ " " __TIME__ "\r\n");

    Run_SelfTest();

    platform_uart_print("=== HELIOSTAT READY ===\r\n");
    platform_uart_print("Type HELP for commands\r\n");

    uint32_t last_ctrl_tick = platform_millis();
    uint32_t last_log_tick = platform_millis();

    /* USER CODE END 2 */

    while (1)
    {
        /* UART CLI reception */
        uint8_t ch = 0;

        if (HAL_UART_Receive(&huart2, &ch, 1, 1) == HAL_OK) {

            if (ch == '\r' || ch == '\n') {

                if (cli_idx > 0U) {

                    cli_buf[cli_idx] = '\0';

                    CLI_ProcessCommand(cli_buf);

                    cli_idx = 0;
                }

            } else if (ch == 8U || ch == 127U) {

                if (cli_idx > 0U) {
                    cli_idx--;
                }

            } else if (cli_idx < (sizeof(cli_buf) - 1U)) {

                cli_buf[cli_idx++] = (char)ch;
            }
        }

        uint32_t now = platform_millis();

        /* Control loop every 250 ms */
        if ((now - last_ctrl_tick) >= 250U) {

            last_ctrl_tick = now;

            /* 1. Read LDR sensors via Devices layer */
            LdrSample_t ldr = ldr_array_read();

            /* 2. Compute pure control step via App layer */
            heliostat_step(
                &helio_state,
                &helio_cfg,
                ldr.tl,
                ldr.tr,
                ldr.bl,
                ldr.br
            );

            /* 3. Update LEDs and Servo actuators via Devices layer */
            status_leds_update(helio_state.is_park);
            servo_gimbal_set_angles(helio_state.out_az, helio_state.out_el);

            /* Telemetry every 1000 ms */
            if ((now - last_log_tick) >= 1000U) {

                last_log_tick = now;

                char mode_ch = helio_state.is_park ? 'P' : 'T';

                Journal_Add(
                    now / 1000U,
                    helio_state.out_az,
                    helio_state.out_el,
                    helio_state.avg_light,
                    mode_ch
                );

                /* Read accelerometer registers from MPU6050 via Devices layer */
                ImuSample_t imu = mpu6050_read_accel();

                char tele[160];

                snprintf(
                    tele,
                    sizeof(tele),
                    "[%s] TL:%4u TR:%4u BL:%4u BR:%4u "
                    "| AZ:%3u EL:%3u | MPU:%s\r\n",
                    helio_state.is_park ? "PARK" : "TRCK",
                    ldr.tl,
                    ldr.tr,
                    ldr.bl,
                    ldr.br,
                    helio_state.out_az,
                    helio_state.out_el,
                    imu.valid ? "OK" : "FAIL"
                );

                platform_uart_print(tele);
            }
        }
    }
}

/**
  * @brief System Clock Configuration
  * @note HSI 48 MHz
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_1
        ) != HAL_OK) {
        Error_Handler();
    }
}

/* ADC1 */
static void MX_ADC1_Init(void)
{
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
    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.SamplingTimeCommon1 =
        ADC_SAMPLETIME_160CYCLES_5;
    hadc1.Init.OversamplingMode = DISABLE;
    hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;

    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    sConfig.Channel = ADC_CHANNEL_0;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
    sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
        Error_Handler();
    }
}

/* I2C1 */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;

    /*
     * STM32C031:
     * I2C kernel clock = PCLK1 = 48 MHz
     * I2C bus speed    = 100 kHz (Standard Mode)
     *
     * TIMINGR for 48 MHz, Standard Mode 100 kHz:
     * PRESC   = 0xB
     * SCLDEL  = 0x4
     * SDADEL  = 0x2
     * SCLH    = 0x0F
     * SCLL    = 0x13
     */
    hi2c1.Init.Timing = 0xB0420F13;

    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE
        ) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_I2CEx_ConfigDigitalFilter(
            &hi2c1,
            0
        ) != HAL_OK)
    {
        Error_Handler();
    }
}

/* SPI1 */
static void MX_SPI1_Init(void)
{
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

    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

/* TIM3 PWM */
static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim3.Instance = TIM3;

    htim3.Init.Prescaler = 47;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 19999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(
            &htim3,
            &sClockSourceConfig
        ) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim3,
            &sMasterConfig
        ) != HAL_OK) {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim3,
            &sConfigOC,
            TIM_CHANNEL_1
        ) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(
            &htim3,
            &sConfigOC,
            TIM_CHANNEL_2
        ) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim3);
}

/* USART1 */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;

    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

/* USART2 - console UART */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;

    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

/* GPIO */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Initial output states */
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_11,
        GPIO_PIN_RESET
    );

    /* SD card CS must be inactive HIGH */
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_10,
        GPIO_PIN_SET
    );

    GPIO_InitStruct.Pin =
        GPIO_PIN_1 |
        GPIO_PIN_2 |
        GPIO_PIN_10 |
        GPIO_PIN_11;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* Error handler */
void Error_Handler(void)
{
    __disable_irq();

    while (1) {
    }
}
