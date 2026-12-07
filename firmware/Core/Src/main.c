
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);

/* ================= HELIOSTAT CONFIG ================= */

typedef struct {
    int16_t az_offset;
    int16_t el_offset;
    uint16_t night_thresh;
    uint16_t deadband;
} CalibConfig_t;

typedef struct {
    uint32_t tick_s;
    uint8_t az;
    uint8_t el;
    uint16_t avg_light;
    char mode;
} LogEntry_t;

#define LOG_SIZE 16

static LogEntry_t flash_log[LOG_SIZE];
static uint8_t log_head = 0;
static uint8_t log_count = 0;

static CalibConfig_t cfg = {
    .az_offset = 0,
    .el_offset = 0,
    .night_thresh = 450,
    .deadband = 60
};

static int16_t cur_az = 90;
static int16_t cur_el = 45;
static uint8_t manual_mode = 0;

static char cli_buf[64];
static uint8_t cli_idx = 0;

/* ================= UART OUTPUT ================= */

int _write(int fd, char *p, int n)
{
    HAL_StatusTypeDef status =
        HAL_UART_Transmit(&huart2, (uint8_t *)p,
                          (uint16_t)n, HAL_MAX_DELAY);

    return (status == HAL_OK) ? n : -1;
}

/* ================= SERVO CONTROL ================= */

static void Servo_SetAngle(uint32_t channel, int16_t angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    uint32_t pulse = 500 + ((uint32_t)angle * 2000) / 180;

    __HAL_TIM_SET_COMPARE(&htim3, channel, pulse);
}

/* ================= ADC: FOUR PHOTORESISTORS ================= */

/*
 * Wokwi / NUCLEO-C031C6 sensor mapping:
 * TL: PA0 = ADC_CHANNEL_0
 * TR: PA1 = ADC_CHANNEL_1
 * BL: PA4 = ADC_CHANNEL_4
 * BR: PB0 = ADC_CHANNEL_17
 *
 * Returns the raw 12-bit ADC value (0..4095).
 */
static HAL_StatusTypeDef ADC_ReadOneChannel(uint32_t channel,
                                             uint16_t *value)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    if (value == NULL)
        return HAL_ERROR;

    sConfig.Channel = channel;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        printf("[ADC] Config error, channel=%lu\r\n",
               (unsigned long)channel);
        return HAL_ERROR;
    }

    /*
     * Take and discard one conversion after switching channels.
     * This helps the ADC input sampling capacitor settle.
     */
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        printf("[ADC] Start error, channel=%lu\r\n",
               (unsigned long)channel);
        return HAL_ERROR;
    }

    if (HAL_ADC_PollForConversion(&hadc1, 100) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        printf("[ADC] First conversion timeout, channel=%lu\r\n",
               (unsigned long)channel);
        return HAL_TIMEOUT;
    }

    (void)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    /* Read the channel again and keep this result. */
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        printf("[ADC] Restart error, channel=%lu\r\n",
               (unsigned long)channel);
        return HAL_ERROR;
    }

    if (HAL_ADC_PollForConversion(&hadc1, 100) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        printf("[ADC] Second conversion timeout, channel=%lu\r\n",
               (unsigned long)channel);
        return HAL_TIMEOUT;
    }

    *value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    return HAL_OK;
}

static void Read_Quadrant_Sensors(uint16_t *tl,
                                  uint16_t *tr,
                                  uint16_t *bl,
                                  uint16_t *br)
{
    uint16_t raw[4] = {0};

    *tl = 0;
    *tr = 0;
    *bl = 0;
    *br = 0;

    if (ADC_ReadOneChannel(ADC_CHANNEL_0, &raw[0]) != HAL_OK)
        printf("[ADC ERROR] TL / PA0\r\n");

    if (ADC_ReadOneChannel(ADC_CHANNEL_1, &raw[1]) != HAL_OK)
        printf("[ADC ERROR] TR / PA1\r\n");

    if (ADC_ReadOneChannel(ADC_CHANNEL_4, &raw[2]) != HAL_OK)
        printf("[ADC ERROR] BL / PA4\r\n");

    if (ADC_ReadOneChannel(ADC_CHANNEL_17, &raw[3]) != HAL_OK)
        printf("[ADC ERROR] BR / PB0\r\n");

    /* Raw values are printed BEFORE software inversion. */
    printf("[RAW] TL:%u TR:%u BL:%u BR:%u\r\n",
           raw[0], raw[1], raw[2], raw[3]);

    /* Keep the original inverted-value convention used by tracking. */
    *tl = 4095U - raw[0];
    *tr = 4095U - raw[1];
    *bl = 4095U - raw[2];
    *br = 4095U - raw[3];
}

/* ================= LOGGING ================= */

static void Save_Log(
    uint8_t az,
    uint8_t el,
    uint16_t light,
    char mode)
{
    flash_log[log_head].tick_s = HAL_GetTick() / 1000;
    flash_log[log_head].az = az;
    flash_log[log_head].el = el;
    flash_log[log_head].avg_light = light;
    flash_log[log_head].mode = mode;

    log_head = (log_head + 1) % LOG_SIZE;

    if (log_count < LOG_SIZE)
        log_count++;
}

/* ================= CLI COMMANDS ================= */

static void Process_CLI_Command(char *cmd)
{
    if (strcmp(cmd, "HELP") == 0 ||
        strcmp(cmd, "help") == 0)
    {
        printf("Commands: STATUS | LOG | PARK | AUTO | CAL <az_off> <el_off> | SET <az> <el>\r\n");
    }

    else if (strcmp(cmd, "STATUS") == 0)
    {
        printf("[CFG] AZ_OFF=%d EL_OFF=%d NIGHT_TH=%u DEADBAND=%u MODE=%s\r\n",
               cfg.az_offset, cfg.el_offset,
               cfg.night_thresh, cfg.deadband,
               manual_mode ? "MANUAL" : "AUTO");
    }

    else if (strcmp(cmd, "LOG") == 0)
    {
        printf("--- FLASH JOURNAL (%u entries) ---\r\n", log_count);

        for (uint8_t i = 0; i < log_count; i++)
        {
            uint8_t idx =
                (log_head + LOG_SIZE - log_count + i) % LOG_SIZE;

            printf("#%u t=%lus AZ=%u EL=%u LIGHT=%u MODE=%c\r\n",
                   i + 1,
                   (unsigned long)flash_log[idx].tick_s,
                   flash_log[idx].az,
                   flash_log[idx].el,
                   flash_log[idx].avg_light,
                   flash_log[idx].mode);
        }
    }

    else if (strcmp(cmd, "PARK") == 0)
    {
        manual_mode = 1;

        cur_az = 90;
        cur_el = 0;

        Servo_SetAngle(TIM_CHANNEL_1, cur_az + cfg.az_offset);
        Servo_SetAngle(TIM_CHANNEL_2, cur_el + cfg.el_offset);

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

        printf("[CLI] Forced PARK (AZ=90, EL=0)\r\n");
    }

    else if (strcmp(cmd, "AUTO") == 0)
    {
        manual_mode = 0;
        printf("[CLI] Switched to AUTO tracking\r\n");
    }

    else if (strncmp(cmd, "CAL ", 4) == 0)
    {
        int az_o = 0;
        int el_o = 0;

        if (sscanf(cmd + 4, "%d %d", &az_o, &el_o) == 2)
        {
            cfg.az_offset = (int16_t)az_o;
            cfg.el_offset = (int16_t)el_o;

            printf("[CLI] Calibration saved: AZ_OFF=%d, EL_OFF=%d\r\n",
                   cfg.az_offset, cfg.el_offset);
        }
        else
        {
            printf("[ERR] Usage: CAL <az_offset> <el_offset>\r\n");
        }
    }

    else if (strncmp(cmd, "SET ", 4) == 0)
    {
        int az = 90;
        int el = 45;

        if (sscanf(cmd + 4, "%d %d", &az, &el) == 2)
        {
            manual_mode = 1;

            cur_az = (int16_t)az;
            cur_el = (int16_t)el;

            Servo_SetAngle(TIM_CHANNEL_1, cur_az + cfg.az_offset);
            Servo_SetAngle(TIM_CHANNEL_2, cur_el + cfg.el_offset);

            printf("[CLI] Manual position: AZ=%d, EL=%d\r\n",
                   cur_az, cur_el);
        }
    }

    else if (strlen(cmd) > 0)
    {
        printf("[ERR] Unknown command '%s'. Type HELP\r\n", cmd);
    }
}

/* ================= UART CLI ================= */

static void Poll_UART_CLI(void)
{
    uint8_t ch;

    while (HAL_UART_Receive(&huart2, &ch, 1, 0) == HAL_OK)
    {
        if (ch == '\r' || ch == '\n')
        {
            if (cli_idx > 0)
            {
                cli_buf[cli_idx] = '\0';
                Process_CLI_Command(cli_buf);
                cli_idx = 0;
            }
        }
        else if (cli_idx < sizeof(cli_buf) - 1)
        {
            cli_buf[cli_idx++] = (char)ch;
        }
    }
}

/* ================= MAIN ================= */

int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_USART1_UART_Init();
    MX_ADC1_Init();
    MX_TIM3_Init();

    setvbuf(stdout, NULL, _IONBF, 0);

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

    Servo_SetAngle(TIM_CHANNEL_1, cur_az);
    Servo_SetAngle(TIM_CHANNEL_2, cur_el);

    BSP_LED_Init(LED_GREEN);

    printf("\r\n=== HELIOSTAT SOLAR TRACKER READY ===\r\n");
    printf("Type HELP for CLI commands\r\n");

    uint32_t last_step_ms = 0;
    uint32_t last_log_ms = 0;

    while (1)
    {
        Poll_UART_CLI();

        uint32_t now = HAL_GetTick();

        if (now - last_step_ms >= 250)
        {
            last_step_ms = now;

            uint16_t tl, tr, bl, br;

            Read_Quadrant_Sensors(&tl, &tr, &bl, &br);

            uint32_t avg =
                ((uint32_t)tl + tr + bl + br) / 4;

            char mode_char = 'T';

            if (manual_mode)
            {
                mode_char = 'M';
            }

            else if (avg < cfg.night_thresh)
            {
                mode_char = 'P';

                if (cur_az > 90)
                    cur_az -= 2;
                else if (cur_az < 90)
                    cur_az += 2;

                if (cur_el > 0)
                    cur_el -= 2;

                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
            }

            else
            {
                mode_char = 'T';

                int32_t diff_x =
                    ((int32_t)tr + br) -
                    ((int32_t)tl + bl);

                int32_t diff_y =
                    ((int32_t)tl + tr) -
                    ((int32_t)bl + br);

                if (diff_x > (int32_t)cfg.deadband)
                    cur_az += (diff_x > 400) ? 4 : 1;

                else if (diff_x < -(int32_t)cfg.deadband)
                    cur_az -= (diff_x < -400) ? 4 : 1;

                if (diff_y > (int32_t)cfg.deadband)
                    cur_el += (diff_y > 400) ? 4 : 1;

                else if (diff_y < -(int32_t)cfg.deadband)
                    cur_el -= (diff_y < -400) ? 4 : 1;

                if (cur_az < 0) cur_az = 0;
                if (cur_az > 180) cur_az = 180;

                if (cur_el < 0) cur_el = 0;
                if (cur_el > 180) cur_el = 180;

                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
            }

            Servo_SetAngle(TIM_CHANNEL_1, cur_az + cfg.az_offset);
            Servo_SetAngle(TIM_CHANNEL_2, cur_el + cfg.el_offset);

            if (now - last_log_ms >= 1000)
            {
                last_log_ms = now;

                BSP_LED_Toggle(LED_GREEN);

                Save_Log(
                    (uint8_t)cur_az,
                    (uint8_t)cur_el,
                    (uint16_t)avg,
                    mode_char
                );

                printf("[%s] TL:%4u TR:%4u BL:%4u BR:%4u | AZ:%3d EL:%3d\r\n",
                       (mode_char == 'P') ? "PARK" :
                       (mode_char == 'M') ? "MAN " : "TRCK",
                       tl, tr, bl, br,
                       cur_az, cur_el);
            }
        }
    }
}

/* ================= SYSTEM CLOCK ================= */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
        Error_Handler();

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
        Error_Handler();
}

/* ================= ADC1 INIT ================= */

static void MX_ADC1_Init(void)
{
    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;

    /* Single-channel conversion */
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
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

    hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;
    hadc1.Init.OversamplingMode = DISABLE;
    hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ================= TIM3 SERVO PWM ================= */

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
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
        Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
        Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
        Error_Handler();

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
        Error_Handler();

    HAL_TIM_MspPostInit(&htim3);
}

/* ================= USART1 ================= */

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
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart1) != HAL_OK)
        Error_Handler();
}

/* ================= USART2 ================= */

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
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2) != HAL_OK)
        Error_Handler();
}

/* ================= GPIO ================= */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_1 | GPIO_PIN_2,
        GPIO_PIN_RESET
    );

    GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* ================= ERROR HANDLER ================= */

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}
