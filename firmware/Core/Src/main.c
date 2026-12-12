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
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define MPU6050_ADDR        (0x68 << 1)
#define MPU6050_REG_WHOAMI  0x75
#define MPU6050_REG_PWR1    0x6B
#define MPU6050_REG_ACCEL   0x3B

/*
 * I2C diagnostic switch:
 *  1 = read registers as Transmit(reg) + STOP, then Receive (no repeated START)
 *  0 = original HAL_I2C_Mem_Read (repeated START via SOFTEND/TC)
 * Wokwi's STM32C031 I2C model stalls after the register byte in Mem_Read.
 */
#define MPU_SPLIT_READ      1

#define JOURNAL_SIZE        16
#define SERVO_MIN_US        500U
#define SERVO_MAX_US        2500U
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

static uint8_t cur_az = 90;
static uint8_t cur_el = 45;

static int8_t az_offset = 0;
static int8_t el_offset = 0;

static uint16_t night_thresh = 450;
static uint16_t deadband = 60;

static uint8_t force_park = 0;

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

static void UART_Print(const char *msg);
static void Servo_SetAngle(uint32_t channel, uint8_t angle);
static uint16_t ADC_ReadOneChannel(uint32_t channel);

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

static void UART_Print(const char *msg)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)msg,
        (uint16_t)strlen(msg),
        100
    );
}


static void Servo_SetAngle(uint32_t channel, uint8_t angle)
{
    if (angle > 180U) {
        angle = 180U;
    }

    uint32_t pulse =
        SERVO_MIN_US +
        ((uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US)) / 180U;

    __HAL_TIM_SET_COMPARE(&htim3, channel, pulse);
}


static uint16_t ADC_ReadOneChannel(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    sConfig.Channel = channel;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
    sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

    if (HAL_ADC_Stop(&hadc1) != HAL_OK) {
        /* ADC may already be stopped */
    }

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
        return 0;
    }

    /* Dummy conversion */
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return 0;
    }

    if (HAL_ADC_PollForConversion(&hadc1, 20) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }

    (void)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    /* Actual conversion */
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return 0;
    }

    if (HAL_ADC_PollForConversion(&hadc1, 20) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }

    uint16_t value = (uint16_t)HAL_ADC_GetValue(&hadc1);

    HAL_ADC_Stop(&hadc1);

    return value;
}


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

    UART_Print(line);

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

        UART_Print(line);
    }
}




static HAL_StatusTypeDef MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len, uint32_t timeout)
{
#if MPU_SPLIT_READ
    HAL_StatusTypeDef st =
        HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDR, &reg, 1, timeout);

    if (st != HAL_OK)
    {
        return st;
    }

    return HAL_I2C_Master_Receive(&hi2c1, MPU6050_ADDR, buf, len, timeout);
#else
    return HAL_I2C_Mem_Read(
        &hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, timeout);
#endif
}

static HAL_StatusTypeDef MPU_WriteReg(uint8_t reg, uint8_t value, uint32_t timeout)
{
    /*
     * Register-level write {reg, value} + STOP (reference-manual flow).
     * HAL_I2C_Master_Transmit with 2+ bytes stalls in Wokwi's STM32C031 model:
     * the second byte written right after TXIS is lost. Here the second byte is
     * sent only after the first one has gone out (short, legal clock stretch).
     */
    uint32_t t0 = HAL_GetTick();
    uint8_t ok = 1;

    /* Bus must be idle */
    while ((I2C1->ISR & I2C_ISR_BUSY) != 0U)
    {
        if ((HAL_GetTick() - t0) > 25U) { ok = 0; break; }
    }

    if (ok)
    {
        I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;

        I2C1->TXDR = reg;   /* preload first byte */
        I2C1->CR2  = ((uint32_t)MPU6050_ADDR & I2C_CR2_SADD)
                   | (2UL << I2C_CR2_NBYTES_Pos)
                   | I2C_CR2_AUTOEND
                   | I2C_CR2_START;

        HAL_Delay(2);       /* let address + first byte finish */

        t0 = HAL_GetTick();
        while ((I2C1->ISR & (I2C_ISR_TXIS | I2C_ISR_TXE)) == 0U)
        {
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > timeout))
            {
                ok = 0; break;
            }
        }
    }

    if (ok && ((I2C1->ISR & I2C_ISR_NACKF) == 0U))
    {
        I2C1->TXDR = value;

        t0 = HAL_GetTick();
        while ((I2C1->ISR & I2C_ISR_STOPF) == 0U)
        {
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > timeout))
            {
                ok = 0; break;
            }
        }
    }
    else
    {
        ok = 0;
    }

    if (ok)
    {
        I2C1->ICR = I2C_ICR_STOPCF;
        I2C1->CR2 = 0U;
        return HAL_OK;
    }

    /* Failure: release the peripheral (PE low/high) so the bus is not left hung */
    I2C1->CR1 &= ~I2C_CR1_PE;
    HAL_Delay(1);
    I2C1->CR1 |= I2C_CR1_PE;

    return HAL_ERROR;
}

static void Run_SelfTest(void)
{
    char buf[160];

    UART_Print("\r\n=== SELF-TEST START ===\r\n");

    /* 1. MPU6050 direct I2C read */

    HAL_Delay(100);

    uint8_t whoami = 0xFF;

    HAL_StatusTypeDef read_status =
        MPU_ReadRegs(MPU6050_REG_WHOAMI, &whoami, 1, 1000);

    uint32_t i2c_error = HAL_I2C_GetError(&hi2c1);

    uint8_t bus_busy =
        (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET);

    uint8_t scl =
        (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);

    uint8_t sda =
        (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);

    if (read_status == HAL_OK && whoami == 0x68)
    {
        uint8_t wake = 0x00;

        HAL_StatusTypeDef wake_status =
            MPU_WriteReg(MPU6050_REG_PWR1, wake, 1000);

        if (wake_status == HAL_OK)
        {
            UART_Print(
                "[I2C1][MPU6050] OK ADDR=0x68 WHO_AM_I=0x68\r\n"
            );
        }
        else
        {
            snprintf(
                buf,
                sizeof(buf),
                "[MPU6050] WAKE FAIL ERR=0x%08lX ISR=0x%08lX CR2=0x%08lX\r\n",
                (unsigned long)HAL_I2C_GetError(&hi2c1),
                (unsigned long)I2C1->ISR,
                (unsigned long)I2C1->CR2
            );

            UART_Print(buf);
        }
    }
    else
    {
        snprintf(
            buf,
            sizeof(buf),
            "[I2C1][MPU6050] READ FAIL STATUS=%d WHO=0x%02X ERR=0x%08lX BUSY=%u SCL=%u SDA=%u"
            " ISR=0x%08lX CR2=0x%08lX\r\n",
            (int)read_status,
            whoami,
            (unsigned long)i2c_error,
            (unsigned)bus_busy,
            (unsigned)scl,
            (unsigned)sda,
            (unsigned long)I2C1->ISR,
            (unsigned long)I2C1->CR2
        );

        UART_Print(buf);
    }

    /* 2. SPI1 test */

    uint8_t tx_cmd[6] = {
        0x40, 0x00, 0x00, 0x00, 0x00, 0x95
    };

    uint8_t rx_buf[6] = {0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);

    HAL_StatusTypeDef spi_status =
        HAL_SPI_TransmitReceive(
            &hspi1,
            tx_cmd,
            rx_buf,
            6,
            100
        );

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);

    snprintf(
        buf,
        sizeof(buf),
        "[SPI1][SD CS=PB10] %s RX0=0x%02X\r\n",
        (spi_status == HAL_OK) ? "OK" : "FAIL",
        rx_buf[0]
    );

    UART_Print(buf);

    /* 3. ADC test */

    uint16_t tl = ADC_ReadOneChannel(ADC_CHANNEL_0);
    uint16_t tr = ADC_ReadOneChannel(ADC_CHANNEL_1);
    uint16_t bl = ADC_ReadOneChannel(ADC_CHANNEL_4);
    uint16_t br = ADC_ReadOneChannel(ADC_CHANNEL_17);

    snprintf(
        buf,
        sizeof(buf),
        "[ADC1] TL=%u TR=%u BL=%u BR=%u\r\n",
        tl, tr, bl, br
    );

    UART_Print(buf);

    /* 4. Servo PWM test */

    Servo_SetAngle(TIM_CHANNEL_1, 90);
    Servo_SetAngle(TIM_CHANNEL_2, 45);

    UART_Print("[TIM3][PWM] AZ=90 EL=45\r\n");

    UART_Print("=== SELF-TEST COMPLETE ===\r\n\r\n");
}


static void CLI_ProcessCommand(char *cmd)
{
    char out[128];

    if (strcmp(cmd, "HELP") == 0) {

        UART_Print(
            "Commands: HELP, STATUS, TEST, CAL <az> <el>, "
            "PARK, AUTO, SET <night_th> <deadband>, LOG\r\n"
        );

    } else if (strcmp(cmd, "STATUS") == 0) {

        snprintf(
            out,
            sizeof(out),
            "[CFG] AZ_OFF=%d EL_OFF=%d NIGHT_TH=%u "
            "DEADBAND=%u MODE=%s\r\n",
            az_offset,
            el_offset,
            night_thresh,
            deadband,
            force_park ? "PARK" : "AUTO"
        );

        UART_Print(out);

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

            az_offset = (int8_t)a;
            el_offset = (int8_t)e;

            snprintf(
                out,
                sizeof(out),
                "[CLI] Calibration: AZ_OFF=%d EL_OFF=%d\r\n",
                az_offset,
                el_offset
            );

            UART_Print(out);

        } else {

            UART_Print("[ERR] Usage: CAL <az_off> <el_off>\r\n");
        }

    } else if (strcmp(cmd, "PARK") == 0) {

        force_park = 1;
        UART_Print("[CLI] PARK mode enabled\r\n");

    } else if (strcmp(cmd, "AUTO") == 0) {

        force_park = 0;
        UART_Print("[CLI] AUTO mode enabled\r\n");

    } else if (strncmp(cmd, "SET ", 4) == 0) {

        unsigned nt = 0;
        unsigned db = 0;

        if (sscanf(cmd + 4, "%u %u", &nt, &db) == 2) {

            if (nt > 4095U) nt = 4095U;
            if (db > 4095U) db = 4095U;

            night_thresh = (uint16_t)nt;
            deadband = (uint16_t)db;

            snprintf(
                out,
                sizeof(out),
                "[CLI] NIGHT_TH=%u DEADBAND=%u\r\n",
                night_thresh,
                deadband
            );

            UART_Print(out);

        } else {

            UART_Print("[ERR] Usage: SET <night_th> <deadband>\r\n");
        }

    } else if (strcmp(cmd, "LOG") == 0) {

        Journal_Print();

    } else if (strlen(cmd) > 0) {

        UART_Print("[ERR] Unknown command. Type HELP\r\n");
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

    Servo_SetAngle(TIM_CHANNEL_1, cur_az);
    Servo_SetAngle(TIM_CHANNEL_2, cur_el);

    UART_Print("\r\n=== HELIOSTAT BOOT ===\r\n");
    UART_Print("[FW] i2c-regwrite-v3 " __DATE__ " " __TIME__ "\r\n");

    Run_SelfTest();

    UART_Print("=== HELIOSTAT READY ===\r\n");
    UART_Print("Type HELP for commands\r\n");

    uint32_t last_ctrl_tick = HAL_GetTick();
    uint32_t last_log_tick = HAL_GetTick();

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

        uint32_t now = HAL_GetTick();

        /* Control loop every 250 ms */

        if ((now - last_ctrl_tick) >= 250U) {

            last_ctrl_tick = now;

            HAL_GPIO_WritePin(
                GPIOB,
                GPIO_PIN_11,
                GPIO_PIN_SET
            );

            uint16_t tl = ADC_ReadOneChannel(ADC_CHANNEL_0);
            uint16_t tr = ADC_ReadOneChannel(ADC_CHANNEL_1);
            uint16_t bl = ADC_ReadOneChannel(ADC_CHANNEL_4);
            uint16_t br = ADC_ReadOneChannel(ADC_CHANNEL_17);

            HAL_GPIO_WritePin(
                GPIOB,
                GPIO_PIN_11,
                GPIO_PIN_RESET
            );

            uint16_t avg_light = (uint16_t)(
                ((uint32_t)tl + tr + bl + br) / 4U
            );

            uint8_t is_park =
                (force_park || (avg_light < night_thresh)) ? 1U : 0U;

            if (is_park) {

                /* Green OFF, Yellow ON */

                HAL_GPIO_WritePin(
                    GPIOB,
                    GPIO_PIN_1,
                    GPIO_PIN_RESET
                );

                HAL_GPIO_WritePin(
                    GPIOB,
                    GPIO_PIN_2,
                    GPIO_PIN_SET
                );

                /* Park azimuth at 90 degrees */

                if (cur_az < 90U) {
                    uint8_t diff = (uint8_t)(90U - cur_az);
                    cur_az += (diff > 4U) ? 4U : diff;
                } else if (cur_az > 90U) {
                    uint8_t diff = (uint8_t)(cur_az - 90U);
                    cur_az -= (diff > 4U) ? 4U : diff;
                }

                /* Park elevation at 0 degrees */

                if (cur_el > 0U) {
                    cur_el -= (cur_el > 4U) ? 4U : cur_el;
                }

            } else {

                /* Green ON, Yellow OFF */

                HAL_GPIO_WritePin(
                    GPIOB,
                    GPIO_PIN_1,
                    GPIO_PIN_SET
                );

                HAL_GPIO_WritePin(
                    GPIOB,
                    GPIO_PIN_2,
                    GPIO_PIN_RESET
                );

                int32_t dx =
                    ((int32_t)tr + (int32_t)br) -
                    ((int32_t)tl + (int32_t)bl);

                int32_t dy =
                    ((int32_t)tl + (int32_t)tr) -
                    ((int32_t)bl + (int32_t)br);

                /* Azimuth control */

                if (dx > (int32_t)deadband) {

                    uint8_t step = (dx > 400) ? 4U : 1U;

                    cur_az = (cur_az + step <= 180U)
                        ? (uint8_t)(cur_az + step)
                        : 180U;

                } else if (dx < -(int32_t)deadband) {

                    uint8_t step = (-dx > 400) ? 4U : 1U;

                    cur_az = (cur_az >= step)
                        ? (uint8_t)(cur_az - step)
                        : 0U;
                }

                /* Elevation control */

                if (dy > (int32_t)deadband) {

                    uint8_t step = (dy > 400) ? 4U : 1U;

                    cur_el = (cur_el + step <= 180U)
                        ? (uint8_t)(cur_el + step)
                        : 180U;

                } else if (dy < -(int32_t)deadband) {

                    uint8_t step = (-dy > 400) ? 4U : 1U;

                    cur_el = (cur_el >= step)
                        ? (uint8_t)(cur_el - step)
                        : 0U;
                }
            }

            /* Apply calibration offsets */

            int16_t out_az = (int16_t)cur_az + az_offset;
            int16_t out_el = (int16_t)cur_el + el_offset;

            if (out_az < 0) out_az = 0;
            if (out_az > 180) out_az = 180;

            if (out_el < 0) out_el = 0;
            if (out_el > 180) out_el = 180;

            Servo_SetAngle(
                TIM_CHANNEL_1,
                (uint8_t)out_az
            );

            Servo_SetAngle(
                TIM_CHANNEL_2,
                (uint8_t)out_el
            );

            /* Telemetry every 1000 ms */

            if ((now - last_log_tick) >= 1000U) {

                last_log_tick = now;

                char mode_ch = is_park ? 'P' : 'T';

                Journal_Add(
                    now / 1000U,
                    (uint8_t)out_az,
                    (uint8_t)out_el,
                    avg_light,
                    mode_ch
                );

                /* Read accelerometer registers from MPU6050 */

                uint8_t acc_raw[6] = {0};

                HAL_StatusTypeDef imu_status =
                    MPU_ReadRegs(MPU6050_REG_ACCEL, acc_raw, 6, 100);

                char tele[160];

                snprintf(
                    tele,
                    sizeof(tele),
                    "[%s] TL:%4u TR:%4u BL:%4u BR:%4u "
                    "| AZ:%3d EL:%3d | MPU:%s\r\n",
                    is_park ? "PARK" : "TRCK",
                    tl,
                    tr,
                    bl,
                    br,
                    out_az,
                    out_el,
                    (imu_status == HAL_OK) ? "OK" : "FAIL"
                );

                UART_Print(tele);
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
