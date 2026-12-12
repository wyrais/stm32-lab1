#include "platform_bus.h"
#include "main.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart2;

bool platform_i2c_read_regs(uint8_t dev_addr7, uint8_t reg, uint8_t *buf, uint16_t len) {
    uint16_t addr8 = (uint16_t)(dev_addr7 << 1);
    if (HAL_I2C_Master_Transmit(&hi2c1, addr8, &reg, 1, 100) != HAL_OK) {
        return false;
    }
    return HAL_I2C_Master_Receive(&hi2c1, addr8, buf, len, 100) == HAL_OK;
}

bool platform_i2c_write_reg(uint8_t dev_addr7, uint8_t reg, uint8_t value) {
    uint16_t addr8 = (uint16_t)(dev_addr7 << 1);
    uint32_t t0 = HAL_GetTick();
    uint8_t ok = 1;

    while ((I2C1->ISR & I2C_ISR_BUSY) != 0U) {
        if ((HAL_GetTick() - t0) > 25U) { ok = 0; break; }
    }
    if (ok) {
        I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
        I2C1->TXDR = reg;
        I2C1->CR2  = ((uint32_t)addr8 & I2C_CR2_SADD)
                   | (2UL << I2C_CR2_NBYTES_Pos)
                   | I2C_CR2_AUTOEND
                   | I2C_CR2_START;
        HAL_Delay(2);
        t0 = HAL_GetTick();
        while ((I2C1->ISR & (I2C_ISR_TXIS | I2C_ISR_TXE)) == 0U) {
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > 100U)) {
                ok = 0; break;
            }
        }
    }
    if (ok && ((I2C1->ISR & I2C_ISR_NACKF) == 0U)) {
        I2C1->TXDR = value;
        t0 = HAL_GetTick();
        while ((I2C1->ISR & I2C_ISR_STOPF) == 0U) {
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > 100U)) {
                ok = 0; break;
            }
        }
    } else {
        ok = 0;
    }
    if (ok) {
        I2C1->ICR = I2C_ICR_STOPCF;
        I2C1->CR2 = 0U;
        return true;
    }
    I2C1->CR1 &= ~I2C_CR1_PE;
    HAL_Delay(1);
    I2C1->CR1 |= I2C_CR1_PE;
    return false;
}

bool platform_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, len, 100);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    return (st == HAL_OK);
}

static uint16_t read_adc_single(uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
    sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;

    (void)HAL_ADC_Stop(&hadc1);
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) return 0;

    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
    if (HAL_ADC_PollForConversion(&hadc1, 20) != HAL_OK) { HAL_ADC_Stop(&hadc1); return 0; }
    (void)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
    if (HAL_ADC_PollForConversion(&hadc1, 20) != HAL_OK) { HAL_ADC_Stop(&hadc1); return 0; }
    uint16_t val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

bool platform_adc_read_4ch(uint16_t out_vals[4]) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    out_vals[0] = read_adc_single(ADC_CHANNEL_0);
    out_vals[1] = read_adc_single(ADC_CHANNEL_1);
    out_vals[2] = read_adc_single(ADC_CHANNEL_4);
    out_vals[3] = read_adc_single(ADC_CHANNEL_17);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    return true;
}

void platform_pwm_set_pulse_us(uint8_t channel, uint16_t pulse_us) {
    uint32_t tim_ch = (channel == 0) ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
    __HAL_TIM_SET_COMPARE(&htim3, tim_ch, pulse_us);
}

void platform_leds_set(bool green_on, bool yellow_on) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, green_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, yellow_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void platform_uart_print(const char *str) {
    HAL_UART_Transmit(&huart2, (uint8_t *)str, (uint16_t)strlen(str), 100);
}

uint32_t platform_millis(void) {
    return HAL_GetTick();
}
