#include "platform_bus.h"
#include "perf.h"
#include "main.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart2;

#define UART_RX_RING_SIZE 128U

static volatile uint8_t s_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_rx_dropped = 0U;

static bool s_i2c_fault_sim = false;
static bool s_i2c_fault_busy = false;
static uint32_t s_i2c_timeout_ms = 100U;

static SemaphoreHandle_t s_uart_mutex = NULL;
static SemaphoreHandle_t s_i2c_mutex = NULL;
static TaskHandle_t s_cli_task = NULL;
static TaskHandle_t s_btn_task = NULL;
static volatile uint32_t s_os_switches = 0U;
static volatile uint32_t s_bus_timeouts = 0U;

void platform_os_bind(void *uart_mtx, void *i2c_mtx, void *cli_task, void *btn_task) {
    s_uart_mutex = (SemaphoreHandle_t)uart_mtx;
    s_i2c_mutex  = (SemaphoreHandle_t)i2c_mtx;
    s_cli_task   = (TaskHandle_t)cli_task;
    s_btn_task   = (TaskHandle_t)btn_task;
}

void platform_os_notify_button_from_isr(void) {
    if (s_btn_task != NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_btn_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

uint32_t platform_os_get_bus_timeouts(void) {
    return s_bus_timeouts;
}

void platform_i2c_set_fault_busy(bool busy) {
    s_i2c_fault_busy = busy;
}

void platform_i2c_set_fault(bool enabled, uint32_t timeout_ms) {
    s_i2c_fault_sim = enabled;
    if (timeout_ms > 0U) {
        s_i2c_timeout_ms = timeout_ms;
    }
}

bool platform_i2c_get_fault(void) {
    return s_i2c_fault_sim;
}

uint32_t platform_i2c_get_timeout_ms(void) {
    return s_i2c_timeout_ms;
}

bool platform_i2c_read_regs(uint8_t dev_addr7, uint8_t reg, uint8_t *buf, uint16_t len) {
    bool locked = false;
    if (s_i2c_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
            s_bus_timeouts++;
            return false;
        }
        locked = true;
    }

    uint8_t effective_addr = s_i2c_fault_sim ? 0x69U : dev_addr7;
    uint16_t addr8 = (uint16_t)(effective_addr << 1);
    bool ok = false;

    if (s_i2c_fault_sim) {
        if (!s_i2c_fault_busy && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            vTaskDelay(pdMS_TO_TICKS(s_i2c_timeout_ms));
        } else {
            HAL_Delay(s_i2c_timeout_ms);
        }
        ok = false;
    } else {
        if (HAL_I2C_Master_Transmit(&hi2c1, addr8, &reg, 1, s_i2c_timeout_ms) == HAL_OK) {
            ok = (HAL_I2C_Master_Receive(&hi2c1, addr8, buf, len, s_i2c_timeout_ms) == HAL_OK);
        }
    }

    if (locked) {
        xSemaphoreGive(s_i2c_mutex);
    }
    return ok;
}

bool platform_i2c_write_reg(uint8_t dev_addr7, uint8_t reg, uint8_t value) {
    if (s_i2c_fault_sim) {
        if (!s_i2c_fault_busy && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            vTaskDelay(pdMS_TO_TICKS(s_i2c_timeout_ms));
        } else {
            HAL_Delay(s_i2c_timeout_ms);
        }
        return false;
    }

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
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > s_i2c_timeout_ms)) {
                ok = 0; break;
            }
        }
    }
    if (ok && ((I2C1->ISR & I2C_ISR_NACKF) == 0U)) {
        I2C1->TXDR = value;
        t0 = HAL_GetTick();
        while ((I2C1->ISR & I2C_ISR_STOPF) == 0U) {
            if (((I2C1->ISR & I2C_ISR_NACKF) != 0U) || ((HAL_GetTick() - t0) > s_i2c_timeout_ms)) {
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
    out_vals[0] = read_adc_single(ADC_CHANNEL_0);
    out_vals[1] = read_adc_single(ADC_CHANNEL_1);
    out_vals[2] = read_adc_single(ADC_CHANNEL_4);
    out_vals[3] = read_adc_single(ADC_CHANNEL_17);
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
    bool locked = false;
    if (s_uart_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            locked = true;
        }
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)str, (uint16_t)strlen(str), 250);
    if (locked) {
        xSemaphoreGive(s_uart_mutex);
    }
}

uint32_t platform_millis(void) {
    return HAL_GetTick();
}

void platform_uart_rx_start_it(void) {
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    SET_BIT(huart2.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void platform_isr_uart2_rx(void) {
    BaseType_t woken = pdFALSE;
    bool line_ready = false;
    uint32_t isr = huart2.Instance->ISR;
    if ((isr & USART_ISR_ORE) != 0U) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    while ((huart2.Instance->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)(huart2.Instance->RDR & 0xFFU);
        uint16_t next = (uint16_t)((s_rx_head + 1U) % UART_RX_RING_SIZE);
        if (next == s_rx_tail) {
            s_rx_dropped++;
        } else {
            s_rx_ring[s_rx_head] = b;
            s_rx_head = next;
        }
        if (b == '\n' || b == '\r') {
            line_ready = true;
        }
    }
    if (line_ready && s_cli_task != NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        vTaskNotifyGiveFromISR(s_cli_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

bool platform_uart_rx_pop(uint8_t *out_byte) {
    if (s_rx_head == s_rx_tail) {
        return false;
    }
    *out_byte = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % UART_RX_RING_SIZE);
    return true;
}

uint32_t platform_uart_rx_dropped(void) {
    return s_rx_dropped;
}

void platform_uart_rx_reset_stats(void) {
    __disable_irq();
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_dropped = 0U;
    __enable_irq();
}

void platform_probe_set(uint8_t probe_idx, bool high) {
    uint16_t pin = 0U;
    switch (probe_idx) {
        case 0U: pin = GPIO_PIN_11; break; /* D3: IDLE / main loop */
        case 1U: pin = GPIO_PIN_12; break; /* D4: imu task */
        case 2U: pin = GPIO_PIN_13; break; /* D5: long DUMP op */
        case 3U: pin = GPIO_PIN_14; break; /* D6: button reaction */
        default: return;
    }
    if (high) {
        GPIOB->BSRR = (uint32_t)pin;
    } else {
        GPIOB->BSRR = ((uint32_t)pin << 16);
    }
}
