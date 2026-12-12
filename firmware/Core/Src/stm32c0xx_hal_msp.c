
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32c0xx_hal_msp.c
  * @brief   MSP Initialization and De-Initialization
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

/* Function prototypes */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);


/**
  * @brief Global MSP Initialization
  */
void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}


/**
  * @brief ADC MSP Initialization
  */
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    if (hadc->Instance == ADC1)
    {
        /* ADC peripheral clock */

        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
        PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_SYSCLK;

        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
        {
            Error_Handler();
        }

        __HAL_RCC_ADC_CLK_ENABLE();

        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        /*
         * ADC1 input pins:
         *
         * PA0 = ADC_IN0
         * PA1 = ADC_IN1
         * PA4 = ADC_IN4
         * PB0 = ADC_IN17
         *
         * IMPORTANT:
         * PB0 uses ADC_CHANNEL_17, not ADC_CHANNEL_8.
         */

        GPIO_InitStruct.Pin =
            GPIO_PIN_0 |
            GPIO_PIN_1 |
            GPIO_PIN_4;

        GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
        GPIO_InitStruct.Pull = GPIO_NOPULL;

        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        GPIO_InitStruct.Pin = GPIO_PIN_0;
        GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
        GPIO_InitStruct.Pull = GPIO_NOPULL;

        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }
}


/**
  * @brief ADC MSP De-Initialization
  */
void HAL_ADC_MspDeInit(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        __HAL_RCC_ADC_CLK_DISABLE();

        HAL_GPIO_DeInit(
            GPIOA,
            GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4
        );

        HAL_GPIO_DeInit(
            GPIOB,
            GPIO_PIN_0
        );
    }
}


/**
  * @brief I2C MSP Initialization
  */

void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    if (hi2c->Instance == I2C1)
    {
        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
        PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;

        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
        {
            Error_Handler();
        }

        __HAL_RCC_GPIOB_CLK_ENABLE();

        // D15 = PB8 = I2C1 SCL
        // D14 = PB9 = I2C1 SDA

        GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
        GPIO_InitStruct.Pull = GPIO_PULLUP;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF6_I2C1;

        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        __HAL_RCC_I2C1_CLK_ENABLE();
    }
}



/**
  * @brief I2C MSP De-Initialization
  */
void HAL_I2C_MspDeInit(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        __HAL_RCC_I2C1_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);
    }
}


/**
  * @brief SPI MSP Initialization
  */
void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    if (hspi->Instance == SPI1)
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();

        /*
         * SPI1:
         * PB3 = SCK
         * PB4 = MISO
         * PB5 = MOSI
         *
         * SPI1 uses AF0.
         * CS is controlled manually on PB10.
         */

        GPIO_InitStruct.Pin =
            GPIO_PIN_3 |
            GPIO_PIN_4 |
            GPIO_PIN_5;

        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF0_SPI1;

        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        __HAL_RCC_SPI1_CLK_ENABLE();
    }
}


/**
  * @brief SPI MSP De-Initialization
  */
void HAL_SPI_MspDeInit(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI1)
    {
        __HAL_RCC_SPI1_CLK_DISABLE();

        HAL_GPIO_DeInit(
            GPIOB,
            GPIO_PIN_3 |
            GPIO_PIN_4 |
            GPIO_PIN_5
        );
    }
}


/**
  * @brief TIM3 Base MSP Initialization
  */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim_base)
{
    if (htim_base->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();
    }
}


/**
  * @brief TIM3 PWM GPIO Initialization
  */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    if (htim->Instance == TIM3)
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();

        /*
         * TIM3:
         * PA6 = TIM3_CH1
         * PA7 = TIM3_CH2
         */

        GPIO_InitStruct.Pin =
            GPIO_PIN_6 |
            GPIO_PIN_7;

        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF1_TIM3;

        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    }
}


/**
  * @brief TIM3 Base MSP De-Initialization
  */
void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef *htim_base)
{
    if (htim_base->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_DISABLE();

        HAL_GPIO_DeInit(
            GPIOA,
            GPIO_PIN_6 | GPIO_PIN_7
        );
    }
}


/**
  * @brief UART MSP Initialization
  */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    /*
     * USART1:
     * PB6 = TX
     * PB7 = RX
     */

    if (huart->Instance == USART1)
    {
        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
        PeriphClkInit.Usart1ClockSelection =
            RCC_USART1CLKSOURCE_PCLK1;

        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
        {
            Error_Handler();
        }

        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        GPIO_InitStruct.Pin =
            GPIO_PIN_6 |
            GPIO_PIN_7;

        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF0_USART1;

        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }

    /*
     * USART2:
     * PA2 = TX
     * PA3 = RX
     *
     * Used as the Wokwi serial console.
     */

    else if (huart->Instance == USART2)
    {
        __HAL_RCC_USART2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        GPIO_InitStruct.Pin =
            GPIO_PIN_2 |
            GPIO_PIN_3;

        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF1_USART2;

        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    }
}


/**
  * @brief UART MSP De-Initialization
  */
void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_RCC_USART1_CLK_DISABLE();

        HAL_GPIO_DeInit(
            GPIOB,
            GPIO_PIN_6 | GPIO_PIN_7
        );
    }

    else if (huart->Instance == USART2)
    {
        __HAL_RCC_USART2_CLK_DISABLE();

        HAL_GPIO_DeInit(
            GPIOA,
            GPIO_PIN_2 | GPIO_PIN_3
        );
    }
}
