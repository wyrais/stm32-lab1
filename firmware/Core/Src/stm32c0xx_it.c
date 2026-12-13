#include "main.h"
#include "stm32c0xx_it.h"
#include "platform_bus.h"

void NMI_Handler(void) {
    while (1) {}
}

void HardFault_Handler(void) {
    while (1) {}
}

void EXTI4_15_IRQHandler(void) {
    const uint32_t lines = (uint32_t)(GPIO_PIN_8 | GPIO_PIN_13);
    uint32_t falling = EXTI->FPR1 & lines;
    uint32_t rising  = EXTI->RPR1 & lines;

    if (rising != 0U) {
        EXTI->RPR1 = rising;
    }
    if (falling != 0U) {
        EXTI->FPR1 = falling;
        platform_isr_button_pa8();
        extern void platform_os_notify_button_from_isr(void);
        platform_os_notify_button_from_isr();
    }
}

void USART2_IRQHandler(void) {
    platform_isr_uart2_rx();
}
