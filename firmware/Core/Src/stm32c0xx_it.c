#include "main.h"
#include "stm32c0xx_it.h"
#include "platform_bus.h"

void NMI_Handler(void) {
    while (1) {}
}

void HardFault_Handler(void) {
    while (1) {}
}

void SVC_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void) {
    HAL_IncTick();
}

void EXTI4_15_IRQHandler(void) {
    /* Only lines 8 (PA8 / D7 MODE button) and 13 (PC13 USER button) are enabled
     * in EXTI->IMR1, so any entry here is a button edge. Clear both pending
     * registers (write-1-to-clear) so a stray rising-edge flag can never keep
     * the IRQ asserted, then report falling edges only. */
    const uint32_t lines = (uint32_t)(GPIO_PIN_8 | GPIO_PIN_13);
    uint32_t falling = EXTI->FPR1 & lines;
    uint32_t rising  = EXTI->RPR1 & lines;

    if (rising != 0U) {
        EXTI->RPR1 = rising;
    }
    if (falling != 0U) {
        EXTI->FPR1 = falling;
        platform_isr_button_pa8();
    }
}

void USART2_IRQHandler(void) {
    platform_isr_uart2_rx();
}
