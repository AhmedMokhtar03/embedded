/**
 * EXTI.c
 *
 *  Created on: 4/23/2025
 *  Author    : AbdullahDarwish
 *
 *  External Interrupt (EXTI) implementation
 */

#include "EXTI.h"
#include "Bit_Math.h"
#include "Rcc.h"
#include "Nvic.h"

static ExtiCallback ExtiCallbacks[16] = {0};

static uint8 EXTI_IsValidPin(uint8 pin) {
    return (pin < 16U) ? 1U : 0U;
}

static uint8 EXTI_GetNvicIrq(uint8 pin) {
    if (pin <= 4U) {
        return (uint8)(6U + pin);
    }

    if (pin <= 9U) {
        return 23U;
    }

    return 40U;
}

/**
 * Initialize EXTI for a specific pin
 */
void EXTI_Init(uint8 pin, uint8 port, uint8 edge) {
    if (!EXTI_IsValidPin(pin)) {
        return;
    }

    /* Enable SYSCFG clock */
    Rcc_EnableClock(RCC_BUS_APB2, RCC_APB2_SYSCFGEN_BIT);
    
    /* Configure EXTI mux for the pin */
    if (pin < 4) {
        SYSCFG_EXTICR1 &= ~(0x0F << (pin * 4));
        SYSCFG_EXTICR1 |= (port << (pin * 4));
    } else if (pin < 8) {
        SYSCFG_EXTICR2 &= ~(0x0F << ((pin - 4) * 4));
        SYSCFG_EXTICR2 |= (port << ((pin - 4) * 4));
    } else if (pin < 12) {
        SYSCFG_EXTICR3 &= ~(0x0F << ((pin - 8) * 4));
        SYSCFG_EXTICR3 |= (port << ((pin - 8) * 4));
    } else {
        SYSCFG_EXTICR4 &= ~(0x0F << ((pin - 12) * 4));
        SYSCFG_EXTICR4 |= (port << ((pin - 12) * 4));
    }
    
    /* Mask interrupt (will be unmasked when enabling) */
    CLEAR_BIT(EXTI_IMR, pin);
    
    /* Configure edge trigger */
    if (edge == EXTI_RISING_EDGE) {
        SET_BIT(EXTI_RTSR, pin);
        CLEAR_BIT(EXTI_FTSR, pin);
    } else if (edge == EXTI_FALLING_EDGE) {
        CLEAR_BIT(EXTI_RTSR, pin);
        SET_BIT(EXTI_FTSR, pin);
    } else if (edge == EXTI_BOTH_EDGES) {
        SET_BIT(EXTI_RTSR, pin);
        SET_BIT(EXTI_FTSR, pin);
    }
    
    /* Clear any pending flags */
    EXTI_ClearPendingFlag(pin);
}

/**
 * Enable EXTI interrupt for a pin
 */
void EXTI_EnableInterrupt(uint8 pin) {
    if (!EXTI_IsValidPin(pin)) {
        return;
    }

    Nvic_EnableIrq(EXTI_GetNvicIrq(pin));
    SET_BIT(EXTI_IMR, pin);
}

/**
 * Disable EXTI interrupt for a pin
 */
void EXTI_DisableInterrupt(uint8 pin) {
    if (!EXTI_IsValidPin(pin)) {
        return;
    }
    CLEAR_BIT(EXTI_IMR, pin);
}

/**
 * Clear pending flag for a pin
 */
void EXTI_ClearPendingFlag(uint8 pin) {
    if (!EXTI_IsValidPin(pin)) {
        return;
    }
    EXTI_PR = (1UL << pin);
}

/**
 * Check if pending flag is set
 */
uint8 EXTI_GetPendingFlag(uint8 pin) {
    if (!EXTI_IsValidPin(pin)) {
        return 0U;
    }
    return (uint8)READ_BIT(EXTI_PR, pin);
}

void EXTI_SetCallback(uint8 pin, ExtiCallback callback) {
    if (!EXTI_IsValidPin(pin)) {
        return;
    }

    ExtiCallbacks[pin] = callback;
}

static void EXTI_HandleLine(uint8 pin) {
    if (EXTI_GetPendingFlag(pin) != 0U) {
        EXTI_ClearPendingFlag(pin);

        if (ExtiCallbacks[pin] != 0) {
            ExtiCallbacks[pin]();
        }
    }
}

void EXTI0_IRQHandler(void) {
    EXTI_HandleLine(0U);
}

void EXTI1_IRQHandler(void) {
    EXTI_HandleLine(1U);
}

void EXTI2_IRQHandler(void) {
    EXTI_HandleLine(2U);
}

void EXTI3_IRQHandler(void) {
    EXTI_HandleLine(3U);
}

void EXTI4_IRQHandler(void) {
    EXTI_HandleLine(4U);
}

void EXTI9_5_IRQHandler(void) {
    uint8 pin;

    for (pin = 5U; pin <= 9U; pin++) {
        EXTI_HandleLine(pin);
    }
}

void EXTI15_10_IRQHandler(void) {
    uint8 pin;

    for (pin = 10U; pin <= 15U; pin++) {
        EXTI_HandleLine(pin);
    }
}
